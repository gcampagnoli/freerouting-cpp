// MCP server of the debug view (see the header).

#include "freerouting/mcp/DebugViewServer.hpp"

#include "freerouting/debugview/BoardSnapshot.hpp"
#include "freerouting/debugview/DebugPublisher.hpp"
#include "freerouting/debugview/SnapshotRenderer.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <vector>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

#ifndef FREEROUTING_CPP_VERSION
#define FREEROUTING_CPP_VERSION "0.0.0"
#endif

namespace freerouting::mcp {

namespace fs = std::filesystem;
using debugview::BoardSnapshot;

namespace {

int processId() {
#ifdef _WIN32
  return _getpid();
#else
  return static_cast<int>(getpid());
#endif
}

std::string readFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return {};
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

/// The last non-empty line of a file (reads at most the last 256 KB).
std::string lastLine(const fs::path& path) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) return {};
  std::streamoff size = in.tellg();
  std::streamoff start = std::max<std::streamoff>(0, size - 262144);
  in.seekg(start);
  std::string tail(static_cast<size_t>(size - start), '\0');
  in.read(tail.data(), static_cast<std::streamsize>(tail.size()));
  while (!tail.empty() && (tail.back() == '\n' || tail.back() == '\r')) tail.pop_back();
  size_t cut = tail.find_last_of('\n');
  return cut == std::string::npos ? tail : tail.substr(cut + 1);
}

std::string fixed(double v, int decimals) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.*f", decimals, v);
  return buffer;
}

int intOf(const Json& j, const char* key) {
  const Json* v = j.find(key);
  return v != nullptr && v->isNumber() ? static_cast<int>(v->asNumber()) : 0;
}

std::string strOf(const Json& j, const char* key) {
  const Json* v = j.find(key);
  return v != nullptr && v->isString() ? v->asString() : std::string();
}

struct ChannelInfo {
  std::string channel;
  fs::path directory;
  Json last;  // counts of the last publication
  double ageSeconds = 0;
};

double ageOf(const fs::path& path) {
  std::error_code ec;
  auto written = fs::last_write_time(path, ec);
  if (ec) return 1e9;
  return std::chrono::duration<double>(fs::file_time_type::clock::now() - written).count();
}

std::vector<ChannelInfo> findChannels(const fs::path& root) {
  std::vector<ChannelInfo> result;
  std::error_code ec;
  fs::path channels = root / "channels";
  if (!fs::is_directory(channels, ec)) return result;
  for (auto it = fs::recursive_directory_iterator(channels, ec); !ec && it != fs::recursive_directory_iterator();
       it.increment(ec)) {
    if (it->path().filename() != "latest.json") continue;
    ChannelInfo info;
    info.directory = it->path().parent_path();
    info.ageSeconds = ageOf(it->path());
    std::string line = lastLine(info.directory / "history.jsonl");
    try {
      if (!line.empty()) info.last = Json::parse(line);
    } catch (const std::exception&) {
    }
    info.channel = strOf(info.last, "channel");
    if (info.channel.empty()) info.channel = fs::relative(info.directory, channels, ec).generic_string();
    result.push_back(std::move(info));
  }
  std::sort(result.begin(), result.end(),
            [](const ChannelInfo& a, const ChannelInfo& b) { return a.ageSeconds < b.ageSeconds; });
  return result;
}

const ChannelInfo* resolveChannel(const std::vector<ChannelInfo>& channels, const std::string& wanted) {
  if (channels.empty()) return nullptr;
  if (wanted.empty() || wanted == "latest") return &channels.front();
  for (const ChannelInfo& c : channels) {
    if (c.channel == wanted) return &c;
  }
  const ChannelInfo* found = nullptr;
  for (const ChannelInfo& c : channels) {  // the most recent one containing the text
    if (c.channel.find(wanted) != std::string::npos) {
      found = &c;
      break;
    }
  }
  return found;
}

BoardSnapshot loadSnapshot(const fs::path& directory) {
  std::string error;
  for (int attempt = 0; attempt < 5; attempt++) {
    std::string text = readFile(directory / "latest.json");
    try {
      if (!text.empty()) return BoardSnapshot::fromJson(Json::parse(text));
      error = "empty file";
    } catch (const std::exception& e) {
      error = e.what();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  throw std::runtime_error("cannot read " + (directory / "latest.json").string() + ": " + error);
}

std::string countsLine(const Json& j) {
  std::string line = strOf(j, "stage");
  if (intOf(j, "pass") > 0) line += " pass " + std::to_string(intOf(j, "pass"));
  line += ": connections " + std::to_string(intOf(j, "connections")) + ", unrouted " +
          std::to_string(intOf(j, "unrouted")) + ", DRC violations " + std::to_string(intOf(j, "violations"));
  if (const Json* score = j.find("score"); score != nullptr && score->isNumber()) {
    line += ", score " + fixed(score->asNumber(), 2);
  }
  if (const Json* extra = j.find("extra"); extra != nullptr && extra->isObject()) {
    for (const auto& [k, v] : extra->members()) {
      if (v.isNumber()) line += ", " + k + " " + fixed(v.asNumber(), v.asNumber() == std::floor(v.asNumber()) ? 0 : 2);
    }
  }
  std::string label = strOf(j, "label");
  if (!label.empty()) line += " (" + label + ")";
  return line;
}

std::string zoneLabel(const Json& j) {
  std::string label = "U" + std::to_string(intOf(j, "unrouted")) + "/" + std::to_string(intOf(j, "connections")) +
                      " V" + std::to_string(intOf(j, "violations"));
  if (intOf(j, "pass") > 0) label += " P" + std::to_string(intOf(j, "pass"));
  return label;
}

Json textContent(const std::string& text) { return Json::object({{"type", "text"}, {"text", text}}); }

bool boolArg(const Json& args, const char* key, bool fallback) {
  const Json* v = args.find(key);
  return v != nullptr && v->isBool() ? v->asBool() : fallback;
}

Json schema(std::initializer_list<Json::Member> properties, std::vector<std::string> required = {}) {
  Json props = Json::object();
  for (const auto& [k, v] : properties) props.set(k, v);
  Json s = Json::object({{"type", "object"}, {"properties", props}});
  if (!required.empty()) {
    Json r = Json::array();
    for (const std::string& name : required) r.push(name);
    s.set("required", r);
  }
  return s;
}

Json prop(const char* type, const char* description) {
  return Json::object({{"type", type}, {"description", description}});
}

}  // namespace

DebugViewServer::DebugViewServer(fs::path directory) : directory_(std::move(directory)) {
  std::error_code ec;
  fs::create_directories(directory_ / "viewers", ec);
  aliveFile_ = directory_ / "viewers" / (std::to_string(processId()) + ".alive");
  { std::ofstream(aliveFile_) << "freerouting debug view\n"; }
  heartbeat_ = std::thread([this] { heartbeat(); });
}

DebugViewServer::~DebugViewServer() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  stopSignal_.notify_all();
  if (heartbeat_.joinable()) heartbeat_.join();
  std::error_code ec;
  fs::remove(aliveFile_, ec);
}

void DebugViewServer::heartbeat() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stopping_) {
    std::error_code ec;
    if (!fs::exists(aliveFile_, ec)) {
      fs::create_directories(aliveFile_.parent_path(), ec);
      std::ofstream(aliveFile_) << "freerouting debug view\n";
    }
    fs::last_write_time(aliveFile_, fs::file_time_type::clock::now(), ec);
    stopSignal_.wait_for(lock, std::chrono::seconds(15), [this] { return stopping_; });
  }
}

void DebugViewServer::run(std::istream& in, std::ostream& out) {
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind("\xEF\xBB\xBF", 0) == 0) line.erase(0, 3);
    if (line.find_first_not_of(" \t") == std::string::npos) continue;
    Json response;
    try {
      Json request = Json::parse(line);
      if (request.isArray()) {
        Json responses = Json::array();
        for (const Json& r : request.items()) {
          Json one = handle(r);
          if (!one.isNull()) responses.push(one);
        }
        if (!responses.items().empty()) response = responses;
      } else {
        response = handle(request);
      }
    } catch (const std::exception& e) {
      response = Json::object({{"jsonrpc", "2.0"}, {"id", nullptr},
                               {"error", Json::object({{"code", -32700}, {"message", e.what()}})}});
    }
    if (!response.isNull()) {
      out << response.dump() << '\n';
      out.flush();
    }
  }
}

Json DebugViewServer::handle(const Json& request) {
  const Json* idPtr = request.find("id");
  bool notification = idPtr == nullptr;
  Json id = notification ? Json() : *idPtr;
  auto reply = [&](Json result) { return Json::object({{"jsonrpc", "2.0"}, {"id", id}, {"result", std::move(result)}}); };
  auto fail = [&](int code, const std::string& message) {
    return Json::object({{"jsonrpc", "2.0"}, {"id", id}, {"error", Json::object({{"code", code}, {"message", message}})}});
  };
  if (!request.isObject() || !request["method"].isString()) return notification ? Json() : fail(-32600, "Invalid request");
  const std::string& method = request["method"].asString();
  const Json& params = request["params"];
  try {
    if (method == "initialize") {
      std::string protocol = "2024-11-05";
      if (params["protocolVersion"].isString()) {
        const std::string& requested = params["protocolVersion"].asString();
        if (requested == "2025-03-26" || requested == "2025-06-18" || requested == "2024-11-05") protocol = requested;
      }
      return reply(Json::object(
          {{"protocolVersion", protocol},
           {"serverInfo", Json::object({{"name", "Freerouting debug view"}, {"version", FREEROUTING_CPP_VERSION}})},
           {"capabilities", Json::object({{"tools", Json::object()}})},
           {"instructions",
            "Graphical debug of the routing of the freerouting server (the other MCP connection). While this "
            "connection is open the routing server publishes board snapshots of its jobs, zones and placements "
            "(pass by pass, rate limited). list_views lists them with connections, unrouted, pass and DRC "
            "violations; show_view draws one (whole board or a zone, PNG); view_history gives the counts pass by "
            "pass; wait_for_view waits for the next update. Directory: " +
                directory_.generic_string()}}));
    }
    if (method.rfind("notifications/", 0) == 0) return Json();
    if (notification) return Json();
    if (method == "ping") return reply(Json::object());
    if (method == "tools/list") return reply(Json::object({{"tools", toolList()}}));
    if (method == "tools/call") {
      if (!params["name"].isString()) return fail(-32602, "Missing tool name");
      const std::string& name = params["name"].asString();
      bool known = false;
      const Json tools = toolList();
      for (const Json& t : tools.items()) known = known || t["name"].asString() == name;
      if (!known) return fail(-32601, "Unknown tool: " + name);
      Json arguments = params["arguments"].isObject() ? params["arguments"] : Json::object();
      bool isError = false;
      Json content;
      try {
        content = callTool(name, arguments, isError);
      } catch (const std::exception& e) {
        content = Json::array({textContent(e.what())});
        isError = true;
      }
      Json result = Json::object({{"content", content}});
      if (isError) result.set("isError", true);
      return reply(result);
    }
    if (method == "resources/list") return reply(Json::object({{"resources", Json::array()}}));
    if (method == "prompts/list") return reply(Json::object({{"prompts", Json::array()}}));
    return fail(-32601, "Method not found: " + method);
  } catch (const std::exception& e) {
    return notification ? Json() : fail(-32603, e.what());
  }
}

Json DebugViewServer::toolList() const {
  Json channel = prop("string",
                      "Channel name from list_views, or a part of it (the most recent match); 'latest' or omitted: "
                      "the most recently updated channel.");
  Json tools = Json::array();
  tools.push(Json::object(
      {{"name", "list_views"},
       {"description",
        "Lists the channels the routing server published (jobs 'job-<id>-<design>', zones '<job>/zone<N>', zone "
        "tools '<tool>-<design>-zone<N>'), most recent first, with stage, pass, connections, unrouted, DRC "
        "violations and the age of the last update."},
       {"inputSchema", schema({{"activeWithinMinutes",
                                prop("number", "Only channels updated in the last minutes (default all).")}})}}));
  tools.push(Json::object(
      {{"name", "show_view"},
       {"description",
        "Draws a channel as a PNG image: layers (Freerouting colors, top layer in front), vias, pins, board outline, "
        "zone rectangles with their counts (U unrouted/connections, V violations, P pass), the ratsnest of the "
        "open connections (white) and the DRC clearance violations (magenta boxes), under a header with the "
        "counts. The text part lists the counts, the zones, the violations and the nets with most open "
        "connections."},
       {"inputSchema",
        schema({{"channel", channel},
                {"zoneId", prop("integer",
                                "Zone of a zoned job: draws the zone's own routing (its channel) when there is one, "
                                "else the board cropped to the zone.")},
                {"fromBoard", prop("boolean", "With zoneId: crop the board channel even if the zone has its own.")},
                {"layers", Json::object({{"type", "array"},
                                         {"items", Json::object({{"type", Json::array({Json("string"), Json("integer")})}})},
                                         {"description", "Layers to draw (names or indices, 0 = top); default all."}})},
                {"window", Json::object({{"type", "object"},
                                         {"description", "Area to draw in mm: {x0, y0, x1, y1} (board coordinates)."}})},
                {"widthPx", prop("integer", "Image width in pixels (default 1200, 200..4000).")},
                {"ratsnest", prop("boolean", "Draw the open connections (default true).")},
                {"violations", prop("boolean", "Mark the DRC violations (default true).")},
                {"componentNames", prop("boolean", "Write the component names (default false).")},
                {"format", prop("string", "png (default), svg or both; svg is written to a file, not returned.")},
                {"saveTo", prop("string", "Also write the image to this path (.png or .svg).")},
                {"listViolations", prop("integer", "Violations listed in the text (default 15).")}})}}));
  tools.push(Json::object(
      {{"name", "view_history"},
       {"description", "The counts of a channel publication by publication: pass, unrouted, violations, score."},
       {"inputSchema", schema({{"channel", channel}, {"last", prop("integer", "Last N publications (default 40).")}})}}));
  tools.push(Json::object(
      {{"name", "wait_for_view"},
       {"description",
        "Waits until a channel publishes after afterSeq (the seq of list_views / show_view) and returns its counts; "
        "at most timeoutSeconds (default 60, max 300)."},
       {"inputSchema", schema({{"channel", channel},
                               {"afterSeq", prop("integer", "Sequence number already seen.")},
                               {"timeoutSeconds", prop("number", "Maximum wait.")}})}}));
  tools.push(Json::object(
      {{"name", "clear_views"},
       {"description", "Removes published channels (all, or those not updated for olderThanMinutes)."},
       {"inputSchema", schema({{"olderThanMinutes", prop("number", "Keep channels updated more recently.")}})}}));
  return tools;
}

Json DebugViewServer::callTool(const std::string& name, const Json& args, bool& isError) {
  std::vector<ChannelInfo> channels = findChannels(directory_);
  auto noChannels = [&]() {
    isError = false;
    return Json::array({textContent(
        "No published views in " + directory_.generic_string() +
        ". Start a routing on the freerouting server (a job, or place_route_zone / route_zone_placement): it "
        "publishes while this debug view is connected. Both servers must use the same directory (default "
        "<temp>/freerouting-debug, or --debug-dir on both).")});
  };
  const std::string wanted = args["channel"].isString() ? args["channel"].asString() : std::string();

  if (name == "list_views") {
    if (channels.empty()) return noChannels();
    double within = args["activeWithinMinutes"].isNumber() ? args["activeWithinMinutes"].asNumber() * 60 : 1e18;
    std::ostringstream text;
    int shown = 0;
    for (const ChannelInfo& c : channels) {
      if (c.ageSeconds > within) continue;
      shown++;
      text << c.channel << "  [seq " << intOf(c.last, "seq") << ", updated " << fixed(c.ageSeconds, 0) << " s ago, "
           << fixed(c.last["elapsedSeconds"].isNumber() ? c.last["elapsedSeconds"].asNumber() : 0, 0)
           << " s since its first update]\n  " << countsLine(c.last) << "\n";
      if (const Json* zones = c.last.find("zones"); zones != nullptr && zones->isArray()) {
        text << "  zones: " << zones->items().size() << " (show_view with zoneId)\n";
      }
    }
    if (shown == 0) text << "No channel updated in that time.\n";
    return Json::array({textContent(text.str())});
  }

  if (name == "clear_views") {
    double older = args["olderThanMinutes"].isNumber() ? args["olderThanMinutes"].asNumber() * 60 : -1;
    int removed = 0;
    std::error_code ec;
    for (const ChannelInfo& c : channels) {
      if (older >= 0 && c.ageSeconds < older) continue;
      fs::remove(c.directory / "latest.json", ec);
      fs::remove(c.directory / "history.jsonl", ec);
      fs::remove(c.directory, ec);  // only when empty (zone channels below stay)
      removed++;
    }
    return Json::array({textContent("Removed " + std::to_string(removed) + " channel(s).")});
  }

  if (name == "wait_for_view") {
    // Also waits for a channel that does not exist yet (a job that is starting).
    double timeout = args["timeoutSeconds"].isNumber() ? std::clamp(args["timeoutSeconds"].asNumber(), 0.0, 300.0) : 60.0;
    auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    std::optional<int> after;
    const ChannelInfo* initial = resolveChannel(channels, wanted);
    const std::string initialChannel = initial != nullptr ? initial->channel : std::string();
    if (args["afterSeq"].isNumber()) after = static_cast<int>(args["afterSeq"].asNumber());
    if (!after) after = initial != nullptr ? intOf(initial->last, "seq") : 0;
    for (;;) {
      std::vector<ChannelInfo> current = findChannels(directory_);
      if (const ChannelInfo* c = resolveChannel(current, wanted); c != nullptr) {
        Json j;
        try {
          std::string l = lastLine(c->directory / "history.jsonl");
          if (!l.empty()) j = Json::parse(l);
        } catch (const std::exception&) {
        }
        if (intOf(j, "seq") > *after || (c->channel != initialChannel && intOf(j, "seq") > 0)) {
          return Json::array({textContent(c->channel + " seq " + std::to_string(intOf(j, "seq")) + ": " + countsLine(j))});
        }
      }
      if (std::chrono::steady_clock::now() >= until) {
        return Json::array({textContent("No new publication of '" + (wanted.empty() ? std::string("latest") : wanted) +
                                        "' after seq " + std::to_string(*after) + " within " + fixed(timeout, 0) + " s.")});
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  }

  if (channels.empty()) return noChannels();
  const ChannelInfo* info = resolveChannel(channels, wanted);
  if (info == nullptr) {
    isError = true;
    std::string known;
    for (const ChannelInfo& c : channels) known += "\n  " + c.channel;
    return Json::array({textContent("No channel matches '" + wanted + "'. Channels:" + known)});
  }

  if (name == "view_history") {
    int last = args["last"].isNumber() ? std::max(1, static_cast<int>(args["last"].asNumber())) : 40;
    std::ifstream in(info->directory / "history.jsonl", std::ios::binary);
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(in, line)) {
      if (!line.empty()) lines.push_back(line);
    }
    std::ostringstream text;
    text << info->channel << ": " << lines.size() << " publications\n";
    text << "seq  time      elapsed  stage       pass  unrouted/conn  violations  score    label\n";
    size_t from = lines.size() > static_cast<size_t>(last) ? lines.size() - static_cast<size_t>(last) : 0;
    for (size_t i = from; i < lines.size(); i++) {
      try {
        Json j = Json::parse(lines[i]);
        std::string time = strOf(j, "time");
        if (time.size() > 11) time = time.substr(11);
        char row[256];
        std::snprintf(row, sizeof row, "%-4d %-9s %7.0f  %-10s %5d  %6d/%-6d  %10d  %-8s %s\n", intOf(j, "seq"),
                      time.c_str(), j["elapsedSeconds"].isNumber() ? j["elapsedSeconds"].asNumber() : 0.0,
                      strOf(j, "stage").c_str(), intOf(j, "pass"), intOf(j, "unrouted"), intOf(j, "connections"),
                      intOf(j, "violations"), j["score"].isNumber() ? fixed(j["score"].asNumber(), 2).c_str() : "-",
                      strOf(j, "label").c_str());
        text << row;
      } catch (const std::exception&) {
      }
    }
    return Json::array({textContent(text.str())});
  }

  // ---- show_view ----
  BoardSnapshot snapshot = loadSnapshot(info->directory);
  debugview::RenderOptions options;
  std::vector<std::string> notes;
  if (args["zoneId"].isNumber()) {
    int zoneId = static_cast<int>(args["zoneId"].asNumber());
    const debugview::SnapZone* zone = nullptr;
    for (const auto& z : snapshot.zones) {
      if (z.id == zoneId) zone = &z;
    }
    if (zone == nullptr) {
      isError = true;
      return Json::array({textContent("Channel " + info->channel + " has no zone " + std::to_string(zoneId) + " (it has " +
                                      std::to_string(snapshot.zones.size()) + " zones).")});
    }
    const ChannelInfo* zoneChannel = nullptr;
    if (!boolArg(args, "fromBoard", false) && !zone->channel.empty()) {
      for (const ChannelInfo& c : channels) {
        if (c.channel == zone->channel) zoneChannel = &c;
      }
    }
    if (zoneChannel != nullptr) {
      snapshot = loadSnapshot(zoneChannel->directory);
    } else {
      options.window = std::array<double, 4>{zone->x0, zone->y0, zone->x1, zone->y1};
      notes.push_back("zone " + std::to_string(zoneId) + " cropped from the board");
    }
  }
  if (args["window"].isObject()) {
    const Json& w = args["window"];
    if (w["x0"].isNumber() && w["y0"].isNumber() && w["x1"].isNumber() && w["y1"].isNumber()) {
      options.window = std::array<double, 4>{w["x0"].asNumber(), w["y0"].asNumber(), w["x1"].asNumber(), w["y1"].asNumber()};
    }
  }
  for (const Json& l : args["layers"].items()) {
    if (l.isNumber()) {
      options.layers.push_back(static_cast<int>(l.asNumber()));
    } else if (l.isString()) {
      for (size_t i = 0; i < snapshot.layers.size(); i++) {
        if (snapshot.layers[i] == l.asString()) options.layers.push_back(static_cast<int>(i));
      }
    }
  }
  if (args["widthPx"].isNumber()) options.widthPx = static_cast<int>(args["widthPx"].asNumber());
  options.ratsnest = boolArg(args, "ratsnest", true);
  options.violations = boolArg(args, "violations", true);
  options.componentNames = boolArg(args, "componentNames", false);

  // Zone counts from the zone channels.
  std::ostringstream text;
  for (const std::string& line : debugview::headerLines(snapshot)) text << line << "\n";
  text << "seq " << snapshot.seq << ", captured " << snapshot.time << ", layers:";
  for (size_t i = 0; i < snapshot.layers.size(); i++) text << " " << i << "=" << snapshot.layers[i];
  text << "\n";
  if (snapshot.zone) {
    text << (snapshot.zone->id > 0 ? "zone " + std::to_string(snapshot.zone->id) : std::string("zone rectangle"))
         << ": " << fixed(snapshot.zone->x0, 2) << "," << fixed(snapshot.zone->y0, 2)
         << " .. " << fixed(snapshot.zone->x1, 2) << "," << fixed(snapshot.zone->y1, 2) << " mm\n";
  }
  if (!snapshot.zones.empty()) {
    text << "zones:\n";
    for (const auto& z : snapshot.zones) {
      text << "  Z" << z.id << " " << fixed(z.x1 - z.x0, 1) << "x" << fixed(z.y1 - z.y0, 1) << " mm";
      for (const ChannelInfo& c : channels) {
        if (c.channel == z.channel) {
          options.zoneLabels[z.id] = zoneLabel(c.last);
          text << "  " << countsLine(c.last);
        }
      }
      text << "\n";
    }
  }
  int listViolations = args["listViolations"].isNumber() ? static_cast<int>(args["listViolations"].asNumber()) : 15;
  if (!snapshot.violationList.empty() && listViolations > 0) {
    text << "violations (" << snapshot.violations << "):\n";
    int n = 0;
    for (const auto& v : snapshot.violationList) {
      if (n++ >= listViolations) {
        text << "  ...\n";
        break;
      }
      text << "  " << v.kind << " layer " << (v.layer >= 0 && v.layer < static_cast<int>(snapshot.layers.size())
                                                     ? snapshot.layers[static_cast<size_t>(v.layer)]
                                                     : std::to_string(v.layer))
           << " at " << fixed((v.x0 + v.x1) / 2, 2) << "," << fixed((v.y0 + v.y1) / 2, 2) << " mm: " << v.items
           << " (clearance " << fixed(v.actualMm, 3) << " of " << fixed(v.expectedMm, 3) << " mm)\n";
    }
  }
  if (!snapshot.airlines.empty()) {
    std::map<std::string, int> perNet;
    for (const auto& a : snapshot.airlines) perNet[a.net]++;
    std::vector<std::pair<int, std::string>> ranked;
    for (const auto& [net, count] : perNet) ranked.emplace_back(-count, net);
    std::sort(ranked.begin(), ranked.end());
    text << "open connections by net:";
    for (size_t i = 0; i < ranked.size() && i < 12; i++) text << " " << ranked[i].second << "(" << -ranked[i].first << ")";
    if (ranked.size() > 12) text << " ... " << ranked.size() << " nets";
    text << "\n";
  }
  options.notes = notes;

  const std::string format = args["format"].isString() ? args["format"].asString() : "png";
  const std::string saveTo = args["saveTo"].isString() ? args["saveTo"].asString() : std::string();
  Json content = Json::array();
  if (format == "svg" || format == "both") {
    std::string safe = snapshot.channel.empty() ? std::string("view") : snapshot.channel;
    for (char& c : safe) {
      if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '.') c = '_';
    }
    std::string fileName = !saveTo.empty() && fs::path(saveTo).extension() == ".svg"
                               ? saveTo
                               : (directory_ / "renders" / (safe + ".svg")).string();
    std::string svg = debugview::renderSvg(snapshot, options);
    if (debugview::DebugPublisher::writeAtomically(fileName, svg)) {
      text << "SVG written to " << fileName << " (" << svg.size() / 1024 << " KB)\n";
    } else {
      text << "Cannot write the SVG to " << fileName << "\n";
    }
  }
  if (format != "svg") {
    debugview::Raster raster = debugview::renderRaster(snapshot, options);
    std::string png = raster.encodePng();
    if (!saveTo.empty() && fs::path(saveTo).extension() == ".png") {
      if (debugview::DebugPublisher::writeAtomically(saveTo, png)) text << "PNG written to " << saveTo << "\n";
    }
    text << "image " << raster.width() << "x" << raster.height() << " px, " << png.size() / 1024 << " KB\n";
    content.push(textContent(text.str()));
    content.push(Json::object({{"type", "image"}, {"data", base64Encode(png)}, {"mimeType", "image/png"}}));
    return content;
  }
  content.push(textContent(text.str()));
  return content;
}

}  // namespace freerouting::mcp
