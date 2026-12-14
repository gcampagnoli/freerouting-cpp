#include "freerouting/mcp/McpServer.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/mcp/ZoneModel.hpp"
#include "freerouting/mcp/PcbTools.hpp"

#include "freerouting/autoroute/pipeline/RoutingPipeline.hpp"
#include "freerouting/autoroute/zoned/ZonedRouter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/HeadlessSession.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/debugview/DebugPublisher.hpp"
#include "freerouting/drc/DrcReport.hpp"
#include "freerouting/io/specctra/SesWriter.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/settings/RouterSettings.hpp"
#include "freerouting/core/TimeoutWatch.hpp"
#include "freerouting/settings/SettingsCatalog.hpp"
#include "freerouting/settings/SettingsMerger.hpp"
#include "freerouting/settings/sources/DefaultSettings.hpp"

#include <atomic>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

#ifndef FREEROUTING_CPP_VERSION
#define FREEROUTING_CPP_VERSION "0.1.0"
#endif

namespace freerouting::mcp {

using Clock = std::chrono::system_clock;
using Log = logger::FRLogger;

struct McpSession {
  std::string id;
  std::string host;
  Clock::time_point createdAt;
  std::vector<std::string> jobIds;
};

struct McpJob {
  std::string id;
  std::string sessionId;
  std::string name;
  std::string inputBytes;
  std::string inputName;
  std::vector<std::string> settingsArgs;  // --router.<path>=<value>
  std::optional<int> timeoutSeconds;
  Clock::time_point createdAt;
  std::optional<Clock::time_point> startedAt;
  std::optional<Clock::time_point> finishedAt;

  std::mutex mutex;  // guards the fields below
  std::string state = "QUEUED";
  std::string error;
  std::string outputSes;
  Json statistics;
  Json drcSummary;
  std::shared_ptr<core::RoutingJob> routingJob;
  std::atomic<bool> cancelRequested{false};
  std::thread worker;

  std::string getState() {
    std::lock_guard<std::mutex> lock(mutex);
    return state;
  }
};

/// A tool call run in the background ("async": true): long zone runs outlast a proxy's call timeout.
struct McpToolTask {
  std::string id;
  std::string tool;
  Clock::time_point startedAt;
  std::mutex mutex;  // guards the fields below
  std::string state = "RUNNING";  // RUNNING, COMPLETED, FAILED
  std::optional<Clock::time_point> finishedAt;
  Json result;
  bool isError = false;
};

namespace {

/// Tools that take "async": true.
bool asyncTool(const std::string& name) { return name == "place_route_zone" || name == "route_zone_placement"; }

std::string newUuid() {
  static std::mutex mutex;
  static std::mt19937_64 generator{std::random_device{}() ^
                                   static_cast<unsigned long long>(Clock::now().time_since_epoch().count())};
  std::lock_guard<std::mutex> lock(mutex);
  unsigned long long a = generator();
  unsigned long long b = generator();
  a = (a & 0xFFFFFFFFFFFF0FFFULL) | 0x0000000000004000ULL;  // version 4
  b = (b & 0x3FFFFFFFFFFFFFFFULL) | 0x8000000000000000ULL;  // variant 1
  char buffer[40];
  std::snprintf(buffer, sizeof buffer, "%08llx-%04llx-%04llx-%04llx-%012llx", a >> 32, (a >> 16) & 0xFFFF, a & 0xFFFF,
                b >> 48, b & 0xFFFFFFFFFFFFULL);
  return buffer;
}

std::string isoTime(Clock::time_point t) {
  std::time_t seconds = Clock::to_time_t(t);
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &seconds);
#else
  gmtime_r(&seconds, &tm);
#endif
  char buffer[32];
  std::strftime(buffer, sizeof buffer, "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buffer;
}

std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open '" + path + "'");
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void writeFile(const std::string& path, const std::string& bytes) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("cannot write '" + path + "'");
  out << bytes;
  if (!out) throw std::runtime_error("cannot write '" + path + "'");
}

/// An argument: top level, under path, query or body (the generated REST tools of the Java server
/// nest them), first match wins.
const Json& arg(const Json& args, const std::string& key) {
  if (const Json* v = args.find(key); v != nullptr && !v->isNull()) return *v;
  for (const char* group : {"path", "body", "query"}) {
    if (const Json* g = args.find(group); g != nullptr && g->isObject()) {
      if (const Json* v = g->find(key); v != nullptr && !v->isNull()) return *v;
    }
  }
  static const Json null;
  return null;
}

std::string argString(const Json& args, const std::string& key) {
  const Json& v = arg(args, key);
  if (v.isString()) return v.asString();
  if (v.isNumber() || v.isBool()) return v.dump();
  return "";
}

std::string valueText(const Json& v) {
  if (v.isString()) return v.asString();
  if (v.isArray()) {
    std::string text;
    for (const Json& item : v.items()) text += (text.empty() ? "" : ",") + valueText(item);
    return text;
  }
  return v.dump();
}

void flattenRouter(const Json& value, const std::string& prefix, std::vector<std::string>& out) {
  if (value.isObject()) {
    for (const auto& [key, child] : value.members()) flattenRouter(child, prefix.empty() ? key : prefix + "." + key, out);
  } else if (!prefix.empty()) {
    out.push_back("--router." + prefix + "=" + valueText(value));
  }
}

/// "HH:MM:SS", "MM:SS" or seconds.
std::optional<int> parseTimeout(const std::string& text) {
  if (text.empty()) return std::nullopt;
  int total = 0;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ':')) total = total * 60 + std::stoi(part);
  return total;
}

/// Settings of update_job_settings / autoroute_board (Java names, plus router paths) as CLI
/// arguments; the keys it does not know go to ignored.
/// A leaf setting directly below "router." (list_router_settings group "board").
bool routerLevelSetting(const std::string& key) {
  static const std::set<std::string> names = []() {
    std::set<std::string> out;
    for (const settings::SettingEntry& entry : settings::listSettings(settings::RouterSettings())) {
      if (entry.path.find('.') == std::string::npos) out.insert(entry.path);
    }
    return out;
  }();
  return names.count(key) > 0;
}

void translateSettings(const Json& settings, std::vector<std::string>& args, std::optional<int>& timeout,
                       std::vector<std::string>& ignored) {
  for (const auto& [key, value] : settings.members()) {
    if (key == "maxPasses") args.push_back("--router.autorouter.max_passes=" + valueText(value));
    else if (key == "maxThreads") args.push_back("--router.optimizer.max_threads=" + valueText(value));
    else if (key == "jobTimeoutString") timeout = parseTimeout(valueText(value));
    else if (key == "timeoutSeconds") timeout = static_cast<int>(value.asNumber());
    else if (key == "optimizerSettings" && value.isObject()) {
      for (const auto& [k, v] : value.members()) {
        if (k == "enabled") args.push_back("--router.optimizer.enabled=" + valueText(v));
        else if (k == "maxPasses") args.push_back("--router.optimizer.max_passes=" + valueText(v));
        else if (k == "maxThreads") args.push_back("--router.optimizer.max_threads=" + valueText(v));
        else ignored.push_back("optimizerSettings." + k);
      }
    } else if (key == "router" && value.isObject()) {
      flattenRouter(value, "", args);
    } else if (key.find('.') != std::string::npos) {
      std::string path = key.rfind("router.", 0) == 0 ? key.substr(7) : key;
      args.push_back("--router." + path + "=" + valueText(value));
    } else if (value.isObject() && (key == "autorouter" || key == "optimizer" || key == "fanout")) {
      flattenRouter(value, key, args);
    } else if (routerLevelSetting(key)) {
      // A setting directly below "router." (job_timeout, max_threads, plane_nets...).
      args.push_back("--router." + key + "=" + valueText(value));
    } else {
      ignored.push_back(key);
    }
  }
}

/// Rejects settings the merger does not accept (throws with its message).
void validateSettings(const std::vector<std::string>& args) {
  settings::RouterSettings probe;
  for (const std::string& a : args) {
    size_t eq = a.find('=');
    if (a.rfind("--router.", 0) != 0 || eq == std::string::npos) continue;
    try {
      settings::sources::CliSettings::applyRouterSettingOrThrow(probe, a.substr(2, eq - 2), a.substr(eq + 1));
    } catch (const std::exception& e) {
      throw std::invalid_argument(a.substr(0, eq) + ": " + e.what());
    }
  }
}

Json statisticsOf(board::facade::RoutingBoard& board) {
  core::scoring::BoardStatistics stats(board);
  Json out = Json::object();
  out.set("totalConnections", stats.connections.maximumCount.value_or(0));
  out.set("unroutedConnections", stats.connections.incompleteCount.value_or(0));
  out.set("clearanceViolations", stats.clearanceViolations.totalCount.value_or(0));
  out.set("traceCount", stats.traces.totalCount.value_or(0));
  out.set("traceLengthMm", static_cast<double>(stats.traces.totalLengthMm.value_or(0)));
  out.set("viaCount", stats.vias.totalCount.value_or(0));
  out.set("netCount", stats.nets.totalCount.value_or(0));
  out.set("layerCount", stats.layers.totalCount.value_or(0));
  return out;
}

Json drcSummaryOf(board::facade::RoutingBoard& board) {
  core::scoring::BoardStatistics stats(board);
  Json out = Json::object();
  out.set("clearanceViolations", stats.clearanceViolations.totalCount.value_or(0));
  out.set("preExistingViolations", stats.clearanceViolations.preExistingCount.value_or(0));
  out.set("unfixableViolations", stats.clearanceViolations.unfixableCount.value_or(0));
  out.set("routerIntroducedViolations", stats.clearanceViolations.routerIntroducedCount.value_or(0));
  out.set("unroutedConnections", stats.connections.incompleteCount.value_or(0));
  Json failures = Json::array();
  if (stats.unroutedNetFailures) {
    for (const core::scoring::UnroutedNetFailure& f : *stats.unroutedNetFailures) {
      if (failures.items().size() >= 100) break;
      failures.push(Json::object({{"net", f.netName}, {"failureType", f.failureType}, {"category", f.category},
                                  {"description", f.description}}));
    }
  }
  out.set("unroutedNetFailures", failures);
  return out;
}

Json restResult(int status, Json body) {
  return Json::object({{"status", status}, {"contentType", "application/json"}, {"body", std::move(body)}});
}

Json errorBody(const std::string& message) { return Json::object({{"error", message}}); }

/// Installed memory in MB, 0 when unknown.
long long totalRamMb() {
#ifdef _WIN32
  MEMORYSTATUSEX status{};
  status.dwLength = sizeof status;
  if (GlobalMemoryStatusEx(&status)) return static_cast<long long>(status.ullTotalPhys / (1024 * 1024));
  return 0;
#else
  long pages = sysconf(_SC_PHYS_PAGES);
  long pageSize = sysconf(_SC_PAGE_SIZE);
  return pages > 0 && pageSize > 0 ? static_cast<long long>(pages) * pageSize / (1024 * 1024) : 0;
#endif
}

std::string architecture() {
#if defined(__x86_64__) || defined(_M_X64)
  return "amd64";
#elif defined(__aarch64__) || defined(_M_ARM64)
  return "aarch64";
#elif defined(__i386__) || defined(_M_IX86)
  return "x86";
#else
  return "unknown";
#endif
}

std::string operatingSystem() {
#if defined(_WIN32)
  return "Windows";
#elif defined(__APPLE__)
  return "macOS";
#elif defined(__linux__)
  return "Linux";
#else
  return "unknown";
#endif
}

std::string compilerName() {
#if defined(__clang__)
  return "Clang " + std::to_string(__clang_major__) + "." + std::to_string(__clang_minor__);
#elif defined(__GNUC__)
  return "GCC " + std::to_string(__GNUC__) + "." + std::to_string(__GNUC_MINOR__);
#elif defined(_MSC_VER)
  return "MSVC " + std::to_string(_MSC_VER);
#else
  return "unknown";
#endif
}

int levelFromName(const std::string& name, int fallback) {
  std::string upper;
  for (char c : name) upper += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  if (upper == "TRACE") return 0;
  if (upper == "DEBUG") return 1;
  if (upper == "INFO") return 2;
  if (upper == "WARN" || upper == "WARNING") return 3;
  if (upper == "ERROR") return 4;
  return fallback;
}

Json drcViolationJson(const drc::DrcReportViolation& v) {
  Json items = Json::array();
  for (const drc::DrcReportItem& item : v.items) {
    items.push(Json::object({{"description", item.description},
                             {"pos", Json::object({{"x", item.x}, {"y", item.y}})},
                             {"uuid", item.uuid}}));
  }
  return Json::object({{"description", v.description}, {"items", items}, {"severity", v.severity}, {"type", v.type}});
}

/// Java KiCadDrcReport (Gson field order), or its toCompactJsonObject.
/// Revision of a design: FNV-1a 64 of its bytes. Any change of the file changes it.
std::string boardRevision(const std::string& bytes) {
  std::uint64_t hash = 1469598103934665603ull;
  for (unsigned char c : bytes) {
    hash ^= c;
    hash *= 1099511628211ull;
  }
  char buffer[32];
  std::snprintf(buffer, sizeof buffer, "dsn-%016llx", static_cast<unsigned long long>(hash));
  return buffer;
}

/// A suggested next step: an option for the coordinator, never applied by the tool.
Json action(const std::string& name, const std::string& detail) {
  return Json::object({{"action", name}, {"detail", detail}});
}

/// The answer envelope of the design tools: status, board_revision, warnings, violations and
/// next_actions first, then the fields of the result (kept at top level for compatibility).
Json envelope(const std::string& status, const std::string& revision, Json warnings, Json violations, Json next,
              const Json& result) {
  Json out = Json::object({{"status", status},
                           {"board_revision", revision},
                           {"warnings", std::move(warnings)},
                           {"violations", std::move(violations)},
                           {"next_actions", std::move(next)}});
  for (const auto& [key, value] : result.members()) {
    if (out.find(key) == nullptr) out.set(key, value);
  }
  return out;
}

Json drcReportJson(const drc::DrcReport& report, bool compact) {
  if (compact) {
    auto sample = [](const std::vector<drc::DrcReportViolation>& list) {
      Json out = Json::array();
      for (size_t i = 0; i < list.size() && i < 10; i++) {
        out.push(Json::object({{"type", list[i].type}, {"severity", list[i].severity},
                               {"description", list[i].description}}));
      }
      return out;
    };
    return Json::object({{"source", report.source},
                         {"date", report.date},
                         {"coordinateUnits", report.coordinateUnits},
                         {"total_violations", static_cast<int>(report.violations.size())},
                         {"total_unconnected", static_cast<int>(report.unconnectedItems.size())},
                         {"violations_sample", sample(report.violations)},
                         {"unconnected_sample", sample(report.unconnectedItems)}});
  }
  Json violations = Json::array();
  for (const drc::DrcReportViolation& v : report.violations) violations.push(drcViolationJson(v));
  Json unconnected = Json::array();
  for (const drc::DrcReportViolation& v : report.unconnectedItems) unconnected.push(drcViolationJson(v));
  return Json::object({{"$schema", "https://schemas.kicad.org/drc.v1.json"},
                       {"coordinateUnits", report.coordinateUnits},
                       {"date", report.date},
                       {"kicadVersion", "N/A"},
                       {"freeroutingVersion", report.freeroutingVersion},
                       {"source", report.source},
                       {"unconnectedItems", unconnected},
                       {"violations", violations},
                       {"schematicParity", Json::array()}});
}


// ---- tool schemas ----

Json prop(const char* type, const std::string& description) {
  return Json::object({{"type", type}, {"description", description}});
}

Json asyncProp() {
  return prop("boolean", "Run in the background (default false): the answer is at once {taskId, state: RUNNING}; "
                         "get_tool_task(taskId) gives the state and, when done, the result. Use it through a "
                         "proxy, whose call timeout a zone run outlasts.");
}

Json schema(std::initializer_list<Json::Member> properties, std::vector<std::string> required = {}) {
  Json s = Json::object({{"type", "object"}});
  Json props = Json::object();
  for (const Json::Member& m : properties) props.set(m.first, m.second);
  s.set("properties", props);
  if (!required.empty()) {
    Json req = Json::array();
    for (const std::string& r : required) req.push(r);
    s.set("required", req);
  }
  return s;
}

Json restOutputSchema() {
  return schema({{"status", prop("integer", "HTTP-like status of the operation (200 OK, 202 accepted, 4xx/5xx error).")},
                 {"contentType", prop("string", "Media type of body.")},
                 {"body", Json::object({{"description", "The response body."}})}},
                {"status", "contentType", "body"});
}

Json tool(const std::string& name, const std::string& description, Json input, Json output) {
  return Json::object({{"name", name}, {"description", description}, {"inputSchema", std::move(input)},
                       {"outputSchema", std::move(output)}});
}

/// Adds properties to an object schema.
Json withProperties(Json s, std::initializer_list<Json::Member> extra) {
  Json props = s["properties"];
  for (const Json::Member& m : extra) props.set(m.first, m.second);
  s.set("properties", props);
  return s;
}

Json expectedRevisionProp() {
  return prop("string", "Reject the call with status STALE_REVISION if the design's board_revision differs.");
}

/// The envelope fields of the design tools (see envelope()).
Json withEnvelope(Json s) {
  Json list = Json::object({{"type", "array"}});
  return withProperties(
      std::move(s),
      {{"status", prop("string", "OK, NEEDS_SPACE, NEEDS_ATTENTION or STALE_REVISION.")},
       {"board_revision", prop("string", "Revision of the design the answer was computed on (hash of the DSN).")},
       {"warnings", Json::object({{"type", "array"}, {"description", "Points to look at; not blocking."}})},
       {"violations", Json::object({{"type", "array"}, {"description", "Blocking problems."}})},
       {"next_actions", Json::object({{"type", "array"},
                                      {"description", "Suggested steps {action, detail}; options, never applied."}})}});
}

Json jobIdProp() { return prop("string", "Unique identifier of the job (from enqueue_job)."); }

Json settingsProp() {
  return prop("object",
              "Router settings for this call, on top of the defaults and the DSN (and of the job's settings "
              "when jobId is given). Any setting of list_router_settings as a dotted path or a nested object: "
              "{\"autorouter.max_passes\": 30, \"autorouter.prefer_inner_planes\": true, \"optimizer.enabled\": "
              "false} or {\"router\": {\"fanout\": {\"enabled\": true}}}. Java names too: maxPasses, maxThreads, "
              "jobTimeoutString (HH:MM:SS), optimizerSettings {enabled, maxPasses, maxThreads}. An unknown "
              "setting is an error. Call list_router_settings for every setting, its default and meaning.");
}

Json toolList() {
  Json tools = Json::array();
  Json rest = restOutputSchema();
  tools.push(tool("get_system_status", "Status of the local routing engine (version, jobs, CPU cores).", schema({}), rest));
  tools.push(tool("create_session", "Creates a routing session. Returns its sessionId.", schema({}), rest));
  tools.push(tool("list_sessions", "Lists the sessions of this server.", schema({}), rest));
  tools.push(tool("get_session_details", "Details of a session and its jobs.",
                  schema({{"sessionId", prop("string", "Session id.")}}, {"sessionId"}), rest));
  tools.push(tool("enqueue_job", "Creates a routing job in a session, optionally with its router settings. Returns "
                  "the jobId.",
                  schema({{"sessionId", prop("string", "Session id (from create_session).")},
                          {"name", prop("string", "Optional job name.")},
                          {"settings", settingsProp()}},
                         {"sessionId"}),
                  rest));
  tools.push(tool("list_jobs", "Lists the jobs of a session.", schema({{"sessionId", prop("string", "Session id.")}}, {"sessionId"}),
                  rest));
  tools.push(tool("upload_job_input_file",
                  "Uploads the design (Specctra DSN) of a job as Base64 in body.data. Prefer "
                  "upload_job_input_from_local_file to keep the file out of the context.",
                  schema({{"jobId", jobIdProp()},
                          {"data", prop("string", "Base64 encoded DSN file.")},
                          {"filename", prop("string", "Optional file name.")}},
                         {"jobId", "data"}),
                  rest));
  tools.push(tool("update_job_settings", "Overrides router settings of a job before it starts (see "
                  "list_router_settings for all of them).",
                  schema({{"jobId", jobIdProp()}, {"settings", settingsProp()}}, {"jobId", "settings"}), rest));
  tools.push(tool("get_effective_settings", "The setting overrides and timeout of a job.",
                  schema({{"jobId", jobIdProp()}}, {"jobId"}), rest));
  tools.push(tool("start_job", "Starts routing a job in the background, optionally with more router settings. Poll "
                  "get_job_details every 2-5 seconds.",
                  schema({{"jobId", jobIdProp()}, {"settings", settingsProp()}}, {"jobId"}), rest));
  tools.push(tool("cancel_job", "Asks a running job to stop.", schema({{"jobId", jobIdProp()}}, {"jobId"}), rest));
  tools.push(tool("get_job_details",
                  "State of a job (QUEUED, READY_TO_START, RUNNING, COMPLETED, CANCELLED, TIMED_OUT, FAILED), "
                  "current pass and, when finished, statistics.",
                  schema({{"jobId", jobIdProp()}}, {"jobId"}), rest));
  tools.push(tool("download_job_output_file", "The routed Specctra session (SES) of a finished job, Base64 in body.data.",
                  schema({{"jobId", jobIdProp()}}, {"jobId"}), rest));
  tools.push(tool("get_system_environment",
                  "Runtime environment of the routing engine (version, OS, architecture, compiler, CPU cores, RAM).",
                  schema({}), rest));
  Json logsInput = schema({{"jobId", jobIdProp()},
                           {"level", prop("string", "C++ only: lowest level returned, TRACE..ERROR (default INFO).")},
                           {"limit", prop("integer", "C++ only: return only the last n entries.")}},
                          {"jobId"});
  tools.push(tool("get_job_logs",
                  "Log entries of a job ({timestamp, type, message, topic}). Lines of worker threads are "
                  "given to every job running at that time.",
                  logsInput, rest));
  tools.push(tool("get_session_logs", "Log entries of all the jobs of a session, in time order.",
                  schema({{"sessionId", prop("string", "Session id.")},
                          {"level", prop("string", "C++ only: lowest level returned (default INFO).")},
                          {"limit", prop("integer", "C++ only: return only the last n entries.")}},
                         {"sessionId"}),
                  rest));
  tools.push(tool("get_job_drc_report",
                  "DRC report of a job in KiCad JSON (https://schemas.kicad.org/drc.v1.json): clearance "
                  "violations, unconnected items, dangling tracks and vias, coordinates in mm. On the routed "
                  "board when the job has finished, else on the input design. compact=true returns totals and "
                  "the first 10 entries of each list.",
                  schema({{"jobId", jobIdProp()},
                          {"compact", prop("boolean", "Token saving summary instead of the full report.")},
                          {"kicadCoordinates", prop("boolean", "C++ only: positions in KiCad coordinates (y down) instead of the DSN y.")}},
                         {"jobId"}),
                  rest));
  tools.push(tool("get_job_drc_summary", "Clearance violations and unrouted connections of a finished job.",
                  schema({{"jobId", jobIdProp()}}, {"jobId"}), rest));
  tools.push(tool("autoroute_board",
                  "Routes a board in one turn: reads the design, routes it within timeoutSeconds and returns "
                  "statistics, the requested outputs and a DRC summary.",
                  schema({{"filePath", prop("string", "Path of the Specctra DSN design.")},
                          {"fileContent", prop("string", "DSN design text (instead of filePath).")},
                          {"outputFormats", Json::object({{"type", "array"},
                                                          {"items", Json::object({{"type", "string"}})},
                                                          {"description", "SES and/or DRC_SUMMARY (default SES)."}})},
                          {"outputPath", prop("string", "C++ only: write the SES here instead of returning it.")},
                          {"timeoutSeconds", prop("integer", "Routing budget in seconds (default 300).")},
                          {"routerSettings", settingsProp()},
                          {"expectedRevision", expectedRevisionProp()}}),
                  rest));
  tools.push(tool("encode_base64",
                  "Encodes a UTF-8 text (like a DSN file) into Base64. Use this tool instead of shell commands.",
                  schema({{"text", prop("string", "The UTF-8 text to encode.")}}, {"text"}),
                  schema({{"base64", prop("string", "The Base64 string.")}}, {"base64"})));
  tools.push(tool("decode_base64",
                  "Decodes a Base64 string (like a routed SES) into UTF-8 text. Use this tool instead of shell commands.",
                  schema({{"base64", prop("string", "The Base64 string to decode.")}}, {"base64"}),
                  schema({{"text", prop("string", "The decoded text.")}}, {"text"})));
  tools.push(tool("upload_job_input_from_local_file",
                  "Reads a local design file (Specctra DSN) and sets it as the input of a job, without passing "
                  "its content through the context.",
                  schema({{"jobId", jobIdProp()}, {"filePath", prop("string", "Absolute or relative path of the DSN file.")}},
                         {"jobId", "filePath"}),
                  schema({{"message", prop("string", "What was done.")}}, {"message"})));
  tools.push(tool("download_job_output_to_local_file",
                  "Writes the routed session (SES) of a finished job to a local file.",
                  schema({{"jobId", jobIdProp()}, {"filePath", prop("string", "Where to write the SES file.")}},
                         {"jobId", "filePath"}),
                  schema({{"message", prop("string", "What was done.")}}, {"message"})));
  Json zoneItem = schema(
      {{"id", prop("integer", "Zone number (the zone N of the zoned routing log).")},
       {"rectMm", prop("object", "Rectangle in KiCad coordinates (y down): xMinMm, yMinMm, xMaxMm, yMaxMm.")},
       {"centreMm", prop("object", "Mean midpoint of the local connections, KiCad coordinates: xMm, yMm.")},
       {"x0Mm", prop("number", "Rectangle, left (mm, DSN coordinates, y up; kept for compatibility).")},
       {"y0Mm", prop("number", "Rectangle, bottom.")},
       {"x1Mm", prop("number", "Rectangle, right.")},
       {"y1Mm", prop("number", "Rectangle, top.")},
       {"widthMm", prop("number", "Rectangle width.")},
       {"heightMm", prop("number", "Rectangle height.")},
       {"centreXMm", prop("number", "Mean midpoint of the local connections, x.")},
       {"centreYMm", prop("number", "Mean midpoint of the local connections, y.")},
       {"localConnections", prop("integer", "Connections with both pins in the zone (routed by its thread).")},
       {"backbones", prop("integer", "Connections leaving the zone (cut at a stub via on the border).")},
       {"airlineLengthMm", prop("number", "Total airline length of the local connections.")},
       {"netCount", prop("integer", "Nets with a local connection or a backbone in the zone.")},
       {"nets", Json::object({{"type", "array"}, {"items", Json::object({{"type", "string"}})},
                              {"description", "Net names (only with includeNets)."}})}});
  tools.push(tool("get_board_zones",
                  "C++ only. The zones of the zoned router (router.autorouter.zoned) for a design, without "
                  "routing: an array of rectangles with their local connections and backbones.",
                  schema({{"filePath", prop("string", "Path of the Specctra DSN design.")},
                          {"fileContent", prop("string", "DSN design text (instead of filePath).")},
                          {"jobId", prop("string", "Use the input and settings of this job instead.")},
                          {"persistence", prop("number", "Hill separation, 0..1 (default zoned_persistence or 0.2).")},
                          {"minConnections", prop("integer", "Least local connections of a zone (default zoned_min_connections or 16).")},
                          {"includeNets", prop("boolean", "List the net names of each zone.")},
                          {"expectedRevision", expectedRevisionProp()}}),
                  withEnvelope(schema({{"design", prop("string", "Design name.")},
                          {"unit", prop("string", "mm")},
                          {"persistence", prop("number", "Persistence used.")},
                          {"minConnections", prop("integer", "Minimum used.")},
                          {"openConnections", prop("integer", "Open connections of the routed, non plane nets.")},
                          {"localConnections", prop("integer", "Local to a zone.")},
                          {"backboneConnections", prop("integer", "Leaving a zone.")},
                          {"unzonedConnections", prop("integer", "In no zone.")},
                          {"zones", Json::object({{"type", "array"}, {"items", zoneItem}})}}))));
  tools.push(tool(
      "extract_zone_model",
      "C++ only. One zone of get_board_zones as a cadmust-model/1 board model for the CadMust-Neo placer "
      "(optimize_placement), in KiCad coordinates (nm, y down). The members are the components whose origin "
      "lies in the zone rectangle. The outline grows about the zone until the footprints fill at most `fill` "
      "of it, so the placer can move them. Every remote end of a connection leaving the zone becomes a locked "
      "one-pad footprint FR_EDGE_<n> with its net, on the outline where the ray from the zone centre to the "
      "remote end leaves it. Plane nets are excluded. Give the same persistence and minConnections as "
      "get_board_zones.",
      schema({{"filePath", prop("string", "Path of the Specctra DSN design.")},
              {"fileContent", prop("string", "DSN design text (instead of filePath).")},
              {"jobId", prop("string", "Use the input and settings of this job instead.")},
              {"zoneId", prop("integer", "Zone id from get_board_zones (1-based).")},
              {"persistence", prop("number", "As in get_board_zones (default zoned_persistence or 0.2).")},
              {"minConnections", prop("integer", "As in get_board_zones (default zoned_min_connections or 16).")},
              {"fill", prop("number", "Largest share of the outline the footprints may cover, 0..1 (default 0.5).")},
              {"allowedAngles", Json::object({{"type", "array"},
                                              {"items", Json::object({{"type", "number"}})},
                                              {"description", "Orientations (KiCad degrees) every moveable footprint "
                                                              "may take, e.g. [0, 180]; written as allowed_angles_deg "
                                                              "(CadMust-Neo C++). Default: any."}})},
              {"routingHalo", prop("number", "Escape room around each footprint: this scale x (track width + "
                                             "clearance) x the signal pads of its busiest side / the signal layers, "
                                             "written as the footprint's clearance ring (default 0 = none).")},
              {"allowedAnglesByReference", prop("object", "Per reference, e.g. {\"U3\": [0, 90]}; wins over "
                                                          "allowedAngles.")},
              {"outputPath", prop("string", "Write the model here; without it the model is returned inline.")},
              {"expectedRevision", expectedRevisionProp()}},
             {"zoneId"}),
      withEnvelope(schema({{"zone", prop("integer", "Zone id.")},
              {"footprints", prop("integer", "Components of the zone.")},
              {"moveable", prop("integer", "Not position fixed.")},
              {"edgePads", prop("integer", "FR_EDGE_ footprints for the remote ends.")},
              {"outline", prop("object", "Outline of the model, mm (KiCad coordinates).")},
              {"zoneRect", prop("object", "Zone rectangle, mm (KiCad coordinates).")},
              {"fill", prop("number", "Share of the outline the footprints cover.")},
              {"outputPath", prop("string", "Where the model was written.")},
              {"model", prop("object", "The model, when outputPath is not given.")}}))));
  tools.push(tool(
      "check_zone_placement",
      "C++ only. A zone model placed by CadMust-Neo (optimize_placement output) back against the design: the "
      "new placement of every component (KiCad mm, angle, side), the area they really take (cropped to the "
      "footprints), how far it grows past the area the same footprints took before and past the board "
      "outline (per side, mm), and the components outside the zone it collides with. Changes nothing: the "
      "coordinator decides whether to move neighbours or enlarge the board.",
      schema({{"filePath", prop("string", "Path of the Specctra DSN design (the original).")},
              {"fileContent", prop("string", "DSN design text (instead of filePath).")},
              {"jobId", prop("string", "Use the input of this job instead.")},
              {"modelPath", prop("string", "Path of the optimized cadmust-model/1 file.")},
              {"model", prop("object", "The optimized model inline (instead of modelPath).")},
              {"expectedRevision", expectedRevisionProp()}}),
      withEnvelope(schema({{"placements", Json::object({{"type", "array"}, {"items", Json::object({{"type", "object"}})},
                                          {"description", "reference, xMm, yMm, angleDeg, side, moved, ..."}})},
              {"croppedArea", prop("object", "Area of the placed footprints, mm.")},
              {"originalArea", prop("object", "Area the same footprints took before, mm.")},
              {"fitsOriginalArea", prop("boolean", "The cropped area lies in the original one.")},
              {"areaGrowth", prop("object", "leftMm, rightMm, topMm, bottomMm past the original area.")},
              {"collisions", Json::object({{"type", "array"}, {"items", Json::object({{"type", "object"}})},
                                          {"description", "Footprint boxes overlapping components outside the zone."}})},
              {"fitsBoard", prop("boolean", "The cropped area lies in the board outline.")},
              {"boardGrowth", prop("object", "leftMm, rightMm, topMm, bottomMm past the board outline.")}}))));
  tools.push(tool("get_tool_task",
                   "State of a tool call started with async: true (place_route_zone, route_zone_placement); "
                   "when done, its result.",
                   schema({{"taskId", prop("string", "From the async call.")}}, {"taskId"}),
                   schema({{"taskId", prop("string", "The task.")},
                           {"tool", prop("string", "The tool called.")},
                           {"state", prop("string", "RUNNING, COMPLETED or FAILED.")},
                           {"seconds", prop("number", "Time since the start (to the end when done).")},
                           {"result", prop("object", "The tool's answer, when done.")},
                           {"isError", prop("boolean", "The tool answered with an error.")}})));
  tools.push(tool(
      "place_route_zone",
      "C++ only: places one zone piece by piece and routes it at once. The part with the most signal pins stays "
      "at its place, turned so its pins face their long connections; then each part goes, in order of the nets "
      "it shares with the placed ones, to the free spot nearest the pins it connects to, and the zone is "
      "routed; when it leaves connections open, other spots are tried. Writes the placed zone model "
      "(cadmust-model/1); route_zone_placement checks it from scratch.",
      schema({{"filePath", prop("string", "Path of the Specctra DSN design.")},
              {"fileContent", prop("string", "DSN design text (instead of filePath).")},
              {"jobId", prop("string", "Use the input of this job.")},
              {"zoneId", prop("integer", "Zone number (get_board_zones).")},
              {"persistence", prop("number", "As get_board_zones.")},
              {"minConnections", prop("integer", "As get_board_zones.")},
              {"fill", prop("number", "Outline of the zone as extract_zone_model (default 0.5).")},
              {"spacingMm", prop("number", "Free space between bodies (default 2 x (track width + clearance)).")},
              {"stepMm", prop("number", "Grid of the candidate positions (default 0.5).")},
              {"searchRadiusMm", prop("number", "Search radius around the target of a part (default 15).")},
              {"candidates", prop("integer", "Positions routed per part at most (default 3).")},
              {"passesPerPart", prop("integer", "Autorouter passes after each part (default 3).")},
              {"focused", prop("boolean", "After each part route only its nets, with the copper of the "
                                          "other nets fixed (default true); false routes the whole zone.")},
              {"finalPasses", prop("integer", "Passes of the last full routing (default: the job's).")},
              {"finalShare", prop("number", "Share of timeoutSeconds kept for the last full routing (default "
                                            "0.25); it is kept only when it leaves fewer connections open.")},
              {"keepConnectors", prop("boolean", "Connectors (references J, P, CN, X, CON, USB) keep their "
                                                 "place (default true).")},
              {"timeoutSeconds", prop("number", "Hard cap in seconds (default none: the budget from "
                                                "secondsPerPart; 600 when secondsPerPart is 0).")},
              {"secondsPerPart", prop("number", "Budget = timeoutFactor x secondsPerPart x moveable parts (default "
                                                "12.5 s, the median of the benchmarks; 0 = timeoutSeconds only).")},
              {"timeoutFactor", prop("number", "Margin on the benchmark time (default 2).")},
              {"stopOnTimeout", prop("boolean", "Out of time: stop and give the zone back with a diagnosis, nothing "
                                                "written into the board (default true); false puts the rest "
                                                "down without routing.")},
              {"priorityNets", Json::object({{"type", "array"}, {"items", Json::object({{"type", "string"}})},
                                             {"description", "Nets that must arrive (e.g. the ones left open by "
                                                             "an earlier run), most important first: the order "
                                                             "is a rank. Their parts go first (an earlier net "
                                                             "sooner); a spot wins when it leaves fewer open on "
                                                             "the first net, then on the second, and so on, then "
                                                             "fewer open in all; room is kept around their pins. "
                                                             "Nets closed in earlier runs of the zone are added "
                                                             "after these (rememberClosedNets)."}})},
              {"rememberClosedNets", prop("boolean", "Memory of the zone (default true): priority nets that "
                                                     "arrived in earlier runs of this design and zone go after "
                                                     "priorityNets, so they do not open again; the nets that "
                                                     "arrive in this run are added. Kept by the server and, for "
                                                     "a filePath design, in <filePath>.zone-memory.json. "
                                                     "Results: priorityNetsUsed, rememberedNets, "
                                                     "newlyRemembered, rememberedButOpen.")},
              {"forgetClosedNets", prop("boolean", "Clear the memory of this zone before the run (default "
                                                   "false), e.g. after the zone or the design changed.")},
              {"reserveMm", prop("number", "Half size of the room kept around a priority pin (default: a via).")},
              {"growMm", prop("number", "Grow the zone rectangle on every side (it takes in the parts there).")},
              {"async", asyncProp()},
              {"rectMm", Json::object({{"type", "array"}, {"items", Json::object({{"type", "number"}})},
                                       {"description", "Zone rectangle [x0, y0, x1, y1] in KiCad mm, instead of "
                                                       "the zone's (the parts inside are placed)."}})},
              {"outputPath", prop("string", "Write the placed model here; without it the model is inline.")},
              {"outputSesPath", prop("string", "Write a Specctra session here: the whole board with the zone parts "
                                               "at their new places and the zone routed as the placer routed it "
                                               "(the wiring of the zone's nets outside the zone is taken out).")},
              {"expectedRevision", expectedRevisionProp()}},
             {"zoneId"}),
      withEnvelope(schema({{"anchor", prop("string", "The first part placed.")},
                           {"unroutedAfter", prop("integer", "Open connections after the last routing.")},
                           {"parts", prop("array", "Order, reference, KiCad mm and angle, turn, tries, "
                                                   "openAfter, routed.")}}))));
  Json zoneRouting = prop("object", "localConnections, backbones, stubsPlaced, stubsMissing, rippedUp, unroutedBefore, "
                                    "unroutedAfter, completion, traces, vias, traceLengthMm, setupSeconds, "
                                    "routeSeconds, violationsBefore.");
  tools.push(tool(
      "route_zone_placement",
      "C++ only: routes a placed zone model to measure how routable the placement is. Applies the model's "
      "placements to the design (FR_EDGE_ pads skipped), then routes the rectangle of the model outline as a "
      "zone of the zoned router (connections leaving it end at stub vias on its border) and, with "
      "compareOriginal, the same rectangle with the original placement. Changes no file unless "
      "outputDsnPath is given.",
      schema({{"filePath", prop("string", "Path of the Specctra DSN design.")},
              {"fileContent", prop("string", "DSN design text (instead of filePath).")},
              {"jobId", prop("string", "Use the input of this job.")},
              {"modelPath", prop("string", "The placed (optimized) zone model.")},
              {"model", prop("object", "The placed model inline (instead of modelPath).")},
              {"ripUp", prop("boolean", "Remove the traces and vias of the nets with a pin in the zone first, so "
                                        "both placements are routed from scratch (default true).")},
              {"compareOriginal", prop("boolean", "Route the original placement too (default true).")},
              {"timeoutSeconds", prop("number", "Routing budget of each run in seconds (default 300).")},
              {"outputDsnPath", prop("string", "Write the design with the placements applied here.")},
              {"async", asyncProp()},
              {"expectedRevision", expectedRevisionProp()}}),
      withEnvelope(schema({{"placementsApplied", prop("object", "applied (count), unit, unknownReferences.")},
                           {"placed", zoneRouting},
                           {"original", zoneRouting},
                           {"comparison", prop("object", "unroutedDelta, viasDelta, traceLengthDeltaMm, better "
                                                         "(placed minus original).")}}))));
  tools.push(tool(
      "list_router_settings",
      "Every router setting that can be given on the fly (the settings / routerSettings argument of the "
      "routing and zone tools, update_job_settings, or --router.<path>=<value> on the CLI): path, type, "
      "default, meaning. With filePath / fileContent / jobId (and settings) it also gives the value that "
      "applies to that design (defaults < DSN < job settings < settings). Read it before tuning a run.",
      schema({{"filter", prop("string", "Only paths or descriptions containing this text (case-insensitive), "
                                        "e.g. fanout, plane, via.")},
              {"group", prop("string", "Only one group: autorouter, fanout, optimizer, scoring, router_scoring, "
                                       "optimizer_scoring, board.")},
              {"filePath", prop("string", "Optional design: show the values that apply to it.")},
              {"fileContent", prop("string", "Optional DSN text instead of filePath.")},
              {"jobId", prop("string", "Optional job: its design and its settings.")}}),
      schema({{"count", prop("integer", "Settings listed.")},
              {"usage", prop("string", "How to pass them.")},
              {"settings", prop("array", "{path, cli, group, type, default, value, description}.")}})));
  // ---- Board post-processing tools (PcbTools.hpp), C++ only ----
  auto stringArrayProp = [](const std::string& description) {
    return Json::object({{"type", "array"}, {"items", Json::object({{"type", "string"}})}, {"description", description}});
  };
  tools.push(tool(
      "release_nets",
      "C++ only. DSN to DSN, for a partial rip-up and reroute: the wires and vias of the nets whose name starts "
      "with one of netPrefixes (and is not in excludeNets) get the type releasedType (default route, so the router "
      "may rip them up); every other wire and via gets lockedType (default fix), and so does any item that also "
      "appears in the wiring of the protected design (protectedFilePath: same net, layer and endpoints, rounded to "
      "keyRoundingUm). layerTypes changes the (type ...) of structure layers, e.g. {\"GND_PLANE1\": \"power\"}. The "
      "result goes to outputPath; the design itself comes from filePath, fileContent or jobId. It does not touch "
      "any KiCad board: the tracks of the .kicad_pcb that the SES is imported into must be locked by KiCad, and "
      "releasedItemsPath writes the released items (KiCad mm, y down) for that.",
      schema({{"filePath", prop("string", "Path of the Specctra DSN design (required here; the server also takes fileContent or jobId in its place).")},
              {"fileContent", prop("string", "DSN design text (instead of filePath).")},
              {"jobId", prop("string", "Use the input of this job instead.")},
              {"outputPath", prop("string", "Where to write the new DSN.")},
              {"netPrefixes", stringArrayProp("Net name prefixes to release (or one comma separated string).")},
              {"excludeNets", stringArrayProp("Exact net names never released.")},
              {"protectedFilePath", prop("string", "DSN whose wiring stays protected (e.g. the hand routed original).")},
              {"protectedFileContent", prop("string", "Its text, instead of protectedFilePath.")},
              {"releasedType", prop("string", "Type of the released items (default route).")},
              {"lockedType", prop("string", "Type of the others (default fix).")},
              {"lockOthers", prop("boolean", "Give lockedType to everything else (default true); false leaves it as is.")},
              {"keyRoundingUm", prop("number", "Rounding of the geometric key, in um (default 20).")},
              {"layerTypes", prop("object", "New type by layer name, e.g. {\"GND_PLANE1\": \"power\"}.")},
              {"topNets", prop("integer", "Nets listed in the report by number of released items (default 12).")},
              {"releasedItemsPath", prop("string", "Write the released items here as JSON.")}},
             {"filePath", "netPrefixes", "outputPath"}),
      schema({{"released", prop("object", "wires, vias, nets, topNets.")},
              {"locked", prop("object", "wires, vias, protectedKept.")},
              {"layerTypesChanged", prop("array", "{layer, from, to}.")},
              {"layersNotFound", prop("array", "Layers of layerTypes the design does not have.")},
              {"warnings", prop("array", "Points to look at.")},
              {"board_revision", prop("string", "Revision (hash) of the new DSN.")},
              {"input_revision", prop("string", "Revision (hash) of the DSN read.")},
              {"outputPath", prop("string", "The file written.")}})));
  tools.push(tool(
      "pair_route_ratio",
      "C++ only. For differential pairs: the straight line between the pads at the two ends of each route "
      "(from the design's pad centres) against the route length you measured, per pair: straight distance of P and "
      "N, route / straight ratio (a straight line shorter than minDistanceMm counts as minDistanceMm) and skew. "
      "Each pair is {name, padsP: [\"REF.PIN\", \"REF.PIN\"], padsN: [...], lengthP?, lengthN?}. A pad that does "
      "not exist is reported, not an error. Positions are KiCad mm (y down).",
      schema({{"filePath", prop("string", "Path of the Specctra DSN design (required here; the server also takes fileContent or jobId in its place).")},
              {"fileContent", prop("string", "DSN design text (instead of filePath).")},
              {"jobId", prop("string", "Use the input and settings of this job instead.")},
              {"pairs", Json::object({{"type", "array"},
                                      {"items", Json::object({{"type", "object"}})},
                                      {"description", "Pairs: {name, padsP:[a,b], padsN:[a,b], lengthP?, lengthN?} "
                                                      "(lengths in mm)."}})},
              {"minDistanceMm", prop("number", "Least straight distance used in a ratio, in mm (default 0.1).")},
              {"padSeparator", prop("string", "Separator of reference and pin in a pad name (default \".\").")},
              {"netTailChars", prop("integer", "Net names in the table: keep only the last n characters (default all).")},
              {"table", prop("boolean", "Also return a text table (default false).")},
              {"nameWidth", prop("integer", "Width of the name column of the table (default 22).")},
              {"expectedRevision", expectedRevisionProp()}},
             {"filePath", "pairs"}),
      withEnvelope(schema({{"pairs", prop("array", "One entry per pair.")},
                           {"missingPads", prop("array", "Pad names that are not in the design.")},
                           {"table", prop("string", "Text table (with table: true).")}}))));
  tools.push(tool(
      "repair_ses",
      "C++ only. SES to SES, from a KiCad DRC JSON of the board that the SES was imported into (positions in "
      "mm, KiCad y down): (1) for each via of the annularTypes violations the drill becomes diameter - "
      "drillDeltaMm (not below minDrillMm), which in the SES is the padstack name <prefix>_<diameter>:<drill>_um; "
      "the padstack is added to the library when it is missing; (2) the track segments of trackDanglingTypes and "
      "the vias of viaDanglingTypes are removed. An item is found by net and position within matchToleranceMm; a "
      "track segment also by the length in its description. KiCad's import replaces the drill of the padstack "
      "named like the board's default via by the net class drill; see substitutedDrillStepUm. The SES comes from "
      "sesPath or from the routed output of jobId; the result goes to outputPath. Zones must be refilled in KiCad "
      "after importing it.",
      schema({{"sesPath", prop("string", "Path of the SES to repair (required here; the server also takes the routed output of jobId in its place).")},
              {"jobId", prop("string", "Use the routed output of this job instead of sesPath.")},
              {"drcPath", prop("string", "Path of the KiCad DRC JSON, kicad-cli pcb drc --format json (required here; the server also takes drcContent in its place).")},
              {"drcContent", prop("string", "The DRC JSON text, instead of drcPath.")},
              {"outputPath", prop("string", "Where to write the repaired SES.")},
              {"drillDeltaMm", prop("number", "New drill = via diameter minus this, in mm (default 0.30).")},
              {"minDrillMm", prop("number", "Smallest drill allowed, in mm (default 0.2).")},
              {"annularTypes", stringArrayProp("DRC types of the vias to retune (default annular_width).")},
              {"trackDanglingTypes", stringArrayProp("DRC types of the track segments to remove (default track_dangling).")},
              {"viaDanglingTypes", stringArrayProp("DRC types of the vias to remove (default via_dangling).")},
              {"matchToleranceMm", prop("number", "Position tolerance, in mm (default 0.05).")},
              {"lengthToleranceMm", prop("number", "Length tolerance for dangling tracks, in mm (default 0.01); negative: ignore the length.")},
              {"addPadstacks", prop("boolean", "Add a missing padstack to the library (default true).")},
              {"substitutedDrillStepUm", prop("number", "A via the DRC flags although its padstack already has the wanted drill "
                                                        "(KiCad replaced it by the net class drill, as it does for 600:300 on a "
                                                        "power net) gets this much less drill, in um (default 1; 0: leave it).")},
              {"ignoredWireTypes", stringArrayProp("SES wires with these (type ...) are locked tracks that KiCad does not import "
                                                   "and are never touched (default protect, fix).")}},
             {"sesPath", "drcPath", "outputPath"}),
      schema({{"annular", prop("object", "violations, retuned, alreadyOk, notFixable, unmatched.")},
              {"dangling", prop("object", "tracksRemoved, viasRemoved, ambiguous, unmatched.")},
              {"padstacksAdded", prop("array", "Padstack names added to the library.")},
              {"warnings", prop("array", "Points to look at.")},
              {"outputPath", prop("string", "The file written.")}})));
  // Every tool that reads a design takes router settings for that call.
  Json withSettings = Json::array();
  for (Json t : tools.items()) {
    Json input = t["inputSchema"];
    Json props = input["properties"];
    if (props.isObject() && props.find("filePath") != nullptr && props.find("settings") == nullptr &&
        props.find("routerSettings") == nullptr && t["name"].asString() != "list_router_settings" &&
        t["name"].asString() != "upload_job_input_from_local_file" &&
        t["name"].asString() != "download_job_output_to_local_file") {
      props.set("settings", settingsProp());
      input.set("properties", props);
      t.set("inputSchema", input);
    }
    withSettings.push(t);
  }
  return withSettings;
}

}  // namespace

McpServer::McpServer() {
  logSinkId_ = Log::addSink(
      [this](const logger::LogRecord& r) { onLog(r.timestamp, static_cast<int>(r.level), r.message, r.context); },
      logger::LogLevel::Debug);
}

McpServer::~McpServer() {
  shutdown(true);
  Log::removeSink(logSinkId_);
}

size_t McpServer::setBaseSettings(const std::vector<std::string>& settingsArgs) {
  // Like the command line of Freerouting: a bad setting is logged and skipped, the server starts.
  std::vector<std::string> kept;
  for (const std::string& a : settingsArgs) {
    try {
      validateSettings({a});
      kept.push_back(a);
    } catch (const std::exception& e) {
      Log::warn(std::string("Router setting of the command line ignored: ") + e.what());
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  baseSettingsArgs_ = std::move(kept);
  return baseSettingsArgs_.size();
}

void McpServer::setRuntimeInfo(std::string commandLine, std::string allocator) {
  std::lock_guard<std::mutex> lock(mutex_);
  commandLine_ = std::move(commandLine);
  allocator_ = std::move(allocator);
}

void McpServer::onLog(const std::string& timestamp, int level, const std::string& message, const std::string& context) {
  constexpr size_t kMaxLinesPerJob = 50000;
  std::lock_guard<std::mutex> lock(logMutex_);
  auto add = [&](const std::string& jobId) {
    std::vector<LogLine>& lines = jobLogs_[jobId];
    if (lines.size() >= kMaxLinesPerJob) lines.erase(lines.begin(), lines.begin() + kMaxLinesPerJob / 10);
    lines.push_back({timestamp, level, message, jobId});
  };
  if (!context.empty()) {
    if (jobLogs_.count(context) != 0) add(context);
    return;
  }
  // A line of a worker thread without context: every running job gets it.
  for (const std::string& jobId : runningJobIds_) add(jobId);
}

std::vector<McpServer::LogLine> McpServer::logsOf(const std::vector<std::string>& jobIds, int minLevel, size_t limit) {
  std::vector<LogLine> out;
  {
    std::lock_guard<std::mutex> lock(logMutex_);
    for (const std::string& jobId : jobIds) {
      auto it = jobLogs_.find(jobId);
      if (it == jobLogs_.end()) continue;
      for (const LogLine& line : it->second) {
        if (line.level >= minLevel) out.push_back(line);
      }
    }
  }
  std::stable_sort(out.begin(), out.end(), [](const LogLine& a, const LogLine& b) { return a.timestamp < b.timestamp; });
  if (limit > 0 && out.size() > limit) out.erase(out.begin(), out.end() - static_cast<long>(limit));
  return out;
}

void McpServer::shutdown(bool cancel) {
  std::vector<std::shared_ptr<McpJob>> jobs;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [id, job] : jobs_) jobs.push_back(job);
  }
  for (const auto& job : jobs) {
    if (cancel) {
      job->cancelRequested = true;
      std::lock_guard<std::mutex> lock(job->mutex);
      if (job->routingJob) job->routingJob->thread->requestStop();
    }
  }
  for (const auto& job : jobs) {
    if (job->worker.joinable()) job->worker.join();
  }
}

void McpServer::run(std::istream& in, std::ostream& out) {
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind("\xEF\xBB\xBF", 0) == 0) line.erase(0, 3);  // UTF-8 byte order mark
    if (line.find_first_not_of(" \t") == std::string::npos) continue;
    Json response;
    try {
      Json request = Json::parse(line);
      if (request.isArray()) {  // JSON-RPC batch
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

Json McpServer::handle(const Json& request) {
  const Json* idPtr = request.find("id");
  bool notification = idPtr == nullptr;
  Json id = notification ? Json() : *idPtr;
  auto reply = [&](Json result) {
    return Json::object({{"jsonrpc", "2.0"}, {"id", id}, {"result", std::move(result)}});
  };
  auto fail = [&](int code, const std::string& message) {
    return Json::object({{"jsonrpc", "2.0"}, {"id", id}, {"error", Json::object({{"code", code}, {"message", message}})}});
  };
  if (!request.isObject() || !request["method"].isString()) {
    return notification ? Json() : fail(-32600, "Invalid request");
  }
  const std::string& method = request["method"].asString();
  const Json& params = request["params"];
  try {
    if (method == "initialize") return reply(handleInitialize(params));
    if (method.rfind("notifications/", 0) == 0) return Json();
    if (notification) return Json();
    if (method == "ping") return reply(Json::object());
    if (method == "tools/list") return reply(handleToolsList());
    if (method == "tools/call") {
      if (!params["name"].isString()) return fail(-32602, "Missing tool name");
      bool known = false;
      const Json tools = toolList();
      for (const Json& t : tools.items()) known = known || t["name"].asString() == params["name"].asString();
      if (!known) return fail(-32601, "Unknown tool: " + params["name"].asString());
      return reply(handleToolsCall(params));
    }
    if (method == "resources/list") return reply(Json::object({{"resources", Json::array()}}));
    if (method == "prompts/list") return reply(Json::object({{"prompts", Json::array()}}));
    return fail(-32601, "Method not found: " + method);
  } catch (const std::exception& e) {
    return notification ? Json() : fail(-32603, e.what());
  }
}

Json McpServer::handleInitialize(const Json& params) {
  const Json& clientInfo = params["clientInfo"];
  if (clientInfo.isObject()) {
    std::string name = clientInfo["name"].isString() ? clientInfo["name"].asString() : "Unknown";
    std::string version = clientInfo["version"].isString() ? clientInfo["version"].asString() : "1.0";
    std::lock_guard<std::mutex> lock(mutex_);
    clientInfo_ = name + "/" + version;
  }
  std::string protocol = "2024-11-05";
  if (params["protocolVersion"].isString()) {
    const std::string& requested = params["protocolVersion"].asString();
    if (requested == "2025-03-26" || requested == "2025-06-18" || requested == "2024-11-05") protocol = requested;
  }
  Json serverInfo = Json::object({{"name", "Freerouting MCP"}, {"version", FREEROUTING_CPP_VERSION}});
  return Json::object({{"protocolVersion", protocol},
                       {"serverName", "Freerouting MCP"},
                       {"serverVersion", FREEROUTING_CPP_VERSION},
                       {"serverInfo", serverInfo},
                       {"capabilities", Json::object({{"tools", Json::object()}})},
                       {"instructions",
                        "Freerouting C++ (local). Prefer autoroute_board for one-turn routing. Multi-turn: "
                        "create_session, enqueue_job, upload_job_input_from_local_file, optional update_job_settings, "
                        "start_job, poll get_job_details every 2-5 s, download_job_output_to_local_file. "
                        "get_board_zones lists the zones of the zoned router. Every router setting can be given "
                        "per call: settings on the zone tools, enqueue_job, start_job and update_job_settings, "
                        "routerSettings on autoroute_board; list_router_settings lists them with defaults and "
                        "meaning."}});
}

Json McpServer::handleToolsList() { return Json::object({{"tools", toolList()}}); }

Json McpServer::handleToolsCall(const Json& params) {
  const std::string& name = params["name"].asString();
  Json arguments = params["arguments"].isObject() ? params["arguments"] : Json::object();
  bool isError = false;
  Json structured;
  try {
    if (name == "get_tool_task") {
      structured = toolTaskJson(arguments, isError);
    } else if (asyncTool(name) && arguments["async"].isBool() && arguments["async"].asBool()) {
      auto task = std::make_shared<McpToolTask>();
      task->id = newUuid();
      task->tool = name;
      task->startedAt = Clock::now();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        toolTasks_[task->id] = task;
      }
      Json args = Json::object();
      for (const auto& [key, value] : arguments.members()) {
        if (key != "async") args.set(key, value);
      }
      std::thread([this, task, name, args]() {
        Log::setThreadContext(task->id);
        bool error = false;
        Json out;
        std::string state = "COMPLETED";
        try {
          out = callTool(name, args, error);
        } catch (const std::exception& e) {
          error = true;
          state = "FAILED";
          out = Json::object({{"error", std::string(e.what())}});
        }
        Log::setThreadContext("");
        std::lock_guard<std::mutex> lock(task->mutex);
        task->state = state;
        task->result = std::move(out);
        task->isError = error;
        task->finishedAt = Clock::now();
      }).detach();
      structured = Json::object({{"taskId", task->id},
                                 {"tool", name},
                                 {"state", "RUNNING"},
                                 {"next_actions", Json::array({action("get_tool_task",
                                                                      "get_tool_task(taskId=" + task->id +
                                                                          ") every minute or so until state is "
                                                                          "COMPLETED or FAILED.")})}});
    } else {
      structured = callTool(name, arguments, isError);
    }
  } catch (const std::exception& e) {
    Json result = Json::object({{"content", Json::array({Json::object({{"type", "text"}, {"text", e.what()}})})},
                                {"isError", true}});
    return result;
  }
  Json result = Json::object({{"content", Json::array({Json::object({{"type", "text"}, {"text", structured.dump()}})})}});
  if (isError) {
    result.set("isError", true);
    // a REST envelope keeps its schema even on errors; custom tools drop structuredContent
    if (structured.find("status") != nullptr) result.set("structuredContent", structured);
  } else {
    result.set("structuredContent", structured);
  }
  return result;
}

Json McpServer::toolTaskJson(const Json& args, bool& isError) {
  std::string id = args["taskId"].isString() ? args["taskId"].asString() : "";
  std::shared_ptr<McpToolTask> task;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = toolTasks_.find(id);
    if (it != toolTasks_.end()) task = it->second;
  }
  if (task == nullptr) {
    isError = true;
    Json known = Json::array();
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [taskId, t] : toolTasks_) known.push(Json(taskId));
    return Json::object({{"error", "no task " + id}, {"tasks", known}});
  }
  std::lock_guard<std::mutex> lock(task->mutex);
  auto end = task->finishedAt.value_or(Clock::now());
  Json out = Json::object({{"taskId", task->id},
                           {"tool", task->tool},
                           {"state", task->state},
                           {"seconds", std::chrono::duration<double>(end - task->startedAt).count()}});
  if (task->state != "RUNNING") {
    out.set("result", task->result);
    out.set("isError", task->isError);
  }
  return out;
}

std::shared_ptr<McpJob> McpServer::findJob(const std::string& id) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = jobs_.find(id);
  return it == jobs_.end() ? nullptr : it->second;
}

void McpServer::startJob(const std::shared_ptr<McpJob>& job) {
  {
    std::lock_guard<std::mutex> lock(job->mutex);
    job->state = "RUNNING";
    job->startedAt = Clock::now();
  }
  {
    std::lock_guard<std::mutex> lock(logMutex_);
    jobLogs_[job->id];
    runningJobIds_.push_back(job->id);
  }
  job->worker = std::thread([this, job]() {
    Log::setThreadContext(job->id);
    Log::info("Job " + job->id + " started: '" + job->inputName + "'.");
    auto routingJob = std::make_shared<core::RoutingJob>();
    routingJob->name = job->inputName;
    routingJob->shortName = std::filesystem::path(job->inputName).stem().string();
    if (job->timeoutSeconds && *job->timeoutSeconds > 0) {
      routingJob->timeoutAt = std::chrono::steady_clock::now() + std::chrono::seconds(*job->timeoutSeconds);
    }
    {
      std::lock_guard<std::mutex> lock(job->mutex);
      job->routingJob = routingJob;
    }
    std::string finalState = "COMPLETED";
    std::string error;
    try {
      if (!core::prepareDsnJob(*routingJob, job->inputBytes, job->inputName, job->settingsArgs, error)) {
        throw std::runtime_error("cannot read the design: " + error);
      }
      routingJob->debug.channel = debugview::channelName("job-" + job->id.substr(0, 8), job->inputName);
      routingJob->debug.design = job->inputName;
      debugview::DebugPublisher::publish(*routingJob, {"start", 0, "design loaded", true, std::nullopt, {}});
      if (job->cancelRequested) routingJob->thread->requestStop();
      routingJob->state = core::RoutingJobState::RUNNING;
      bool timedOut = false;
      {
        core::TimeoutWatch watch(*routingJob);  // job timeout (timeoutSeconds, jobTimeoutString, job_timeout)
        std::unique_ptr<autoroute::pipeline::RoutingPipeline> pipeline =
            autoroute::pipeline::RoutingPipeline::createForHeadless(*routingJob);
        pipeline->run();
        timedOut = watch.fired();
      }
      routingJob->state = timedOut ? core::RoutingJobState::TIMED_OUT : core::RoutingJobState::COMPLETED;
      debugview::DebugPublisher::publish(*routingJob, {"done", routingJob->getCurrentPass(),
                                                       timedOut ? "job timed out" : "job finished", true,
                                                       std::nullopt, {}});
      std::ostringstream ses;
      std::string sessionName = routingJob->name;
      io::specctra::SesWriter::write(*routingJob->board, ses, sessionName);
      Json stats = statisticsOf(*routingJob->board);
      Json drc = drcSummaryOf(*routingJob->board);
      if (job->cancelRequested) finalState = "CANCELLED";
      else if (routingJob->timeoutAt && std::chrono::steady_clock::now() >= *routingJob->timeoutAt) finalState = "TIMED_OUT";
      std::lock_guard<std::mutex> lock(job->mutex);
      job->outputSes = ses.str();
      job->statistics = stats;
      job->drcSummary = drc;
    } catch (const std::exception& e) {
      finalState = "FAILED";
      error = e.what();
      Log::error("MCP job " + job->id + " failed", &e);
    }
    Log::info("Job " + job->id + " finished: " + finalState + ".");
    {
      std::lock_guard<std::mutex> lock(logMutex_);
      runningJobIds_.erase(std::remove(runningJobIds_.begin(), runningJobIds_.end(), job->id), runningJobIds_.end());
    }
    Log::setThreadContext("");
    std::lock_guard<std::mutex> lock(job->mutex);
    job->state = finalState;
    job->error = finalState == "FAILED" ? error : "";
    job->finishedAt = Clock::now();
  });
}

Json McpServer::callTool(const std::string& name, const Json& args, bool& isError) {
  auto restError = [&](int status, const std::string& message) {
    isError = true;
    return restResult(status, errorBody(message));
  };
  auto jobOrNull = [&](std::shared_ptr<McpJob>& job) {
    std::string jobId = argString(args, "jobId");
    if (jobId.empty()) jobId = argString(args, "job_id");
    job = findJob(jobId);
    return job != nullptr;
  };
  auto jobJson = [&](McpJob& job) {
    std::lock_guard<std::mutex> lock(job.mutex);
    Json out = Json::object({{"id", job.id}, {"sessionId", job.sessionId}, {"name", job.name}, {"state", job.state},
                             {"createdAt", isoTime(job.createdAt)}});
    if (!job.inputName.empty()) {
      out.set("input", Json::object({{"filename", job.inputName}, {"size", static_cast<double>(job.inputBytes.size())}}));
      out.set("board_revision", boardRevision(job.inputBytes));
    }
    if (job.startedAt) out.set("startedAt", isoTime(*job.startedAt));
    if (job.finishedAt) out.set("finishedAt", isoTime(*job.finishedAt));
    if (job.startedAt) {
      Clock::time_point end = job.finishedAt ? *job.finishedAt : Clock::now();
      out.set("elapsedSeconds", std::chrono::duration<double>(end - *job.startedAt).count());
    }
    if (job.routingJob && job.state == "RUNNING") {
      out.set("stage", job.routingJob->stage == core::RoutingStage::OPTIMIZATION ? "OPTIMIZATION"
                       : job.routingJob->stage == core::RoutingStage::ROUTING     ? "ROUTING"
                                                                                  : "PREPARATION");
      out.set("currentPass", job.routingJob->getCurrentPass());
    }
    if (!job.statistics.isNull()) out.set("statistics", job.statistics);
    out.set("outputAvailable", !job.outputSes.empty());
    if (!job.error.empty()) out.set("error", job.error);
    return out;
  };

  // ---- custom tools ----
  if (name == "encode_base64") {
    if (!arg(args, "text").isString()) throw std::runtime_error("text is required");
    return Json::object({{"base64", base64Encode(arg(args, "text").asString())}});
  }
  if (name == "decode_base64") {
    if (!arg(args, "base64").isString()) throw std::runtime_error("base64 is required");
    return Json::object({{"text", base64Decode(arg(args, "base64").asString())}});
  }
  if (name == "upload_job_input_from_local_file") {
    std::shared_ptr<McpJob> job;
    if (!jobOrNull(job)) throw std::runtime_error("unknown jobId");
    std::string path = argString(args, "filePath");
    if (path.empty()) throw std::runtime_error("filePath is required");
    std::string bytes = readFile(path);
    std::lock_guard<std::mutex> lock(job->mutex);
    if (job->state != "QUEUED" && job->state != "READY_TO_START") throw std::runtime_error("the job has already started");
    job->inputBytes = std::move(bytes);
    job->inputName = std::filesystem::path(path).filename().string();
    job->state = "READY_TO_START";
    return Json::object({{"message", "Uploaded '" + path + "' (" + std::to_string(job->inputBytes.size()) +
                                         " bytes) as the input of job " + job->id + "."}});
  }
  if (name == "download_job_output_to_local_file") {
    std::shared_ptr<McpJob> job;
    if (!jobOrNull(job)) throw std::runtime_error("unknown jobId");
    std::string path = argString(args, "filePath");
    if (path.empty()) throw std::runtime_error("filePath is required");
    std::string ses;
    std::string state;
    {
      std::lock_guard<std::mutex> lock(job->mutex);
      ses = job->outputSes;
      state = job->state;
    }
    if (ses.empty()) throw std::runtime_error("job " + job->id + " has no output yet (state " + state + ")");
    writeFile(path, ses);
    return Json::object({{"message", "Saved the routed session (" + std::to_string(ses.size()) + " bytes) to '" + path + "'."}});
  }
  auto readDesign = [&](std::string& bytes, std::string& designName, std::vector<std::string>& settingsArgs) {
    designName = "design.dsn";
    if (std::string jobId = argString(args, "jobId"); !jobId.empty()) {
      std::shared_ptr<McpJob> job = findJob(jobId);
      if (job == nullptr) throw std::runtime_error("unknown jobId");
      std::lock_guard<std::mutex> lock(job->mutex);
      bytes = job->inputBytes;
      designName = job->inputName;
      settingsArgs = job->settingsArgs;
    } else {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        settingsArgs = baseSettingsArgs_;
      }
      if (arg(args, "fileContent").isString()) {
        bytes = arg(args, "fileContent").asString();
      } else if (std::string path = argString(args, "filePath"); !path.empty()) {
        bytes = readFile(path);
        designName = std::filesystem::path(path).filename().string();
      }
    }
    if (bytes.empty()) throw std::runtime_error("filePath, fileContent or jobId (with an input) is required");
    // Settings of this call, after the job's (later arguments win).
    if (arg(args, "settings").isObject()) {
      std::vector<std::string> extra;
      std::optional<int> unusedTimeout;
      std::vector<std::string> ignored;
      translateSettings(arg(args, "settings"), extra, unusedTimeout, ignored);
      if (!ignored.empty()) throw std::runtime_error("unknown setting: " + ignored.front() + " (see list_router_settings)");
      try {
        validateSettings(extra);
      } catch (const std::exception& e) {
        throw std::runtime_error(std::string("bad setting: ") + e.what() + " (see list_router_settings)");
      }
      settingsArgs.insert(settingsArgs.end(), extra.begin(), extra.end());
    }
  };
  auto staleAnswer = [&](const std::string& revision, const std::string& designName) -> std::optional<Json> {
    if (std::string expected = argString(args, "expectedRevision"); !expected.empty() && expected != revision) {
      return envelope("STALE_REVISION", revision, Json::array(), Json::array(),
                      Json::array({action("reload", "The design changed since revision " + expected +
                                                        ": read it again and recompute from revision " +
                                                        revision + ".")}),
                      Json::object({{"design", designName}, {"expected_revision", expected}}));
    }
    return std::nullopt;
  };
  auto prepareBoard = [&](core::RoutingJob& routingJob, const std::string& bytes, const std::string& designName,
                          const std::vector<std::string>& settingsArgs) {
    routingJob.name = designName;
    routingJob.shortName = std::filesystem::path(designName).stem().string();
    std::string error;
    if (!core::prepareDsnJob(routingJob, bytes, designName, settingsArgs, error)) {
      throw std::runtime_error("cannot read the design: " + error);
    }
    routingJob.debug.design = designName;
    routingJob.debug.channel = debugview::channelName(
        name, designName, arg(args, "zoneId").isNumber() ? static_cast<int>(arg(args, "zoneId").asNumber()) : 0);
  };
  // Reads the design of filePath / fileContent / jobId. When expectedRevision is given and differs
  // from the revision of the bytes, returns the STALE_REVISION answer instead of preparing the board.
  auto loadDesign = [&](core::RoutingJob& routingJob, std::string& designName,
                        std::string& revision) -> std::optional<Json> {
    std::string bytes;
    std::vector<std::string> settingsArgs;
    readDesign(bytes, designName, settingsArgs);
    revision = boardRevision(bytes);
    if (std::optional<Json> stale = staleAnswer(revision, designName)) return stale;
    prepareBoard(routingJob, bytes, designName, settingsArgs);
    return std::nullopt;
  };
  auto zoneParameters = [&](core::RoutingJob& routingJob, double& persistence, int& minConnections) {
    const settings::AutorouterSettings& autorouter = *routingJob.routerSettings->autorouter;
    persistence = arg(args, "persistence").isNumber() ? arg(args, "persistence").asNumber()
                                                      : autorouter.zonedPersistence.value_or(0.2);
    minConnections = arg(args, "minConnections").isNumber() ? static_cast<int>(arg(args, "minConnections").asNumber())
                                                            : autorouter.zonedMinConnections.value_or(16);
  };
  if (name == "release_nets") {
    std::string bytes;
    std::string designName;
    std::vector<std::string> unusedSettings;
    readDesign(bytes, designName, unusedSettings);
    const std::string outputPath = argString(args, "outputPath");
    if (outputPath.empty()) throw std::runtime_error("outputPath is required");
    ReleaseNetsOptions options = releaseNetsOptions(args);
    std::optional<std::string> reference;
    if (std::string path = argString(args, "protectedFilePath"); !path.empty()) {
      reference = readFile(path);
    } else if (arg(args, "protectedFileContent").isString()) {
      reference = arg(args, "protectedFileContent").asString();
    }
    ReleaseNetsResult released = releaseNets(bytes, reference, options);
    writeFile(outputPath, released.dsn);
    if (std::string listPath = argString(args, "releasedItemsPath"); !listPath.empty()) {
      writeFile(listPath, released.releasedItems.dump());
    }
    Json result = released.report;
    result.set("design", designName);
    result.set("input_revision", boardRevision(bytes));
    result.set("board_revision", boardRevision(released.dsn));
    result.set("outputPath", outputPath);
    result.set("outputBytes", released.dsn.size());
    return result;
  }
  if (name == "pair_route_ratio") {
    std::vector<PairSpec> pairs = pairSpecs(args);
    PairRatioOptions options = pairRatioOptions(args);
    core::RoutingJob routingJob;
    std::string designName;
    std::string revision;
    if (std::optional<Json> stale = loadDesign(routingJob, designName, revision)) return *stale;
    Json result = pairRouteRatio(*routingJob.board, pairs, options);
    result.set("design", designName);
    Json warnings = Json::array();
    if (!result["missingPads"].items().empty()) {
      warnings.push(std::to_string(result["missingPads"].items().size()) + " pad(s) are not in the design: see missingPads.");
    }
    return envelope(warnings.items().empty() ? "OK" : "NEEDS_ATTENTION", revision, warnings, Json::array(), Json::array(), result);
  }
  if (name == "repair_ses") {
    const std::string outputPath = argString(args, "outputPath");
    if (outputPath.empty()) throw std::runtime_error("outputPath is required");
    std::string ses;
    if (std::string path = argString(args, "sesPath"); !path.empty()) {
      ses = readFile(path);
    } else if (std::shared_ptr<McpJob> job = findJob(argString(args, "jobId")); job != nullptr) {
      std::lock_guard<std::mutex> lock(job->mutex);
      ses = job->outputSes;
      if (ses.empty()) throw std::runtime_error("job " + job->id + " has no output yet (state " + job->state + ")");
    } else {
      throw std::runtime_error("sesPath, or jobId of a job with a routed output, is required");
    }
    Json drc;
    if (std::string path = argString(args, "drcPath"); !path.empty()) {
      drc = Json::parse(readFile(path));
    } else if (arg(args, "drcContent").isString()) {
      drc = Json::parse(arg(args, "drcContent").asString());
    } else {
      throw std::runtime_error("drcPath (KiCad DRC JSON) or drcContent is required");
    }
    RepairSesResult repaired = repairSes(ses, drc, repairSesOptions(args));
    writeFile(outputPath, repaired.ses);
    Json result = repaired.report;
    result.set("outputPath", outputPath);
    result.set("outputBytes", repaired.ses.size());
    return result;
  }
  if (name == "list_router_settings") {
    settings::RouterSettings defaults = settings::sources::DefaultSettings::getSettings();
    std::vector<settings::SettingEntry> base = settings::listSettings(defaults);
    std::optional<std::vector<settings::SettingEntry>> applied;
    bool withDesign = !argString(args, "jobId").empty() || arg(args, "fileContent").isString() ||
                      !argString(args, "filePath").empty();
    if (withDesign) {
      std::string bytes;
      std::string designName;
      std::vector<std::string> settingsArgs;
      readDesign(bytes, designName, settingsArgs);
      settings::SettingsMerger merger;
      merger.addOrReplaceSource(std::make_shared<settings::sources::DefaultSettingsSource>());
      std::istringstream dsnStream(bytes);
      merger.addOrReplaceSource(std::make_shared<settings::sources::DsnFileSettings>(dsnStream, designName));
      merger.addOrReplaceSource(std::make_shared<settings::sources::CliSettings>(settingsArgs));
      applied = settings::listSettings(merger.merge());
    }
    auto lower = [](std::string text) {
      for (char& c : text) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      return text;
    };
    std::string filter = lower(argString(args, "filter"));
    std::string group = argString(args, "group");
    Json list = Json::array();
    for (size_t k = 0; k < base.size(); k++) {
      const settings::SettingEntry& entry = base[k];
      std::string description = settings::settingDescription(entry.path);
      std::string entryGroup = settings::settingGroup(entry.path);
      if (!group.empty() && group != entryGroup) continue;
      if (!filter.empty() && lower(entry.path).find(filter) == std::string::npos &&
          lower(description).find(filter) == std::string::npos) {
        continue;
      }
      Json item = Json::object({{"path", entry.path},
                                {"cli", "--router." + entry.path + "=<value>"},
                                {"group", entryGroup},
                                {"type", entry.type},
                                {"default", entry.value ? Json(*entry.value) : Json()},
                                {"description", description}});
      if (applied && k < applied->size()) {
        const auto& value = (*applied)[k].value;
        item.set("value", value ? Json(*value) : Json());
      }
      list.push(item);
    }
    return Json::object({{"count", static_cast<int>(list.items().size())},
                         {"usage", "Pass them as settings: {\"<path>\": value} on the routing and zone tools "
                                   "(routerSettings on autoroute_board), or with update_job_settings before "
                                   "start_job. default null = unset (the router's own fallback applies)."},
                         {"settings", list}});
  }
  if (name == "extract_zone_model") {
    core::RoutingJob routingJob;
    std::string designName;
    std::string revision;
    if (std::optional<Json> stale = loadDesign(routingJob, designName, revision)) return *stale;
    double persistence = 0;
    int minConnections = 0;
    zoneParameters(routingJob, persistence, minConnections);
    if (!arg(args, "zoneId").isNumber()) throw std::runtime_error("zoneId is required");
    int zoneId = static_cast<int>(arg(args, "zoneId").asNumber());
    double fill = arg(args, "fill").isNumber() ? arg(args, "fill").asNumber() : 0.5;
    autoroute::zoned::ZoneDetail zone =
        autoroute::zoned::findZoneDetail(*routingJob.board, persistence, minConnections, zoneId);
    if (!zone.found) {
      throw std::runtime_error("no zone " + std::to_string(zoneId) + " (the design has " +
                               std::to_string(zone.zoneCount) + " zones with these parameters)");
    }
    Json summary;
    double routingHalo = arg(args, "routingHalo").isNumber() ? arg(args, "routingHalo").asNumber() : 0.0;
    Json model = buildZoneModel(*routingJob.board, zone, zoneId, fill, routingHalo, summary);
    // Allowed orientations (CadMust-Neo C++ key allowed_angles_deg): allowedAngles for every
    // moveable footprint, allowedAnglesByReference per reference (wins over allowedAngles).
    Json warnings = Json::array();
    const Json& allAngles = arg(args, "allowedAngles");
    const Json& byReference = arg(args, "allowedAnglesByReference");
    if (allAngles.isArray() || byReference.isObject()) {
      auto normalized = [](const Json& list) {
        Json out = Json::array();
        for (const Json& a : list.items()) {
          if (!a.isNumber()) throw std::runtime_error("allowed angles must be numbers (degrees)");
          double v = std::fmod(a.asNumber(), 360.0);
          out.push(v < 0 ? v + 360.0 : v);
        }
        return out;
      };
      Json footprints = Json::array();
      int restricted = 0;
      for (const Json& fp : model["footprints"].items()) {
        const std::string& reference = fp["reference"].asString();
        const Json* list = byReference.isObject() ? byReference.find(reference) : nullptr;
        if (list == nullptr && allAngles.isArray()) list = &allAngles;
        if (list == nullptr || !list->isArray() || fp["locked"].asBool() ||
            reference.rfind(kZoneEdgePrefix, 0) == 0) {
          footprints.push(fp);
          continue;
        }
        Json angles = normalized(*list);
        bool current = false;
        for (const Json& a : angles.items()) {
          double d = std::fabs(a.asNumber() - fp["angle_deg"].asNumber());
          if (d < 0.5 || d > 359.5) current = true;
        }
        if (!current) {
          warnings.push(reference + " is at " + std::to_string(static_cast<int>(fp["angle_deg"].asNumber())) +
                        " degrees, outside its allowed angles: it stays there until a rotation move takes it into the "
                        "set, and no move takes it out again.");
        }
        Json copy = fp;
        copy.set("allowed_angles_deg", angles);
        footprints.push(copy);
        restricted++;
      }
      model.set("footprints", footprints);
      summary.set("restrictedOrientations", restricted);
    }
    summary.set("design", designName);
    summary.set("persistence", persistence);
    summary.set("minConnections", minConnections);
    std::string out = argString(args, "outputPath");
    if (!out.empty()) {
      writeFile(out, model.dump());
      summary.set("outputPath", out);
    } else {
      summary.set("model", model);
    }
    if (summary["locked"].asNumber() > 0) {
      warnings.push(std::to_string(static_cast<int>(summary["locked"].asNumber())) +
                    " component(s) are position fixed and stay where they are.");
    }
    if (summary["moveable"].asNumber() == 0) warnings.push("No component of the zone can move.");
    if (summary["edgePads"].asNumber() == 0) warnings.push("No connection leaves the zone: no edge pad.");
    Json next = Json::array();
    next.push(action("optimize_placement",
                     "CadMust-Neo: optimize_placement(model_path=" + (out.empty() ? std::string("<model>") : out) +
                         ", output_path=<placed model>, seed=<n>, crossing_weight_mm=3) - crossing_weight_mm "
                         "makes the nets' connection trees cross less (C++ CadMust-Neo)."));
    next.push(action("check_zone_placement", "check_zone_placement(modelPath=<placed model>, expectedRevision=" +
                                                 revision + ") on the same design."));
    return envelope("OK", revision, warnings, Json::array(), next, summary);
  }
  if (name == "check_zone_placement") {
    core::RoutingJob routingJob;
    std::string designName;
    std::string revision;
    if (std::optional<Json> stale = loadDesign(routingJob, designName, revision)) return *stale;
    Json model;
    if (std::string path = argString(args, "modelPath"); !path.empty()) {
      model = Json::parse(readFile(path));
    } else if (arg(args, "model").isObject()) {
      model = arg(args, "model");
    } else {
      throw std::runtime_error("modelPath or model is required");
    }
    Json result = checkZonePlacement(*routingJob.board, model);
    result.set("design", designName);
    Json warnings = Json::array();
    Json violations = Json::array();
    Json next = Json::array();
    for (const Json& c : result["collisions"].items()) {
      violations.push(Json::object({{"type", "collision"},
                                    {"reference", c["reference"]},
                                    {"collidesWith", c["collidesWith"]},
                                    {"side", c["side"]}}));
    }
    if (!result["fitsBoard"].asBool()) {
      violations.push(Json::object({{"type", "outside_board"}, {"growth", result["boardGrowth"]}}));
      next.push(action("enlarge_board", "The placed zone leaves the board outline: enlarge the board by boardGrowth "
                                        "or optimize again with a smaller outline (fill closer to 1)."));
    }
    if (!result["fitsOriginalArea"].asBool()) {
      warnings.push("The placed zone takes more room than the same footprints did before (areaGrowth).");
      next.push(action("make_room", "Move the neighbouring components by areaGrowth, or optimize again with "
                                    "a smaller outline."));
    }
    if (!result["collisions"].items().empty()) {
      next.push(action("move_neighbours", "Move the components in collisions out of the cropped area, or keep "
                                          "them in the model as locked footprints and optimize again."));
    }
    if (!result["unknownReferences"].items().empty()) {
      warnings.push("Some references of the model are not in the design (unknownReferences).");
    }
    if (violations.items().empty() && result["fitsOriginalArea"].asBool()) {
      next.push(action("apply_placements", "Apply placements in KiCad (x, y, angle, side), then route."));
    }
    std::string status = !violations.items().empty()             ? "NEEDS_ATTENTION"
                         : !result["fitsOriginalArea"].asBool() ? "NEEDS_SPACE"
                                                                : "OK";
    return envelope(status, revision, warnings, violations, next, result);
  }
  if (name == "place_route_zone") {
    core::RoutingJob routingJob;
    std::string designName;
    std::string revision;
    if (std::optional<Json> stale = loadDesign(routingJob, designName, revision)) return *stale;
    double persistence = 0;
    int minConnections = 0;
    zoneParameters(routingJob, persistence, minConnections);
    if (!arg(args, "zoneId").isNumber()) throw std::runtime_error("zoneId is required");
    int zoneId = static_cast<int>(arg(args, "zoneId").asNumber());
    double fill = arg(args, "fill").isNumber() ? arg(args, "fill").asNumber() : 0.5;
    autoroute::zoned::ZoneDetail zone =
        autoroute::zoned::findZoneDetail(*routingJob.board, persistence, minConnections, zoneId);
    if (!zone.found) {
      throw std::runtime_error("no zone " + std::to_string(zoneId) + " (the design has " +
                               std::to_string(zone.zoneCount) + " zones with these parameters)");
    }
    Json summary;
    Json model = buildZoneModel(*routingJob.board, zone, zoneId, fill, 0.0, summary);
    ZoneRect rect = zoneModelRect(*routingJob.board, model);
    const double upmRect = routingJob.board->communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
    if (arg(args, "rectMm").isArray()) {
      const auto& r = arg(args, "rectMm").items();
      if (r.size() != 4) throw std::runtime_error("rectMm takes [x0, y0, x1, y1]");
      double ax = r[0].asNumber() * upmRect, bx = r[2].asNumber() * upmRect;
      double ay = -r[1].asNumber() * upmRect, by = -r[3].asNumber() * upmRect;
      rect.x0 = std::min(ax, bx), rect.x1 = std::max(ax, bx);
      rect.y0 = std::min(ay, by), rect.y1 = std::max(ay, by);
    }
    if (arg(args, "growMm").isNumber()) {
      double grow = arg(args, "growMm").asNumber() * upmRect;
      rect.x0 -= grow, rect.y0 -= grow, rect.x1 += grow, rect.y1 += grow;
    }
    autoroute::zoned::ZonePlaceOptions options;
    auto number = [&](const char* key, double& field) {
      if (arg(args, key).isNumber()) field = arg(args, key).asNumber();
    };
    auto integer = [&](const char* key, int& field) {
      if (arg(args, key).isNumber()) field = static_cast<int>(arg(args, key).asNumber());
    };
    number("spacingMm", options.spacingMm);
    number("stepMm", options.stepMm);
    number("searchRadiusMm", options.searchRadiusMm);
    integer("candidates", options.candidates);
    integer("passesPerPart", options.passesPerPart);
    integer("finalPasses", options.finalPasses);
    number("finalShare", options.finalShare);
    if (arg(args, "keepConnectors").isBool()) options.keepConnectors = arg(args, "keepConnectors").asBool();
    if (arg(args, "focused").isBool()) options.focused = arg(args, "focused").asBool();
    number("secondsPerPart", options.secondsPerPart);
    number("timeoutFactor", options.timeoutFactor);
    number("reserveMm", options.reserveMm);
    if (arg(args, "stopOnTimeout").isBool()) options.stopOnTimeout = arg(args, "stopOnTimeout").asBool();
    if (arg(args, "priorityNets").isArray()) {
      for (const Json& net : arg(args, "priorityNets").items()) {
        if (net.isString()) options.priorityNets.push_back(net.asString());
      }
    }
    // Memory of the zone: priority nets closed in earlier runs go after the given ones, so a net that
    // arrived once keeps its place in the queue.
    const bool remember = !arg(args, "rememberClosedNets").isBool() || arg(args, "rememberClosedNets").asBool();
    const bool forget = arg(args, "forgetClosedNets").isBool() && arg(args, "forgetClosedNets").asBool();
    std::string memoryPath = argString(args, "filePath");
    if (!memoryPath.empty()) memoryPath += ".zone-memory.json";
    const std::string zoneKey = std::to_string(zoneId);
    const std::string memoryKey = (memoryPath.empty() ? "design:" + designName : memoryPath) + "#" + zoneKey;
    std::vector<std::string> remembered;
    std::vector<std::string> memoryWarnings;
    if (remember || forget) {
      std::lock_guard<std::mutex> lock(zoneMemoryMutex_);
      auto it = zoneMemory_.find(memoryKey);
      if (it != zoneMemory_.end()) {
        remembered = it->second;
      } else if (!memoryPath.empty() && std::filesystem::exists(memoryPath)) {
        try {
          Json file = Json::parse(readFile(memoryPath));
          if (const Json* zones = file.find("zones"); zones != nullptr && zones->isObject()) {
            if (const Json* nets = zones->find(zoneKey); nets != nullptr && nets->isArray()) {
              for (const Json& net : nets->items()) {
                if (net.isString()) remembered.push_back(net.asString());
              }
            }
          }
        } catch (const std::exception& e) {
          memoryWarnings.push_back(std::string("zone memory not read: ") + e.what());
        }
      }
      if (forget) remembered.clear();
    }
    const std::vector<std::string> givenNets = options.priorityNets;
    if (remember) {
      for (const std::string& net : remembered) {
        if (std::find(options.priorityNets.begin(), options.priorityNets.end(), net) == options.priorityNets.end()) {
          options.priorityNets.push_back(net);
        }
      }
    }
    if (arg(args, "timeoutSeconds").isNumber() || options.secondsPerPart <= 0) {
      double timeout = arg(args, "timeoutSeconds").isNumber() ? arg(args, "timeoutSeconds").asNumber() : 600.0;
      routingJob.timeoutAt =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<long long>(timeout * 1000));
    }
    const double upm = routingJob.board->communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
    autoroute::zoned::ZonePlaceResult placed =
        autoroute::zoned::placeAndRouteZone(routingJob, rect.x0, rect.y0, rect.x1, rect.y1, options);

    // The placed model: the extract with the new poses (KiCad nm, y down, back = rotation + 180).
    std::map<std::string, const autoroute::zoned::ZonePlacedPart*> byName;
    for (const auto& part : placed.parts) byName[part.name] = &part;
    Json footprints = Json::array();
    Json parts = Json::array();
    for (const Json& fp : model["footprints"].items()) {
      auto it = byName.find(fp["reference"].asString());
      if (it == byName.end()) {
        footprints.push(fp);
        continue;
      }
      const auto& part = *it->second;
      double angle = std::fmod(part.front ? part.rotation : part.rotation + 180.0, 360.0);
      if (angle < 0) angle += 360.0;
      Json copy = fp;
      copy.set("x", static_cast<long long>(std::llround(part.x / upm * 1e6)));
      copy.set("y", static_cast<long long>(std::llround(-part.y / upm * 1e6)));
      copy.set("angle_deg", angle);
      footprints.push(copy);
    }
    for (const auto& part : placed.parts) {
      double angle = std::fmod(part.front ? part.rotation : part.rotation + 180.0, 360.0);
      if (angle < 0) angle += 360.0;
      parts.push(Json::object({{"order", part.order},
                               {"reference", part.name},
                               {"xMm", part.x / upm},
                               {"yMm", -part.y / upm},
                               {"angleDeg", angle},
                               {"turnedByDeg", part.turnedBy},
                               {"tries", part.tries},
                               {"openAfter", part.openAfter},
                               {"targetDistanceMm", part.targetDistanceMm},
                               {"routed", part.routed}}));
    }
    model.set("footprints", footprints);
    std::string out = argString(args, "outputPath");
    Json result = Json::object({{"design", designName},
                                {"zone", zoneId},
                                {"outline", summary["outline"]},
                                {"anchor", placed.anchor},
                                {"localConnections", placed.localConnections},
                                {"backbones", placed.backbones},
                                {"unroutedAfter", placed.unroutedAfter},
                                {"traces", placed.traces},
                                {"vias", placed.vias},
                                {"traceLengthMm", placed.traceLengthMm},
                                {"routerRuns", placed.routerRuns},
                                {"seconds", placed.seconds},
                                {"poseMismatches", placed.poseMismatches},
                                {"parts", parts}});
    result.set("rectMm", Json::array({Json(rect.x0 / upm), Json(-rect.y1 / upm), Json(rect.x1 / upm),
                                      Json(-rect.y0 / upm)}));
    result.set("budgetSeconds", placed.budgetSeconds);
    result.set("timedOut", placed.timedOut);
    {
      Json unplaced = Json::array();
      for (const auto& name : placed.unplaced) unplaced.push(Json(name));
      result.set("unplaced", unplaced);
    }
    result.set("priorityOpen", placed.priorityOpen);
    {
      // Priority nets in the order used, and the memory after this run: every priority net left with
      // no open connection is remembered for the next run of the zone (not after a timeout).
      std::set<std::string> openNets;
      for (const auto& o : placed.open) openNets.insert(o.net);
      Json used = Json::array();
      for (const auto& net : options.priorityNets) used.push(Json(net));
      result.set("priorityNetsUsed", used);
      Json added = Json::array();
      if (remember && !placed.timedOut) {
        for (const auto& net : options.priorityNets) {
          if (openNets.count(net) == 0 && std::find(remembered.begin(), remembered.end(), net) == remembered.end()) {
            remembered.push_back(net);
            added.push(Json(net));
          }
        }
      }
      if (remember || forget) {
        std::lock_guard<std::mutex> lock(zoneMemoryMutex_);
        zoneMemory_[memoryKey] = remembered;
        if (!memoryPath.empty()) {
          try {
            Json file = Json::object({{"format", "freerouting-zone-memory/1"}, {"zones", Json::object()}});
            if (std::filesystem::exists(memoryPath)) {
              Json old = Json::parse(readFile(memoryPath));
              if (const Json* zones = old.find("zones"); zones != nullptr && zones->isObject()) {
                file.set("zones", *zones);
              }
            }
            Json nets = Json::array();
            for (const auto& net : remembered) nets.push(Json(net));
            Json zones = file["zones"];
            zones.set(zoneKey, nets);
            file.set("zones", zones);
            writeFile(memoryPath, file.dump());
            result.set("zoneMemoryPath", memoryPath);
          } catch (const std::exception& e) {
            memoryWarnings.push_back(std::string("zone memory not written: ") + e.what());
          }
        }
      }
      Json rememberedJson = Json::array();
      for (const auto& net : remembered) rememberedJson.push(Json(net));
      result.set("rememberedNets", rememberedJson);
      result.set("newlyRemembered", added);
      Json reopened = Json::array();
      for (const auto& net : remembered) {
        if (openNets.count(net) > 0) reopened.push(Json(net));
      }
      result.set("rememberedButOpen", reopened);
    }
    // ---- for the controller: where it went wrong, and what to change in the next run ----
    {
      std::map<std::string, int> byNet;
      for (const auto& o : placed.open) byNet[o.net]++;
      Json openByNet = Json::object();
      std::vector<std::string> suggested;
      for (const auto& [net, count] : byNet) {
        openByNet.set(net, count);
        suggested.push_back(net);
      }
      std::sort(suggested.begin(), suggested.end(),
                [&](const std::string& a, const std::string& b) { return byNet[a] > byNet[b]; });
      Json hotspots = Json::array();
      int before = placed.parts.empty() ? 0 : placed.parts.front().openAfter;
      for (size_t k = 0; k < placed.parts.size(); k++) {
        const auto& part = placed.parts[k];
        int jump = k == 0 ? 0 : part.openAfter - before;
        before = part.openAfter;
        if (jump > 0 || part.targetDistanceMm > 5.0) {
          hotspots.push(Json::object({{"reference", part.name},
                                      {"order", part.order},
                                      {"openAdded", jump},
                                      {"targetDistanceMm", part.targetDistanceMm}}));
        }
      }
      Json nets = Json::array();
      for (const auto& net : suggested) nets.push(Json(net));
      Json advice = Json::array();
      if (placed.timedOut) {
        advice.push(Json("Out of time with " + std::to_string(placed.unplaced.size()) +
                         " part(s) unplaced: split the zone (rectMm), or give the open nets as priorityNets."));
      }
      if (!suggested.empty()) {
        advice.push(Json("Open nets: run again with priorityNets (most open first) so their parts go first and "
                         "room is kept for their vias."));
      }
      int farParts = 0;
      for (const auto& part : placed.parts) farParts += part.targetDistanceMm > 5.0 ? 1 : 0;
      if (farParts > 0) {
        advice.push(Json(std::to_string(farParts) + " part(s) went more than 5 mm from their target: the zone is "
                         "crowded; growMm or a larger rectMm gives them room."));
      }
      result.set("controller", Json::object({{"openByNet", openByNet},
                                              {"suggestedPriorityNets", nets},
                                              {"hotspots", hotspots},
                                              {"advice", advice}}));
    }
    result.set("finalOpenBefore", placed.finalOpenBefore);
    result.set("finalKept", placed.finalKept);
    {
      Json openList = Json::array();
      for (const auto& o : placed.open) {
        openList.push(Json::object({{"net", o.net},
                                    {"from", o.from},
                                    {"to", o.to},
                                    {"fromMm", Json::array({Json(o.x0 / upm), Json(-o.y0 / upm)})},
                                    {"toMm", Json::array({Json(o.x1 / upm), Json(-o.y1 / upm)})},
                                    {"lengthMm", std::hypot(o.x1 - o.x0, o.y1 - o.y0) / upm}}));
      }
      result.set("open", openList);
    }
    result.set("mergedTraces", placed.mergedTraces);
    result.set("mergedVias", placed.mergedVias);
    if (std::string ses = argString(args, "outputSesPath"); !ses.empty() && !placed.timedOut) {
      std::ostringstream text;
      io::specctra::SesWriter::write(*routingJob.board, text, routingJob.name.empty() ? designName : routingJob.name);
      writeFile(ses, text.str());
      result.set("outputSesPath", ses);
    }
    if (!out.empty()) {
      writeFile(out, model.dump());
      result.set("outputPath", out);
    } else {
      result.set("model", model);
    }
    Json warnings = Json::array();
    for (const auto& w : memoryWarnings) warnings.push(Json(w));
    Json violations = Json::array();
    Json next = Json::array();
    int unroutedParts = 0;
    for (const auto& part : placed.parts) unroutedParts += part.routed ? 0 : 1;
    if (unroutedParts > 0) {
      warnings.push(std::to_string(unroutedParts) + " part(s) placed without routing: the time ran out.");
    }
    if (placed.poseMismatches > 0) {
      warnings.push(std::to_string(placed.poseMismatches) + " pin(s) not where the placement predicted them.");
    }
    if (!placed.ok) violations.push(Json::object({{"type", "placement_failed"}, {"error", placed.error}}));
    if (placed.timedOut) {
      violations.push(Json::object({{"type", "zone_timeout"},
                                    {"budgetSeconds", placed.budgetSeconds},
                                    {"unplaced", static_cast<int>(placed.unplaced.size())}}));
      next.push(action("place_route_zone", "place_route_zone again with the zone changed (rectMm, growMm) and "
                                           "priorityNets from controller.suggestedPriorityNets."));
    }
    if (placed.unroutedAfter > 0) {
      violations.push(Json::object({{"type", "unrouted"}, {"count", placed.unroutedAfter}}));
    }
    next.push(action("route_zone_placement",
                     "route_zone_placement(modelPath=" + (out.empty() ? std::string("<model>") : out) +
                         ") routes the placement from scratch and compares it with the original."));
    return envelope(violations.items().empty() ? "OK" : "NEEDS_ATTENTION", revision, warnings, violations, next,
                    result);
  }
  if (name == "route_zone_placement") {
    std::string bytes;
    std::string designName;
    std::vector<std::string> settingsArgs;
    readDesign(bytes, designName, settingsArgs);
    std::string revision = boardRevision(bytes);
    if (std::optional<Json> stale = staleAnswer(revision, designName)) return *stale;
    Json model;
    if (std::string path = argString(args, "modelPath"); !path.empty()) {
      model = Json::parse(readFile(path));
    } else if (arg(args, "model").isObject()) {
      model = arg(args, "model");
    } else {
      throw std::runtime_error("modelPath or model is required");
    }
    bool ripUp = !arg(args, "ripUp").isBool() || arg(args, "ripUp").asBool();
    bool compare = !arg(args, "compareOriginal").isBool() || arg(args, "compareOriginal").asBool();
    double timeout = arg(args, "timeoutSeconds").isNumber() ? arg(args, "timeoutSeconds").asNumber() : 300.0;
    Json applied;
    std::string placedBytes = applyZonePlacement(bytes, model, applied);
    if (std::string out = argString(args, "outputDsnPath"); !out.empty()) writeFile(out, placedBytes);

    auto route = [&](const std::string& design) {
      core::RoutingJob routingJob;
      prepareBoard(routingJob, design, designName, settingsArgs);
      ZoneRect rect = zoneModelRect(*routingJob.board, model);
      routingJob.timeoutAt = std::chrono::steady_clock::now() +
                             std::chrono::milliseconds(static_cast<long long>(timeout * 1000));
      autoroute::zoned::ZoneRouteResult r =
          autoroute::zoned::routeZoneRect(routingJob, rect.x0, rect.y0, rect.x1, rect.y1, ripUp);
      Json out = Json::object({{"ok", r.ok},
                               {"localConnections", r.localConnections},
                               {"backbones", r.backbones},
                               {"stubsPlaced", r.stubsPlaced},
                               {"stubsMissing", r.stubsMissing},
                               {"rippedUp", r.rippedUp},
                               {"unroutedBefore", r.unroutedBefore},
                               {"unroutedAfter", r.unroutedAfter},
                               {"completion", r.unroutedBefore > 0 ? 1.0 - static_cast<double>(r.unroutedAfter) /
                                                                              r.unroutedBefore
                                                                   : 1.0},
                               {"traces", r.traces},
                               {"vias", r.vias},
                               {"traceLengthMm", r.traceLengthMm},
                               {"setupSeconds", r.setupSeconds},
                               {"routeSeconds", r.routeSeconds},
                               {"violationsBefore", r.violationsBefore}});
      if (!r.error.empty()) out.set("error", r.error);
      const double upm = routingJob.board->communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
      Json openList = Json::array();
      for (const auto& o : r.open) {
        openList.push(Json::object({{"net", o.net},
                                    {"from", o.from},
                                    {"to", o.to},
                                    {"fromMm", Json::array({Json(o.x0 / upm), Json(-o.y0 / upm)})},
                                    {"toMm", Json::array({Json(o.x1 / upm), Json(-o.y1 / upm)})},
                                    {"lengthMm", std::hypot(o.x1 - o.x0, o.y1 - o.y0) / upm}}));
      }
      out.set("open", openList);
      return std::make_pair(out, r);
    };
    auto [placedJson, placedResult] = route(placedBytes);
    Json result = Json::object({{"design", designName}, {"placementsApplied", applied}, {"placed", placedJson}});
    Json warnings = Json::array();
    Json violations = Json::array();
    Json next = Json::array();
    if (!applied["unknownReferences"].items().empty()) {
      warnings.push("Some references of the model are not in the placement of the design (placementsApplied).");
    }
    if (placedResult.stubsMissing > 0) {
      warnings.push(std::to_string(placedResult.stubsMissing) +
                    " backbone stub via(s) found no free spot on the border of the placed zone.");
    }
    std::string status = "OK";
    if (!placedResult.ok) {
      status = "NEEDS_ATTENTION";
      violations.push(Json::object({{"type", "routing_failed"}, {"error", placedResult.error}}));
    } else if (placedResult.unroutedAfter > 0) {
      status = "NEEDS_ATTENTION";
      violations.push(Json::object({{"type", "unrouted"}, {"count", placedResult.unroutedAfter}}));
    }
    if (compare) {
      auto [originalJson, originalResult] = route(bytes);
      result.set("original", originalJson);
      int delta = placedResult.unroutedAfter - originalResult.unroutedAfter;
      result.set("comparison",
                 Json::object({{"unroutedDelta", delta},
                               {"viasDelta", placedResult.vias - originalResult.vias},
                               {"traceLengthDeltaMm", placedResult.traceLengthMm - originalResult.traceLengthMm},
                               {"better", delta < 0 || (delta == 0 && placedResult.traceLengthMm +
                                                                          placedResult.vias <
                                                                      originalResult.traceLengthMm +
                                                                          originalResult.vias)}}));
      if (delta > 0) {
        next.push(action("give_room", "The placement routes worse than the original: optimize again with more "
                                      "room (a smaller fill) or the routability terms of the placer."));
      }
    }
    if (status == "OK") {
      next.push(action("apply_placements", "Apply the placements in KiCad (check_zone_placement gives x, y, angle, "
                                           "side), then route the board."));
    } else if (next.items().empty()) {
      next.push(action("give_room", "Optimize again with more room (a smaller fill) or the routability terms of "
                                    "the placer, then route the zone again."));
    }
    return envelope(status, revision, warnings, violations, next, result);
  }
  if (name == "get_board_zones") {
    core::RoutingJob routingJob;
    std::string designName;
    std::string revision;
    if (std::optional<Json> stale = loadDesign(routingJob, designName, revision)) return *stale;
    double persistence = 0;
    int minConnections = 0;
    zoneParameters(routingJob, persistence, minConnections);
    bool includeNets = arg(args, "includeNets").isBool() && arg(args, "includeNets").asBool();
    autoroute::zoned::ZoneSearchSummary summary =
        autoroute::zoned::findZones(*routingJob.board, persistence, minConnections, includeNets);
    Json zones = Json::array();
    for (const autoroute::zoned::ZoneSummary& z : summary.zones) {
      Json zone = Json::object({{"id", z.id},
                                {"rectMm", Json::object({{"xMinMm", z.x0Mm},
                                                         {"yMinMm", -z.y1Mm},
                                                         {"xMaxMm", z.x1Mm},
                                                         {"yMaxMm", -z.y0Mm}})},
                                {"centreMm", Json::object({{"xMm", z.centreXMm}, {"yMm", -z.centreYMm}})},
                                {"x0Mm", z.x0Mm},
                                {"y0Mm", z.y0Mm},
                                {"x1Mm", z.x1Mm},
                                {"y1Mm", z.y1Mm},
                                {"widthMm", z.x1Mm - z.x0Mm},
                                {"heightMm", z.y1Mm - z.y0Mm},
                                {"centreXMm", z.centreXMm},
                                {"centreYMm", z.centreYMm},
                                {"localConnections", z.localConnections},
                                {"backbones", z.backbones},
                                {"airlineLengthMm", z.airlineLengthMm},
                                {"netCount", z.netCount}});
      if (includeNets) {
        Json nets = Json::array();
        for (const std::string& n : z.nets) nets.push(n);
        zone.set("nets", nets);
      }
      zones.push(zone);
    }
    Json result = Json::object({{"design", designName},
                                {"unit", "mm"},
                                {"coordinates", "rectMm and centreMm: KiCad (y down). x0Mm..y1Mm, centreXMm, "
                                                "centreYMm: DSN (y up), kept for compatibility."},
                                {"persistence", persistence},
                                {"minConnections", minConnections},
                                {"openConnections", summary.openConnections},
                                {"localConnections", summary.localConnections},
                                {"backboneConnections", summary.backboneConnections},
                                {"unzonedConnections", summary.unzonedConnections},
                                {"zones", zones}});
    Json warnings = Json::array();
    if (summary.zones.size() < 2) {
      warnings.push("Fewer than two zones: the zoned router would route the board as a whole.");
    }
    if (summary.unzonedConnections > 0) {
      warnings.push(std::to_string(summary.unzonedConnections) + " open connection(s) lie in no zone.");
    }
    Json next = Json::array();
    if (!summary.zones.empty()) {
      next.push(action("extract_zone_model", "extract_zone_model(zoneId=<id>, expectedRevision=" + revision +
                                                 ", the same persistence and minConnections) to place a zone."));
    }
    return envelope("OK", revision, warnings, Json::array(), next, result);
  }

  // ---- REST style tools ----
  if (name == "get_system_environment") {
    std::lock_guard<std::mutex> lock(mutex_);
    const char* lang = std::getenv("LANG");
    return restResult(200, Json::object({{"freerouting_version", std::string("freerouting-cpp ") + FREEROUTING_CPP_VERSION},
                                         {"app_started_at", isoTime(startedAt_)},
                                         {"command_line_arguments", commandLine_},
                                         {"operating_system", operatingSystem()},
                                         {"architecture", architecture()},
                                         {"compiler", compilerName()},
                                         {"memory_allocator", allocator_.empty() ? "system" : allocator_},
                                         {"system_language", lang != nullptr ? lang : ""},
                                         {"cpu_cores", static_cast<int>(std::thread::hardware_concurrency())},
                                         {"ram", static_cast<double>(totalRamMb())},
                                         {"host", clientInfo_.empty() ? "MCP-Client/1.0" : clientInfo_},
                                         {"pipeline_type", "headless"},
                                         {"actor_type", "mcp"}}));
  }
  auto logsJson = [&](const std::vector<std::string>& jobIds) {
    int minLevel = levelFromName(argString(args, "level"), 2);
    size_t limit = arg(args, "limit").isNumber() ? static_cast<size_t>(std::max(0.0, arg(args, "limit").asNumber())) : 0;
    Json list = Json::array();
    for (const LogLine& line : logsOf(jobIds, minLevel, limit)) {
      list.push(Json::object({{"timestamp", line.timestamp},
                              {"type", Log::levelName(static_cast<logger::LogLevel>(line.level))},
                              {"message", line.message},
                              {"topic", line.jobId}}));
    }
    return list;
  };
  if (name == "get_session_logs") {
    std::string sessionId = argString(args, "sessionId");
    std::vector<std::string> jobIds;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = sessions_.find(sessionId);
      if (it == sessions_.end()) return restError(404, "Session not found: " + sessionId);
      jobIds = it->second->jobIds;
    }
    return restResult(200, logsJson(jobIds));
  }
  if (name == "get_system_status") {
    std::lock_guard<std::mutex> lock(mutex_);
    int running = 0;
    for (auto& [id, job] : jobs_) running += job->getState() == "RUNNING" ? 1 : 0;
    return restResult(200, Json::object({{"status", "OK"},
                                         {"engine", "freerouting-cpp"},
                                         {"version", FREEROUTING_CPP_VERSION},
                                         {"cpuCores", static_cast<int>(std::thread::hardware_concurrency())},
                                         {"sessionCount", static_cast<int>(sessions_.size())},
                                         {"jobCount", static_cast<int>(jobs_.size())},
                                         {"runningJobs", running},
                                         {"client", clientInfo_.empty() ? "MCP-Client/1.0" : clientInfo_}}));
  }
  if (name == "create_session") {
    auto session = std::make_shared<McpSession>();
    session->id = newUuid();
    session->createdAt = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    session->host = clientInfo_.empty() ? "MCP-Client/1.0" : clientInfo_;
    sessions_[session->id] = session;
    return restResult(200, Json::object({{"id", session->id}, {"sessionId", session->id}, {"host", session->host},
                                         {"createdAt", isoTime(session->createdAt)}}));
  }
  if (name == "list_sessions") {
    std::lock_guard<std::mutex> lock(mutex_);
    Json list = Json::array();
    for (auto& [id, s] : sessions_) {
      list.push(Json::object({{"id", id}, {"host", s->host}, {"createdAt", isoTime(s->createdAt)},
                              {"jobCount", static_cast<int>(s->jobIds.size())}}));
    }
    return restResult(200, list);
  }
  if (name == "get_session_details" || name == "list_jobs") {
    std::string sessionId = argString(args, "sessionId");
    std::shared_ptr<McpSession> session;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = sessions_.find(sessionId);
      if (it != sessions_.end()) session = it->second;
    }
    if (session == nullptr) return restError(404, "Session not found: " + sessionId);
    Json jobs = Json::array();
    for (const std::string& jobId : session->jobIds) {
      if (std::shared_ptr<McpJob> job = findJob(jobId)) jobs.push(jobJson(*job));
    }
    if (name == "list_jobs") return restResult(200, jobs);
    return restResult(200, Json::object({{"id", session->id}, {"host", session->host},
                                         {"createdAt", isoTime(session->createdAt)}, {"jobs", jobs}}));
  }
  // Router settings given with enqueue_job / start_job: added to the job's (as update_job_settings).
  auto addJobSettings = [&](McpJob& target) -> std::optional<std::string> {
    if (!arg(args, "settings").isObject()) return std::nullopt;
    std::vector<std::string> newArgs;
    std::optional<int> timeout;
    std::vector<std::string> ignored;
    translateSettings(arg(args, "settings"), newArgs, timeout, ignored);
    if (!ignored.empty()) return "Unknown setting: " + ignored.front() + " (see list_router_settings)";
    try {
      validateSettings(newArgs);
    } catch (const std::exception& e) {
      return std::string("Invalid setting: ") + e.what() + " (see list_router_settings)";
    }
    std::lock_guard<std::mutex> lock(target.mutex);
    target.settingsArgs.insert(target.settingsArgs.end(), newArgs.begin(), newArgs.end());
    if (timeout) target.timeoutSeconds = timeout;
    return std::nullopt;
  };
  if (name == "enqueue_job") {
    std::string sessionId = argString(args, "sessionId");
    if (sessionId.empty()) sessionId = argString(args, "session_id");
    std::shared_ptr<McpSession> session;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = sessions_.find(sessionId);
      if (it != sessions_.end()) session = it->second;
    }
    if (session == nullptr) return restError(404, "Session not found: " + sessionId);
    auto job = std::make_shared<McpJob>();
    job->id = newUuid();
    job->sessionId = sessionId;
    job->name = argString(args, "name");
    job->createdAt = Clock::now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job->settingsArgs = baseSettingsArgs_;
    }
    if (std::optional<std::string> bad = addJobSettings(*job)) return restError(400, *bad);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      jobs_[job->id] = job;
      session->jobIds.push_back(job->id);
    }
    return restResult(200, jobJson(*job));
  }

  std::shared_ptr<McpJob> job;
  bool needsJob = name == "get_job_logs" || name == "get_job_drc_report" || name == "upload_job_input_file" || name == "update_job_settings" || name == "get_effective_settings" ||
                  name == "start_job" || name == "cancel_job" || name == "get_job_details" ||
                  name == "download_job_output_file" || name == "get_job_drc_summary";
  if (needsJob && !jobOrNull(job)) return restError(404, "Job not found: " + argString(args, "jobId"));

  if (name == "upload_job_input_file") {
    const Json& data = arg(args, "data");
    if (!data.isString()) return restError(400, "body.data (Base64 design) is required");
    std::string bytes = base64Decode(data.asString());
    std::lock_guard<std::mutex> lock(job->mutex);
    if (job->state != "QUEUED" && job->state != "READY_TO_START") return restError(409, "The job has already started.");
    job->inputBytes = std::move(bytes);
    std::string filename = argString(args, "filename");
    job->inputName = filename.empty() ? (job->name.empty() ? "design" : job->name) + ".dsn" : filename;
    job->state = "READY_TO_START";
    return restResult(200, Json::object({{"id", job->id}, {"state", job->state},
                                         {"size", static_cast<double>(job->inputBytes.size())}}));
  }
  if (name == "update_job_settings") {
    const Json* settings = args.find("settings");
    if (settings == nullptr || !settings->isObject()) {
      if (const Json* body = args.find("body"); body != nullptr && body->isObject()) {
        settings = body->find("settings") != nullptr ? body->find("settings") : body;
      }
    }
    if (settings == nullptr || !settings->isObject()) return restError(400, "settings object is required");
    std::vector<std::string> newArgs;
    std::optional<int> timeout;
    std::vector<std::string> ignored;
    translateSettings(*settings, newArgs, timeout, ignored);
    try {
      validateSettings(newArgs);
    } catch (const std::exception& e) {
      return restError(400, std::string("Invalid setting: ") + e.what());
    }
    std::lock_guard<std::mutex> lock(job->mutex);
    if (job->state != "QUEUED" && job->state != "READY_TO_START") return restError(409, "The job has already started.");
    job->settingsArgs.insert(job->settingsArgs.end(), newArgs.begin(), newArgs.end());
    if (timeout) job->timeoutSeconds = timeout;
    Json applied = Json::array();
    for (const std::string& a : job->settingsArgs) applied.push(a.substr(2));
    Json skipped = Json::array();
    for (const std::string& k : ignored) skipped.push(k);
    Json body = Json::object({{"id", job->id}, {"overrides", applied}, {"ignored", skipped}});
    if (job->timeoutSeconds) body.set("timeoutSeconds", *job->timeoutSeconds);
    return restResult(200, body);
  }
  if (name == "get_effective_settings") {
    std::lock_guard<std::mutex> lock(job->mutex);
    Json overrides = Json::array();
    for (const std::string& a : job->settingsArgs) overrides.push(a.substr(2));
    Json body = Json::object({{"id", job->id}, {"overrides", overrides},
                              {"note", "Defaults < DSN file < overrides, as freerouting_cli."}});
    if (job->timeoutSeconds) body.set("timeoutSeconds", *job->timeoutSeconds);
    return restResult(200, body);
  }
  if (name == "start_job") {
    std::string state = job->getState();
    if (state == "QUEUED") return restError(400, "Upload the input of the job first.");
    if (state != "READY_TO_START") return restError(409, "The job is " + state + ".");
    if (std::optional<std::string> bad = addJobSettings(*job)) return restError(400, *bad);
    startJob(job);
    return restResult(202, jobJson(*job));
  }
  if (name == "cancel_job") {
    job->cancelRequested = true;
    std::lock_guard<std::mutex> lock(job->mutex);
    if (job->routingJob) job->routingJob->thread->requestStop();
    if (job->state == "QUEUED" || job->state == "READY_TO_START") job->state = "CANCELLED";
    return restResult(200, Json::object({{"id", job->id}, {"state", job->state}, {"cancelRequested", true}}));
  }
  if (name == "get_job_details") return restResult(200, jobJson(*job));
  if (name == "download_job_output_file") {
    std::lock_guard<std::mutex> lock(job->mutex);
    if (job->outputSes.empty()) {
      isError = true;
      return restResult(job->state == "RUNNING" ? 409 : 404,
                        errorBody("No output yet; the job is " + job->state + "."));
    }
    std::string base = std::filesystem::path(job->inputName.empty() ? "design" : job->inputName).stem().string();
    return restResult(200, Json::object({{"jobId", job->id},
                                         {"filename", base + ".ses"},
                                         {"format", "SES"},
                                         {"size", static_cast<double>(job->outputSes.size())},
                                         {"data", base64Encode(job->outputSes)}}));
  }
  if (name == "get_job_logs") return restResult(200, logsJson({job->id}));
  if (name == "get_job_drc_report") {
    bool compact = arg(args, "compact").isBool() && arg(args, "compact").asBool();
    std::shared_ptr<core::RoutingJob> routed;
    std::string state;
    std::string inputBytes;
    std::string inputName;
    std::vector<std::string> settingsArgs;
    {
      std::lock_guard<std::mutex> lock(job->mutex);
      state = job->state;
      routed = job->routingJob;
      inputBytes = job->inputBytes;
      inputName = job->inputName;
      settingsArgs = job->settingsArgs;
    }
    if (state == "RUNNING") return restError(409, "The job is running; ask for the DRC report when it has finished.");
    std::shared_ptr<core::RoutingJob> board = routed != nullptr && routed->board != nullptr ? routed : nullptr;
    if (board == nullptr) {
      if (inputBytes.empty()) return restError(400, "Failed to load board for DRC check: the job has no input.");
      board = std::make_shared<core::RoutingJob>();
      board->name = inputName;
      board->shortName = std::filesystem::path(inputName).stem().string();
      std::string error;
      if (!core::prepareDsnJob(*board, inputBytes, inputName, settingsArgs, error)) {
        return restError(500, "Failed to load board: " + error);
      }
    }
    drc::DrcReport report = drc::generateDrcReport(*board->board, inputName.empty() ? "unknown" : inputName, "mm",
                                                   std::string("freerouting-cpp ") + FREEROUTING_CPP_VERSION);
    // C++ only: KiCad coordinates (y down) instead of the Java report's DSN y.
    bool kicad = arg(args, "kicadCoordinates").isBool() && arg(args, "kicadCoordinates").asBool();
    if (kicad) {
      for (auto* list : {&report.violations, &report.unconnectedItems}) {
        for (drc::DrcReportViolation& v : *list) {
          for (drc::DrcReportItem& item : v.items) item.y = -item.y;
        }
      }
    }
    Json body = drcReportJson(report, compact);
    body.set("board_revision", boardRevision(inputBytes));
    body.set("coordinates", kicad ? "KiCad (y down)" : "DSN (y up)");
    return restResult(200, body);
  }
  if (name == "get_job_drc_summary") {
    std::lock_guard<std::mutex> lock(job->mutex);
    if (job->drcSummary.isNull()) {
      isError = true;
      return restResult(409, errorBody("No DRC summary yet; the job is " + job->state + "."));
    }
    return restResult(200, job->drcSummary);
  }
  if (name == "autoroute_board") {
    std::string bytes;
    std::string designName = "design.dsn";
    if (arg(args, "fileContent").isString() && !arg(args, "fileContent").asString().empty()) {
      bytes = arg(args, "fileContent").asString();
    } else if (std::string path = argString(args, "filePath"); !path.empty()) {
      try {
        bytes = readFile(path);
      } catch (const std::exception& e) {
        return restError(400, e.what());
      }
      designName = std::filesystem::path(path).filename().string();
    } else {
      return restError(400, "Neither fileContent nor filePath was provided for the design.");
    }
    if (std::string expected = argString(args, "expectedRevision");
        !expected.empty() && expected != boardRevision(bytes)) {
      return restError(409, "STALE_REVISION: the design is at revision " + boardRevision(bytes) + ", not " + expected + ".");
    }
    if (!argString(args, "rulesPath").empty() || arg(args, "rulesContent").isString() ||
        !argString(args, "sessionPath").empty() || arg(args, "sessionContent").isString()) {
      return restError(400, "rules and initial session inputs are not supported by freerouting-cpp yet.");
    }
    auto session = std::make_shared<McpSession>();
    session->id = newUuid();
    session->createdAt = Clock::now();
    job = std::make_shared<McpJob>();
    job->id = newUuid();
    job->sessionId = session->id;
    job->name = std::filesystem::path(designName).stem().string();
    job->createdAt = Clock::now();
    job->inputBytes = std::move(bytes);
    job->inputName = designName;
    job->state = "READY_TO_START";
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job->settingsArgs = baseSettingsArgs_;
    }
    std::vector<std::string> ignored;
    if (const Json& rs = arg(args, "routerSettings"); rs.isObject()) {
      translateSettings(rs, job->settingsArgs, job->timeoutSeconds, ignored);
      try {
        validateSettings(job->settingsArgs);
      } catch (const std::exception& e) {
        return restError(400, std::string("Invalid setting: ") + e.what());
      }
    }
    job->timeoutSeconds = arg(args, "timeoutSeconds").isNumber() ? static_cast<int>(arg(args, "timeoutSeconds").asNumber())
                                                                 : job->timeoutSeconds.value_or(300);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      session->host = clientInfo_.empty() ? "MCP-Client/1.0" : clientInfo_;
      sessions_[session->id] = session;
      jobs_[job->id] = job;
      session->jobIds.push_back(job->id);
    }
    auto waitStart = std::chrono::steady_clock::now();
    startJob(job);
    job->worker.join();
    double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - waitStart).count();

    bool wantSes = true;
    bool wantDrc = false;
    if (const Json& formats = arg(args, "outputFormats"); formats.isArray() && !formats.items().empty()) {
      wantSes = false;
      for (const Json& f : formats.items()) {
        if (!f.isString()) continue;
        std::string upper;
        for (char c : f.asString()) upper += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        if (upper == "SES") wantSes = true;
        else if (upper == "DRC_SUMMARY" || upper == "SUMMARY" || upper == "DRC" || upper == "DRC_JSON") wantDrc = true;
        else ignored.push_back("outputFormats." + f.asString());
      }
    }
    std::lock_guard<std::mutex> lock(job->mutex);
    Json body = Json::object({{"jobId", job->id}, {"sessionId", job->sessionId}, {"status", job->state},
                              {"board_revision", boardRevision(job->inputBytes)}, {"durationSeconds", seconds}});
    if (!job->statistics.isNull()) {
      for (const auto& [k, v] : job->statistics.members()) body.set(k, v);
    }
    if (!job->error.empty()) body.set("error", job->error);
    Json outputs = Json::object();
    if (wantSes && !job->outputSes.empty()) {
      std::string outputPath = argString(args, "outputPath");
      if (!outputPath.empty()) {
        writeFile(outputPath, job->outputSes);
        outputs.set("SES", Json::object({{"path", outputPath}, {"size", static_cast<double>(job->outputSes.size())}}));
      } else {
        outputs.set("SES", job->outputSes);
      }
    }
    body.set("outputs", outputs);
    if (wantDrc && !job->drcSummary.isNull()) body.set("drcSummary", job->drcSummary);
    if (!ignored.empty()) {
      Json skipped = Json::array();
      for (const std::string& k : ignored) skipped.push(k);
      body.set("ignored", skipped);
    }
    if (job->state == "FAILED") {
      isError = true;
      return restResult(500, body);
    }
    return restResult(job->state == "COMPLETED" ? 200 : 202, body);
  }
  isError = true;
  throw std::runtime_error("Unknown tool: " + name);
}

}  // namespace freerouting::mcp
