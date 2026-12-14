// Debug view publication (see the header).

#include "freerouting/debugview/DebugPublisher.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

namespace freerouting::debugview {

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

struct ChannelState {
  Clock::time_point next{};
  Clock::time_point first{};
  long long seq = 0;
  bool seen = false;
  bool busy = false;
};

struct State {
  std::mutex mutex;
  fs::path directory;
  PublishMode mode = PublishMode::OFF;
  double minIntervalSeconds = 3.0;
  std::map<std::string, ChannelState> channels;
  Clock::time_point viewerCheckedAt{};
  bool viewerAlive = false;

  State() {
    directory = DebugPublisher::defaultDirectory();
    if (const char* env = std::getenv("FREEROUTING_DEBUG_DIR"); env != nullptr && *env != '\0') {
      directory = env;
      mode = PublishMode::ALWAYS;
    }
  }
};

State& state() {
  static State s;
  return s;
}

std::string safeSegment(const std::string& text) {
  std::string out;
  for (char c : text) {
    bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_' ||
              c == '.';
    out += ok ? c : '_';
  }
  while (!out.empty() && out.front() == '.') out.erase(out.begin());
  if (out.empty()) out = "_";
  return out;
}

/// A viewer is alive when one of <dir>/viewers/*.alive changed in the last minute. Called with the lock held.
bool viewerAliveLocked(State& s) {
  Clock::time_point now = Clock::now();
  if (now - s.viewerCheckedAt < std::chrono::seconds(3)) return s.viewerAlive;
  s.viewerCheckedAt = now;
  s.viewerAlive = false;
  std::error_code ec;
  fs::path viewers = s.directory / "viewers";
  if (!fs::is_directory(viewers, ec)) return false;
  auto fileNow = fs::file_time_type::clock::now();
  for (const auto& entry : fs::directory_iterator(viewers, ec)) {
    if (entry.path().extension() != ".alive") continue;
    auto written = fs::last_write_time(entry.path(), ec);
    if (ec) continue;
    if (fileNow - written < std::chrono::seconds(60)) {
      s.viewerAlive = true;
      break;
    }
  }
  return s.viewerAlive;
}

std::string localTime() {
  std::time_t t = std::time(nullptr);
  std::tm tm{};
#ifdef _WIN32
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char buffer[32];
  std::strftime(buffer, sizeof buffer, "%Y-%m-%dT%H:%M:%S", &tm);
  return buffer;
}

SnapZone toSnap(const core::DebugZoneRect& z) { return SnapZone{z.id, z.x0, z.y0, z.x1, z.y1, z.channel}; }

}  // namespace

void DebugPublisher::configure(fs::path directory, PublishMode mode, double minIntervalSeconds) {
  State& s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  s.directory = std::move(directory);
  s.mode = mode;
  s.minIntervalSeconds = minIntervalSeconds;
  s.viewerCheckedAt = {};
}

fs::path DebugPublisher::defaultDirectory() {
  std::error_code ec;
  fs::path temp = fs::temp_directory_path(ec);
  if (ec) temp = ".";
  return temp / "freerouting-debug";
}

fs::path DebugPublisher::directory() {
  State& s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.directory;
}

PublishMode DebugPublisher::mode() {
  State& s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.mode;
}

bool DebugPublisher::wanted(const core::DebugTag& tag) {
  if (tag.channel.empty()) return false;
  State& s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.mode == PublishMode::OFF) return false;
  return s.mode == PublishMode::ALWAYS || viewerAliveLocked(s);
}

fs::path DebugPublisher::channelDirectory(const fs::path& root, const std::string& channel) {
  fs::path path = root / "channels";
  std::stringstream in(channel);
  std::string segment;
  while (std::getline(in, segment, '/')) {
    if (!segment.empty()) path /= safeSegment(segment);
  }
  return path;
}

bool DebugPublisher::writeAtomically(const fs::path& path, const std::string& text) {
  std::error_code ec;
  fs::create_directories(path.parent_path(), ec);
  std::ostringstream id;
  id << std::this_thread::get_id();
  fs::path temporary = path;
  temporary += ".tmp" + safeSegment(id.str());
  {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!out) return false;
  }
  fs::rename(temporary, path, ec);
  if (ec) {  // Windows: the target may be open in the viewer for a moment
    for (int attempt = 0; attempt < 5 && ec; attempt++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      fs::remove(path, ec);
      fs::rename(temporary, path, ec);
    }
    if (ec) {
      fs::remove(temporary, ec);
      return false;
    }
  }
  return true;
}

void DebugPublisher::publish(const core::DebugTag& tag, board::facade::BasicBoard& board, const PublishPoint& point) {
  if (!wanted(tag)) return;
  State& s = state();
  fs::path root;
  long long seq = 0;
  double elapsed = 0;
  std::string time;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    ChannelState& channel = s.channels[tag.channel];
    Clock::time_point now = Clock::now();
    if (channel.busy) return;
    if (!point.force && channel.seen && now < channel.next) return;
    if (!channel.seen) {
      channel.seen = true;
      channel.first = now;
    }
    channel.busy = true;
    seq = ++channel.seq;
    elapsed = std::chrono::duration<double>(now - channel.first).count();
    root = s.directory;
    time = localTime();
  }
  Clock::time_point started = Clock::now();
  try {
    CaptureOptions options;
    options.firstNet = tag.firstNet;
    BoardSnapshot snapshot = captureBoard(board, options);
    snapshot.channel = tag.channel;
    snapshot.design = tag.design;
    snapshot.label = point.label;
    snapshot.stage = point.stage;
    snapshot.pass = point.pass;
    snapshot.seq = seq;
    snapshot.elapsedSeconds = elapsed;
    snapshot.time = time;
    snapshot.score = point.score;
    snapshot.extra = point.extra;
    if (tag.zone) snapshot.zone = toSnap(*tag.zone);
    for (const core::DebugZoneRect& z : tag.zones) snapshot.zones.push_back(toSnap(z));
    fs::path directory = channelDirectory(root, tag.channel);
    writeAtomically(directory / "latest.json", snapshot.toJson(true).dump());
    // A channel starts a new history with its first publication of this process.
    std::ofstream history(directory / "history.jsonl",
                          std::ios::binary | (seq == 1 ? std::ios::trunc : std::ios::app));
    if (history) history << snapshot.toJson(false).dump() << '\n';
  } catch (...) {
    // The debug view never stops the routing.
  }
  double cost = std::chrono::duration<double>(Clock::now() - started).count();
  std::lock_guard<std::mutex> lock(s.mutex);
  ChannelState& channel = s.channels[tag.channel];
  channel.busy = false;
  double wait = std::max(s.minIntervalSeconds, 10.0 * cost);
  channel.next = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(wait));
}

void DebugPublisher::publish(const core::RoutingJob& job, const PublishPoint& point) {
  if (job.board == nullptr) return;
  publish(job.debug, *job.board, point);
}

std::string channelName(const std::string& prefix, const std::string& design, int zoneId) {
  std::string stem = fs::path(design).stem().string();
  std::string name = safeSegment(prefix) + "-" + safeSegment(stem.empty() ? std::string("board") : stem);
  if (zoneId > 0) name += "-zone" + std::to_string(zoneId);
  return name;
}

}  // namespace freerouting::debugview
