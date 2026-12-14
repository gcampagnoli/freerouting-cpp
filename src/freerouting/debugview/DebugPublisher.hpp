#pragma once
// Publication of board snapshots for the debug view. The routing process (freerouting_mcp) writes
// the latest snapshot of each channel (a job, a zone of a job, a placement) to
//
//   <dir>/channels/<channel>/latest.json   (geometry and counts, replaced atomically)
//   <dir>/channels/<channel>/history.jsonl (counts only, one line per publication)
//
// and the debug view process (freerouting_mcp --debug-view) reads and draws them. By default the
// routing process publishes only while a debug view is connected: the view keeps
// <dir>/viewers/<pid>.alive fresh. Publishing only reads the board, in the routing thread, between
// passes; it is rate limited per channel (min interval, and at most ~10% of the time).
//
// Channels come from RoutingJob::debug (no channel: nothing published). The environment variable
// FREEROUTING_DEBUG_DIR, when set, publishes always to that directory (tests, command line).

#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/debugview/BoardSnapshot.hpp"

#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::debugview {

enum class PublishMode { OFF, WHEN_VIEWER, ALWAYS };

struct PublishPoint {
  std::string stage;  // fanout, routing, zones, placement, done
  int pass = 0;
  std::string label;
  bool force = false;  // ignore the rate limit (stage ends)
  std::optional<double> score;
  std::vector<std::pair<std::string, double>> extra;
};

class DebugPublisher {
 public:
  static void configure(std::filesystem::path directory, PublishMode mode, double minIntervalSeconds = 3.0);
  /// <temp>/freerouting-debug
  static std::filesystem::path defaultDirectory();
  static std::filesystem::path directory();
  static PublishMode mode();
  /// Cheap check: a channel is set and publishing is on (with a live viewer when WHEN_VIEWER).
  static bool wanted(const core::DebugTag& tag);
  /// Captures and writes the board if wanted and not rate limited. Never throws.
  static void publish(const core::DebugTag& tag, board::facade::BasicBoard& board, const PublishPoint& point);
  /// Same for a job (its debug tag and board).
  static void publish(const core::RoutingJob& job, const PublishPoint& point);

  /// The directory of a channel under <dir>/channels.
  static std::filesystem::path channelDirectory(const std::filesystem::path& root, const std::string& channel);
  /// Writes text to path through a temporary file and a rename.
  static bool writeAtomically(const std::filesystem::path& path, const std::string& text);
};

/// Channel names for the MCP tools: "<prefix>-<design stem>[-zone<N>]", safe as a path.
std::string channelName(const std::string& prefix, const std::string& design, int zoneId = 0);

}  // namespace freerouting::debugview
