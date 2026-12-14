#pragma once
// MCP server of the debug view: freerouting_mcp --debug-view [--debug-dir <dir>]. A second MCP
// connection next to the routing one; while it is connected the routing server publishes board
// snapshots (debugview/DebugPublisher) and this one lists and draws them:
//
//   list_views    the channels (jobs, zones, placements) with connections, unrouted, pass, DRC
//   show_view     PNG (and/or SVG) of a channel, the whole board or one zone, with the counts
//   view_history  the counts publication by publication (pass by pass)
//   wait_for_view waits for the next publication of a channel
//   clear_views   removes old channels
//
// Both processes must see the same directory: by default <temp>/freerouting-debug.

#include "freerouting/mcp/Json.hpp"

#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <iosfwd>
#include <mutex>
#include <thread>

namespace freerouting::mcp {

class DebugViewServer {
 public:
  explicit DebugViewServer(std::filesystem::path directory);
  ~DebugViewServer();
  DebugViewServer(const DebugViewServer&) = delete;
  DebugViewServer& operator=(const DebugViewServer&) = delete;

  void run(std::istream& in, std::ostream& out);
  Json handle(const Json& request);

 private:
  Json toolList() const;
  /// The content array of a tools/call result; isError set on a failure.
  Json callTool(const std::string& name, const Json& args, bool& isError);
  void heartbeat();

  std::filesystem::path directory_;
  std::filesystem::path aliveFile_;
  std::mutex mutex_;
  std::condition_variable stopSignal_;
  bool stopping_ = false;
  std::thread heartbeat_;
};

}  // namespace freerouting::mcp
