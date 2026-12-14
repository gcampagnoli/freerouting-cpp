#pragma once
// Model Context Protocol server of freerouting_mcp: JSON-RPC 2.0 over stdio, one message per line
// (the MCP stdio transport). Port of the local (offline) mode of the Java MCP server
// (app.freerouting.api.mcp, docs/API/MCP.md, option B) with the same tool names. The Java server
// bridges its REST API; here the tools act on an in-process store of sessions and jobs:
//
//   REST style tools (arguments path / query / body or flat; result {status, contentType, body}):
//     get_system_status, create_session, list_sessions, get_session_details, enqueue_job,
//     list_jobs, upload_job_input_file, update_job_settings, get_effective_settings, start_job,
//     cancel_job, get_job_details, download_job_output_file, get_job_drc_summary, autoroute_board
//   Custom tools (flat arguments, result is the inner object):
//     encode_base64, decode_base64, upload_job_input_from_local_file,
//     download_job_output_to_local_file, get_board_zones (C++ only: the zones of the zoned router)
//   Also REST style: get_system_environment, get_session_logs, get_job_logs, get_job_drc_report
//
// Not ported: HTTP / SSE / WebSocket transports, authentication, analytics, KiCad JSON and .rules
// inputs and outputs, log streaming, the zone island check of the DRC report. Specctra DSN in, SES out.

#include "freerouting/mcp/Json.hpp"

#include <chrono>
#include <iosfwd>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace freerouting::mcp {

struct McpJob;
struct McpSession;
struct McpToolTask;

class McpServer {
 public:
  McpServer();
  ~McpServer();
  McpServer(const McpServer&) = delete;
  McpServer& operator=(const McpServer&) = delete;

  /// Reads requests from in until end of file, writes responses to out (one JSON per line).
  void run(std::istream& in, std::ostream& out);
  /// Handles one JSON-RPC message; returns the response, or a null value for notifications.
  Json handle(const Json& request);

  /// Waits for the routing threads of all jobs (they are asked to stop first when cancel is true).
  void shutdown(bool cancel);

  /// For get_system_environment: the command line and the memory allocator of the executable.
  void setRuntimeInfo(std::string commandLine, std::string allocator);

  /// Router settings of the server's command line (--router.<path>=<value>): the base of every job
  /// and design tool, below the settings of the call. A bad one is logged and skipped. Returns the number kept.
  size_t setBaseSettings(const std::vector<std::string>& settingsArgs);

 private:
  Json handleInitialize(const Json& params);
  Json handleToolsList();
  Json handleToolsCall(const Json& params);
  Json callTool(const std::string& name, const Json& args, bool& isError);
  Json toolTaskJson(const Json& args, bool& isError);

  std::shared_ptr<McpJob> findJob(const std::string& id);
  void startJob(const std::shared_ptr<McpJob>& job);

  struct LogLine {
    std::string timestamp;
    int level;
    std::string message;
    std::string jobId;
  };
  void onLog(const std::string& timestamp, int level, const std::string& message, const std::string& context);
  std::vector<LogLine> logsOf(const std::vector<std::string>& jobIds, int minLevel, size_t limit);

  std::mutex mutex_;
  std::map<std::string, std::shared_ptr<McpSession>> sessions_;
  std::map<std::string, std::shared_ptr<McpJob>> jobs_;
  std::map<std::string, std::shared_ptr<McpToolTask>> toolTasks_;  // async tool calls (get_tool_task)
  std::string clientInfo_;
  std::string commandLine_;
  std::vector<std::string> baseSettingsArgs_;
  // place_route_zone: priority nets closed in earlier runs, by design and zone (also kept in
  // <design>.zone-memory.json when the design is a file).
  std::mutex zoneMemoryMutex_;
  std::map<std::string, std::vector<std::string>> zoneMemory_;
  std::string allocator_;
  std::chrono::system_clock::time_point startedAt_ = std::chrono::system_clock::now();

  // Log capture (only logMutex_ is taken from the logger sink: nothing may log while holding it).
  std::mutex logMutex_;
  std::map<std::string, std::vector<LogLine>> jobLogs_;
  std::vector<std::string> runningJobIds_;
  int logSinkId_ = 0;
};

}  // namespace freerouting::mcp
