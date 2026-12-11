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
//
// Not ported: HTTP / SSE / WebSocket transports, authentication, analytics, KiCad JSON and .rules
// inputs, log streaming. Only Specctra DSN in and SES out.

#include "freerouting/mcp/Json.hpp"

#include <iosfwd>
#include <map>
#include <memory>
#include <mutex>
#include <string>

namespace freerouting::mcp {

struct McpJob;
struct McpSession;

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

 private:
  Json handleInitialize(const Json& params);
  Json handleToolsList();
  Json handleToolsCall(const Json& params);
  Json callTool(const std::string& name, const Json& args, bool& isError);

  std::shared_ptr<McpJob> findJob(const std::string& id);
  void startJob(const std::shared_ptr<McpJob>& job);

  std::mutex mutex_;
  std::map<std::string, std::shared_ptr<McpSession>> sessions_;
  std::map<std::string, std::shared_ptr<McpJob>> jobs_;
  std::string clientInfo_;
};

}  // namespace freerouting::mcp
