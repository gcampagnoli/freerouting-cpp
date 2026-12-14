// Model Context Protocol server: JSON-RPC 2.0 over stdio (one message per line). Tools: see
// src/freerouting/mcp/McpServer.hpp. Logs go to stderr; stdout carries only protocol messages.
//
//   freerouting_mcp [-ll <level>]
//
// Client configuration (Claude Desktop, Cursor, Cline):
//   { "mcpServers": { "freerouting-cpp": { "command": "/path/to/freerouting_mcp" } } }

#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/mcp/McpServer.hpp"

#include <iostream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using Log = freerouting::logger::FRLogger;

#ifdef FREEROUTING_MIMALLOC
namespace freerouting {
const char* allocatorName();  // apps/mimalloc_override.cpp
}
#endif

int main(int argc, char** argv) {
  std::vector<std::string> args(argv + 1, argv + argc);
  std::vector<std::string> routerSettings;  // --router.<path>=<value>: the base of every job
  for (size_t i = 0; i < args.size(); i++) {
    if (args[i].rfind("--router.", 0) == 0) {
      routerSettings.push_back(args[i]);
      continue;
    }
    if (args[i] == "-ll" && i + 1 < args.size()) {
      const std::string& level = args[++i];
      if (level == "trace") Log::setLevel(freerouting::logger::LogLevel::Trace);
      else if (level == "debug") Log::setLevel(freerouting::logger::LogLevel::Debug);
      else if (level == "info") Log::setLevel(freerouting::logger::LogLevel::Info);
      else if (level == "warn") Log::setLevel(freerouting::logger::LogLevel::Warn);
      else if (level == "error") Log::setLevel(freerouting::logger::LogLevel::Error);
      else if (level == "off") Log::setLevel(freerouting::logger::LogLevel::Off);
    } else if (args[i] == "-h" || args[i] == "--help") {
      std::cerr << "usage: freerouting_mcp [-ll trace|debug|info|warn|error|off] [--router.<path>=<value> ...]\n"
                   "--router.* settings are the base of every job and design tool (see list_router_settings).\n"
                   "Model Context Protocol server over stdio (JSON-RPC 2.0, one message per line).\n";
      return 0;
    }
  }
#ifdef _WIN32
  // No CR LF translation of the protocol stream.
  _setmode(_fileno(stdout), _O_BINARY);
  _setmode(_fileno(stdin), _O_BINARY);
#endif
  // Only protocol messages on stdout: anything else written to std::cout goes to stderr. (No
  // sync_with_stdio(false) here: it replaces the standard stream buffers, protocolOut's included.)
  std::ostream protocolOut(std::cout.rdbuf());
  std::cout.rdbuf(std::cerr.rdbuf());

#ifdef FREEROUTING_MIMALLOC
  Log::info(std::string("Freerouting MCP server (stdio), memory allocator: ") + freerouting::allocatorName() + ".");
#else
  Log::info("Freerouting MCP server (stdio).");
#endif
  int status = 0;
  {
    freerouting::mcp::McpServer server;
    std::string commandLine;
    for (int i = 0; i < argc; i++) commandLine += (i > 0 ? " " : "") + std::string(argv[i]);
#ifdef FREEROUTING_MIMALLOC
    server.setRuntimeInfo(commandLine, freerouting::allocatorName());
#else
    server.setRuntimeInfo(commandLine, "system");
#endif
    try {
      server.setBaseSettings(routerSettings);
    } catch (const std::exception& e) {
      Log::error(e.what());
      return 2;
    }
    if (!routerSettings.empty()) {
      Log::info("Router settings of the command line, the base of every job: " + std::to_string(routerSettings.size()) + ".");
    }
    try {
      server.run(std::cin, protocolOut);
    } catch (const std::exception& e) {
      Log::error("MCP server failed", &e);
      status = 1;
    }
    server.shutdown(true);
  }
  std::cout.rdbuf(protocolOut.rdbuf());
  return status;
}
