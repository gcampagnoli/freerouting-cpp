#pragma once
// Board preparation of a headless routing job, shared by freerouting_cli and freerouting_mcp.
// Follows HeadlessRoutingSession.Builder.prepare() of the Java version for a DSN design without
// rules file, KiCad sidecars, initial session or routing scope.

#include <string>
#include <vector>

namespace freerouting::core {

class RoutingJob;

/// Reads the Specctra design into job.board and job.routerSettings and prepares the board for
/// routing. Settings: defaults < DSN file < settingsArgs (command line style: --router.<path>=<value>,
/// -mp n, -mt n). On failure returns false and sets error; job is then unusable.
bool prepareDsnJob(RoutingJob& job, const std::string& designBytes, const std::string& designName,
                   const std::vector<std::string>& settingsArgs, std::string& error);

}  // namespace freerouting::core
