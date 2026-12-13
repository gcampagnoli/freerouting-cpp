#pragma once
// Descriptions of the router settings, for the MCP tool list_router_settings and the docs. The
// paths are those of listSettings() (below "router."); the defaults are not written here, they are
// read from DefaultSettings.

#include <string>

namespace freerouting::settings {

/// What the setting does and its accepted values; empty when the path has no description.
std::string settingDescription(const std::string& path);

/// Group of a path, for the listing: autorouter, fanout, optimizer, scoring, router_scoring,
/// optimizer_scoring or board (the leaves directly below "router.").
std::string settingGroup(const std::string& path);

}  // namespace freerouting::settings
