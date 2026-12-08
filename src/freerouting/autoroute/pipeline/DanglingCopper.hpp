#pragma once
// Port of app.freerouting.autoroute.pipeline.DanglingCopper: removes trace tails left after a
// stage unless that would open connections.

#include <optional>
#include <string>

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::autoroute::pipeline {

struct DanglingCopper {
  static constexpr int MAX_PASSES = 16;
  /// The log line, or nullopt (Java null) when there are no tails.
  static std::optional<std::string> remove(board::facade::RoutingBoard& board, const std::string& where);
};

}  // namespace freerouting::autoroute::pipeline
