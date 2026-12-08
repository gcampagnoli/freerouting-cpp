#pragma once
// Port of app.freerouting.autoroute.maze.MazeFanoutDiagnostics

#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <string>

namespace freerouting::autoroute::maze {

/// Trace output for the fanout of selected pins.
class MazeFanoutDiagnostics {
 public:
  explicit MazeFanoutDiagnostics(const AutorouteControl& ctrl) : ctrl_(ctrl) {}

  bool enabled() const {
    return ctrl_.isFanout && ctrl_.fanoutStartPinName.has_value() &&
           ctrl_.fanoutStartPinName->rfind("U27-", 0) == 0;
  }
  std::string labelForLog() const { return label(); }
  void trace(const std::string& event, const std::string& message) const {
    if (!enabled()) {
      return;
    }
    freerouting::logger::FRLogger::trace("FANOUT_DIAG event=" + event + ", pin=" + label() +
                                         ", net=" + std::to_string(ctrl_.netNumber) + ", " + message);
  }

 private:
  std::string label() const {
    return ctrl_.fanoutStartPinName ? *ctrl_.fanoutStartPinName
                                    : "fanout-pin(net=" + std::to_string(ctrl_.netNumber) + ")";
  }
  const AutorouteControl& ctrl_;
};

}  // namespace freerouting::autoroute::maze
