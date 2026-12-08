#pragma once
// Port of app.freerouting.autoroute.maze.AutorouteControl.ExpansionCostFactor (a Java record
// nested in AutorouteControl; a separate header so the optimize package can use it before the
// autoroute package is ported).

namespace freerouting::autoroute::maze {

/// Horizontal and vertical costs for traces on a board layer.
struct ExpansionCostFactor {
  double horizontal;
  double vertical;
};

}  // namespace freerouting::autoroute::maze
