#pragma once
// Port of app.freerouting.board.optimize.ViaOptimizer

#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"

#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Via;
}

namespace freerouting::board::optimize {

class ViaMoveHistory;

/// Contains functions for optimizing and improving the via locations.
class ViaOptimizer {
 public:
  using CostFactors = std::vector<autoroute::maze::ExpansionCostFactor>;

  ViaOptimizer() = delete;

  /// Optimizes the location of a via connected to at most 2 traces according to the trace costs
  /// on the layers of the connected traces (traceCosts nullptr: cost 1 everywhere).
  static bool optViaLocation(facade::RoutingBoard& board, model::items::Via& via,
                             const CostFactors* traceCosts, int tracePullTightAccuracy,
                             int maxRecursionDepth);
  static bool optViaLocation(facade::RoutingBoard& board, model::items::Via& via,
                             const CostFactors* traceCosts, int tracePullTightAccuracy,
                             int maxRecursionDepth, ViaMoveHistory& history);
};

}  // namespace freerouting::board::optimize
