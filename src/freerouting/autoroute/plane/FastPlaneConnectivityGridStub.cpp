// TEMPORARY stub of FastPlaneConnectivityGrid.evaluateFracture until the grid is ported.
// Matches the Java early-outs exactly; for more than one item it reports a single island
// (Java would rasterize the plane and may find several).
#include "freerouting/autoroute/plane/FastPlaneConnectivityGrid.hpp"

#include "freerouting/logger/FRLogger.hpp"

#include <atomic>

namespace freerouting::autoroute::plane {

FastPlaneConnectivityGrid::PlaneFractureResultPtr FastPlaneConnectivityGrid::evaluateFracture(
    board::model::items::ConductionArea& ca, board::facade::BasicBoard& board,
    const std::vector<Item*>& sameNetItems, FractureMemo* memo) {
  (void)ca;
  (void)board;
  (void)memo;
  if (sameNetItems.empty()) {
    return std::make_shared<const PlaneFractureResult>(std::map<int, std::vector<Item*>>{});
  }
  if (sameNetItems.size() > 1) {
    static std::atomic<bool> warned{false};
    if (!warned.exchange(true)) {
      logger::FRLogger::warn(
          "FastPlaneConnectivityGrid is not ported yet: conduction areas are treated as "
          "unfractured");
    }
  }
  std::map<int, std::vector<Item*>> singleIsland;
  singleIsland[0] = sameNetItems;
  return std::make_shared<const PlaneFractureResult>(std::move(singleIsland));
}

}  // namespace freerouting::autoroute::plane
