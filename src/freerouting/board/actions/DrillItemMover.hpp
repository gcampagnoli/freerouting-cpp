#pragma once
// Port of app.freerouting.board.actions.DrillItemMover
//
// Java Collection<Item> ignoreItems (nullable, appended to by check) is a nullable
// std::vector<Item*>*.

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <vector>

namespace freerouting::datastructures {
class TimeLimit;
}
namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Item;
class DrillItem;
class Via;
}  // namespace freerouting::board::model::items
namespace freerouting::board::model::structure {
class ShapeEntrySide;
}

namespace freerouting::board::actions {

/// Moves drill items (vias, pins) and shoves the obstacles out of the way.
class DrillItemMover {
 public:
  using Item = model::items::Item;

  DrillItemMover() = delete;

  /// True if drillItem can be moved by vector, shoving obstacles away.
  static bool check(model::items::DrillItem& drillItem, const geometry::planar::Vector& vector,
                    int maxRecursionDepth, int maxViaRecursionDepth,
                    std::vector<Item*>* ignoreItems, facade::RoutingBoard& board,
                    const datastructures::TimeLimit* timeLimit);

  /// Moves drillItem by vector, shoving obstacles away. False if that was not possible.
  static bool insert(model::items::DrillItem& drillItem, const geometry::planar::Vector& vector,
                     int maxRecursionDepth, int maxViaRecursionDepth,
                     geometry::planar::IntOctagonPtr tidyRegion, facade::RoutingBoard& board);

  /// Like insert; if tidyRegionHolder points to a non-null octagon, it is enlarged by the moved
  /// item shapes (Java IntOctagon[] holder).
  static bool insertJoiningTidyRegion(model::items::DrillItem& drillItem,
                                      const geometry::planar::Vector& vector,
                                      int maxRecursionDepth, int maxViaRecursionDepth,
                                      geometry::planar::IntOctagonPtr* tidyRegionHolder,
                                      facade::RoutingBoard& board);

  /// Shoves the vias inside obstacleShape out of it. False if that failed after a partial move.
  static bool shoveVias(const geometry::planar::TileShapePtr& obstacleShape,
                        const model::structure::ShapeEntrySide* fromSide, int layer,
                        const std::vector<int>& netNumbers, int clearanceClassIndex,
                        const std::vector<Item*>* ignoreItems, int maxRecursionDepth,
                        int maxViaRecursionDepth, bool copperSharingAllowed,
                        facade::RoutingBoard& board,
                        const geometry::planar::Shape* exactShape = nullptr);

  /// Candidate new centers for via so that it no longer overlaps obstacleShape.
  static std::vector<geometry::planar::IntPointPtr> tryShoveViaPoints(
      const geometry::planar::TileShapePtr& obstacleShape, int layer, model::items::Via& via,
      int clearanceClassIndex, bool extendedCheck, facade::RoutingBoard& board);

 private:
  static geometry::planar::ShapePtr movedCopper(model::items::DrillItem& drillItem, int index,
                                                const geometry::planar::Vector& vector,
                                                const facade::RoutingBoard& board);
};

}  // namespace freerouting::board::actions
