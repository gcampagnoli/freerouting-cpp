#pragma once
// Port of app.freerouting.board.actions.ForcedPadRouter

#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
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
}

namespace freerouting::board::actions {

/// Inserts pad or via shapes, shoving the obstacle traces and vias aside.
class ForcedPadRouter {
 public:
  using Item = model::items::Item;
  using ShapeEntrySide = model::structure::ShapeEntrySide;

  enum class CheckDrillResult { DRILLABLE, DRILLABLE_WITH_ATTACH_SMD, NOT_DRILLABLE };

  explicit ForcedPadRouter(facade::RoutingBoard& board) : board_(board) {}

  /// True if line is in front of side fromSide of padShape (only meaningful for octagons).
  static bool inFrontOfPad(const geometry::planar::Line& line,
                           const geometry::planar::TileShape& padShape, int fromSide, int width,
                           bool withSides);

  CheckDrillResult checkForcedPad(const geometry::planar::TileShapePtr& padShape,
                                  const ShapeEntrySide* fromSide, int layer,
                                  const std::vector<int>& netNumbers, int clearanceClassIndex,
                                  bool copperSharingAllowed,
                                  const std::vector<Item*>* ignoreItems, int maxRecursionDepth,
                                  int maxViaRecursionDepth, bool checkOnlyFront,
                                  const datastructures::TimeLimit* timeLimit,
                                  bool holeOnly = false,
                                  const geometry::planar::Shape* exactPadShape = nullptr);

  bool forcedPad(const geometry::planar::TileShapePtr& padShape, const ShapeEntrySide* fromSide,
                 int layer, const std::vector<int>& netNumbers, int clearanceClassIndex,
                 bool copperSharingAllowed, const std::vector<Item*>* ignoreItems,
                 int maxRecursionDepth, int maxViaRecursionDepth, bool holeOnly = false,
                 const geometry::planar::Shape* exactPadShape = nullptr);

  ShapeEntrySide calcFromSide(const geometry::planar::TileShape& shape,
                              const geometry::planar::PointPtr& shapeCenter, int layer, int offset,
                              int clearanceClassIndex);

 private:
  facade::RoutingBoard& board_;
};

}  // namespace freerouting::board::actions
