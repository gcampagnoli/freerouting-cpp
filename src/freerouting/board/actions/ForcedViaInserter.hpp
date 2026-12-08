#pragma once
// Port of app.freerouting.board.actions.ForcedViaInserter
//
// Java Boolean attachSmdAllowed (nullable) is std::optional<bool>; the nullable int[]
// tracePenHalfwidthArr of check is a nullable pointer.

#include "freerouting/board/actions/ForcedPadRouter.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <optional>
#include <vector>

namespace freerouting::core::library {
class Padstack;
}
namespace freerouting::rules {
class ViaInfo;
}

namespace freerouting::board::actions {

/// Inserts vias, shoving the obstacles aside.
class ForcedViaInserter {
 public:
  using CheckDrillResult = ForcedPadRouter::CheckDrillResult;

  ForcedViaInserter() = delete;

  /// Checks whether a via of viaRadius can be inserted at location on layer.
  static CheckDrillResult checkLayer(double viaRadius, int clearanceClassIndex,
                                     bool attachSmdAllowed,
                                     const geometry::planar::TileShape& roomShape,
                                     const geometry::planar::PointPtr& location, int layer,
                                     const std::vector<int>& netNumbers, int maxRecursionDepth,
                                     int maxViaRecursionDepth, facade::RoutingBoard& board,
                                     int traceHalfWidth, int traceClearanceClass,
                                     bool circularCopper = false);

  static bool check(const rules::ViaInfo& viaInfo, const geometry::planar::PointPtr& location,
                    const std::vector<int>& netNumbers, int maxRecursionDepth,
                    int maxViaRecursionDepth, facade::RoutingBoard& board,
                    const std::vector<int>* tracePenHalfwidthArr, int traceClearanceClassIndex,
                    std::optional<bool> attachSmdAllowed = std::nullopt);

  static bool insert(const rules::ViaInfo& viaInfo, const geometry::planar::PointPtr& location,
                     const std::vector<int>& netNumbers, int traceClearanceClassIndex,
                     const std::vector<int>& tracePenHalfwidthArr, int maxRecursionDepth,
                     int maxViaRecursionDepth, facade::RoutingBoard& board,
                     std::optional<bool> attachSmdAllowed = std::nullopt);

  /// True if the drill hole of viaPadstack at location would lie in an own-net SMD pad.
  static bool holeInSmdPad(facade::RoutingBoard& board, const core::library::Padstack& viaPadstack,
                           const geometry::planar::PointPtr& location,
                           const std::vector<int>& netNumbers);

  /// True if a via at location would violate the clearance to a pin of its own net.
  static bool crowdsOwnPad(facade::RoutingBoard& board, const core::library::Padstack& viaPadstack,
                           int viaClearanceClass, const geometry::planar::PointPtr& location,
                           int netNumber);

 private:
  static geometry::planar::TileShapePtr compensatePadShape(const geometry::planar::TileShapePtr& shape,
                                                           int clearanceClassIndex, int layer,
                                                           facade::RoutingBoard& board);
  static geometry::planar::ShapePtr holeCheckShape(const core::library::Padstack& padstack,
                                                   const geometry::planar::PointPtr& location,
                                                   facade::RoutingBoard& board);
  /// std::nullopt for Java null.
  static std::optional<model::structure::ShapeEntrySide> calculateFromSide(
      const geometry::planar::FloatPoint& viaLocation, const geometry::planar::TileShape& viaShape,
      const geometry::planar::TileShape& roomShape, double dist, bool is90Degree);
};

}  // namespace freerouting::board::actions
