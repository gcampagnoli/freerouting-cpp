#pragma once
// Port of app.freerouting.core.BoardSettingsApplier: applies the router settings that change the
// board rules (edge / hole clearances, exact copper, via in pad, plane nets, tolerances, meanders).
//
// RoutingJob.drcSettings is not ported, so applyClearanceToleranceOverride only updates the board
// rules. The Java LinkedHashMaps are kept as insertion ordered vectors.

#include <utility>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::core {

class RoutingJob;

class BoardSettingsApplier {
 public:
  void reset();
  void applyAll(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyHoleToHole(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyExactCopperOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyViaInPadAutoDetection(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyHoleClearanceOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyCopperToEdgeClearanceOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyPlaneNetsOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyPlaneAsObstacleOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyClearanceToleranceOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);
  void applyMeanderSettingsOverride(board::facade::RoutingBoard* board, RoutingJob* routingJob);

 private:
  static constexpr const char* BOARD_EDGE_CLEARANCE_CLASS_NAME = "board_edge";
  static constexpr const char* HOLE_EDGE_CLEARANCE_CLASS_NAME = "hole_edge";
  static constexpr const char* HOLE_CLASS_SUFFIX = "+hole_edge";

  int assignHoleKeepoutClearanceClass(board::facade::RoutingBoard& board, int holeClearanceBoardUnits);
  /// -1 (Java null) if none.
  int findDerivedHoleClassForSource(int sourceClassNo) const;
  bool hasDerivedSource(int classNo) const;
  int derivedSource(int classNo) const;

  bool edgeClearanceAppliedByOverride_ = false;
  /// LinkedHashMap<Integer, Integer>: derived hole class -> source class.
  std::vector<std::pair<int, int>> derivedHoleClearanceSources_;
};

}  // namespace freerouting::core
