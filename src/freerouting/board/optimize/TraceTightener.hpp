#pragma once
// Port of app.freerouting.board.optimize.TraceTightener
//
// The Java subclasses TraceTightener45, TraceTightener90 and TraceTightenerAnyAngle are
// package-private; they are declared in TraceTightenerImpl.hpp.

#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/datastructures/TimeLimit.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"

#include <memory>
#include <optional>
#include <set>
#include <vector>

namespace freerouting::datastructures {
class Stoppable;
}

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::board::model::items {
class Pin;
}

namespace freerouting::board::model::trace {
class PolylineTrace;
}

namespace freerouting::board::optimize {

/// Pulls traces tight (shortens them while keeping clearance) and smoothens their corners.
class TraceTightener {
 public:
  using PinSet = std::set<model::items::Pin*, datastructures::ComparableLess>;
  using CostFactors = std::vector<autoroute::maze::ExpansionCostFactor>;

  virtual ~TraceTightener() = default;
  TraceTightener(const TraceTightener&) = delete;
  TraceTightener& operator=(const TraceTightener&) = delete;

  /// Restricts tightening to these nets (empty: all nets).
  const std::vector<int> onlyNetNoArr;

  /// Creates the tightener matching the trace angle restriction of the board. clipShape nullptr:
  /// no clipping.
  static std::unique_ptr<TraceTightener> getInstance(
      facade::RoutingBoard& board, std::vector<int> onlyNetNoArr,
      geometry::planar::IntOctagonPtr clipShape, int minTranslateDist,
      datastructures::Stoppable* stoppableThread, int timeLimit,
      geometry::planar::PointPtr keepPoint, int keepPointLayer);

  /// Optimizes the traces (and with traceCosts also the vias) in the changed area of the board.
  void optChangedArea(const CostFactors* traceCosts);

  /// Pulls polyline tight; returns the same pointer if nothing changed.
  geometry::planar::PolylinePtr pullTight(const geometry::planar::PolylinePtr& polyline, int layer,
                                          int halfWidth, const std::vector<int>& netNumbers,
                                          int clearanceClassIndex, const PinSet& contactPins);

  /// Pulls polyline tight with the current layer, width, nets and clearance class.
  virtual geometry::planar::PolylinePtr pullTight(const geometry::planar::PolylinePtr& polyline) = 0;

  /// Smoothens acute angles at contacts of trace with other traces.
  bool smoothenEndCornersAtTrace(model::trace::PolylineTrace& trace);

  /// Splits the traces at the keep point; true if something was split.
  bool splitTracesAtKeepPoint();

 protected:
  static constexpr double c_max_cos_angle = 0.999;
  static constexpr double c_min_corner_dist_square = 0.9;
  static constexpr int MAX_ROUNDS = 1000;

  TraceTightener(facade::RoutingBoard& board, std::vector<int> onlyNetNoArr,
                 datastructures::Stoppable* stoppableThread, int timeLimit,
                 geometry::planar::PointPtr keepPoint, int keepPointLayer);

  facade::RoutingBoard& board;
  int currentLayer = 0;
  int currentHalfWidth = 0;
  std::vector<int> currentNetNumbers;
  int currentClearanceClassIndex = 0;
  /// nullptr: no clipping (Java null).
  geometry::planar::IntOctagonPtr currentClipShape;
  /// Java Set<Pin> contactPins, nullable.
  std::optional<PinSet> contactPins;
  int minTranslateDist = 0;

  double getMinContactChamferRoom() const;
  bool mustStopAfter(int rounds);
  bool isStopRequested();
  const PinSet* contactPinsPtr() const { return contactPins ? &*contactPins : nullptr; }
  /// board.checkTraceShape with the current layer, nets, clearance class and contact pins.
  bool checkTraceShape(const geometry::planar::TileShapePtr& shape);
  /// Joins point to the board's changed area on the current layer (if marking).
  void joinChangedArea(const geometry::planar::FloatPoint& point);

  virtual geometry::planar::PolylinePtr repositionLines(const geometry::planar::PolylinePtr& polyline);
  /// Translates lines[no] towards the nearer neighbour corner; nullptr if not possible.
  virtual geometry::planar::LinePtr repositionLine(const std::vector<geometry::planar::LinePtr>& lines,
                                                   int no);
  geometry::planar::PolylinePtr skipSegmentsOfLength0(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::PolylinePtr avoidAcidTraps(const geometry::planar::PolylinePtr& polyline);

  /// nullptr if the start corner could not be smoothened.
  virtual geometry::planar::PolylinePtr smoothenStartCornerAtTrace(model::trace::PolylineTrace& trace) = 0;
  virtual geometry::planar::PolylinePtr smoothenEndCornerAtTrace(model::trace::PolylineTrace& trace) = 0;

 private:
  bool smoothenEndCornersAtTrace1(model::trace::PolylineTrace& trace);
  geometry::planar::PolylinePtr smoothenEndCornersAtTrace2(model::trace::PolylineTrace* trace);

  datastructures::Stoppable* stoppableThread_;
  std::optional<datastructures::TimeLimit> timeLimit_;
  geometry::planar::PointPtr keepPoint_;
  int keepPointLayer_;
};

}  // namespace freerouting::board::optimize
