#pragma once
// Port of app.freerouting.board.optimize.StepSlider: after the optimizer passes, slides short
// steps of a trace along its neighbouring segments when that shortens it or removes bends.
//
// Java HashMap<Integer, Integer> trace signatures are only looked up, so a std::map is used.

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <map>
#include <vector>

namespace freerouting::datastructures {
class Stoppable;
}
namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class ConductionArea;
}
namespace freerouting::board::model::trace {
class PolylineTrace;
}

namespace freerouting::board::optimize {

class StepSlider {
 public:
  struct Result {
    int passes;
    int triedMoves;
    int acceptedMoves;
    double lengthBefore;
    double lengthAfter;
    int bendsBefore;
    int bendsAfter;
    int viasBefore;
    int viasAfter;
    int incompleteBefore;
    int incompleteAfter;
    int violationsBefore;
    int violationsAfter;
  };

  /// stoppable may be nullptr.
  static Result run(facade::RoutingBoard& board, int pullTightAccuracy, const datastructures::Stoppable* stoppable);

  static std::vector<geometry::planar::PointPtr> slide(const std::vector<geometry::planar::IntPointPtr>& corners, int k,
                                                       int shift, const geometry::planar::Vector& step);
  static int stepCount(const std::vector<geometry::planar::PointPtr>& corners);
  static bool isStep(const std::vector<geometry::planar::PointPtr>& corners, int k);

 private:
  static constexpr int MAX_STEP_LENGTH_IN_PITCHES = 4;
  static constexpr int MAX_SLIDE_SEGMENTS = 16;
  static constexpr double BEND_WEIGHT_IN_HALF_PITCHES = 0.5;
  static constexpr int MAX_PASSES = 10;
  static constexpr int MAX_SHOVE_RECURSION_DEPTH = 0;

  struct Cost {
    double length;
    int bends;
    int vias;
  };
  using Move = std::vector<geometry::planar::PointPtr>;

  StepSlider(facade::RoutingBoard& board, int pullTightAccuracy, const datastructures::Stoppable* stoppable);
  Result runImpl();
  std::vector<Move> moves(model::trace::PolylineTrace& trace);
  static void addIfPromising(std::vector<Move>& result, Move moved, int cornerCount, int steps);
  static Move withoutCollinearCorners(const std::vector<geometry::planar::PointPtr>& corners);
  bool insert(int traceId, const Move& corners);
  bool isStopRequested() const;
  model::trace::PolylineTrace* traceById(int id);
  bool traceEntersZone(model::trace::PolylineTrace& trace);
  std::map<int, int> traceSignatures();
  static int signature(model::trace::PolylineTrace& trace);
  bool changedTraceEntersZone(const std::map<int, int>& tracesBefore);
  int halfPitch(model::trace::PolylineTrace& trace);
  Cost cost();

  facade::RoutingBoard& board_;
  int pullTightAccuracy_;
  const datastructures::Stoppable* stoppable_;
  std::vector<model::items::ConductionArea*> zones_;
};

}  // namespace freerouting::board::optimize
