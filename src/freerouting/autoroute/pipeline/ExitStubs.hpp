#pragma once
// Port of app.freerouting.autoroute.pipeline.ExitStubs: short fixed traces placed before routing
// from fine-pitch pins whose way out meets the clearances exactly, released as ordinary copper
// after routing.
//
// Java iterates a HashMap<RowKey, ...> of pad rows; the port reproduces its iteration order
// (javaHashMapOrder with the record hash). snapNearJoints iterates a HashSet<Item> (identity
// hash, so the Java order is arbitrary); the port uses the item order (ItemSet).

#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
class RoutingBoard;
}  // namespace freerouting::board::facade
namespace freerouting::board::model::items {
class Item;
class Pin;
class Trace;
}  // namespace freerouting::board::model::items
namespace freerouting::settings {
class RouterSettings;
}

namespace freerouting::autoroute::pipeline {

class ExitStubs {
 public:
  using Pin = board::model::items::Pin;
  using IntPointPtr = geometry::planar::IntPointPtr;
  using PointPtr = geometry::planar::PointPtr;
  using FloatPoint = geometry::planar::FloatPoint;

  static constexpr board::model::structure::FixedState PLACED_STATE = board::model::structure::FixedState::USER_FIXED;
  static constexpr int MIN_PINS = 8;
  static constexpr int TIGHT_SLACK = 2 * rules::ClearanceMatrix::clearance_safety_margin;
  static constexpr double INWARD_REACH_PAD_LENGTHS = 3.0;

  struct Mirror {
    IntPointPtr bend;
    IntPointPtr end;
  };

  struct Stub {
    Pin* pin;
    IntPointPtr end;
    int halfWidth;
    bool inward;
    double slack;
    IntPointPtr bend;  // nullptr for Java null
    std::optional<Mirror> mirror;

    std::vector<PointPtr> corners(const IntPointPtr& centre) const;
    std::optional<Stub> mirrored() const;
  };

  struct DiagonalResult {
    int dx;
    int dy;
    double halfLength;
    double halfWidth;
  };

  /// itemIds receives the ids of the placed stubs; nullopt (Java null) when nothing is reported.
  static std::optional<std::string> apply(const settings::RouterSettings& settings, board::facade::RoutingBoard& board,
                                          std::vector<int>& itemIds);
  static bool endReachable(board::facade::RoutingBoard& board, const Stub& stub);
  static int endProbeLength(board::facade::BasicBoard& board, const IntPointPtr& end, int layer, int half, int net,
                            int traceClass);
  /// settings may be nullptr.
  static std::vector<Stub> plan(board::facade::BasicBoard& board, const settings::RouterSettings* settings);
  static bool reachableAmong(board::facade::BasicBoard& board, const Stub& stub, const std::vector<Stub>& run,
                             const rules::ClearanceMatrix& matrix);
  static double segmentsDistance(const FloatPoint& a, const FloatPoint& b, const FloatPoint& c, const FloatPoint& d);
  static std::optional<DiagonalResult> diagonal(const geometry::planar::TileShape& shape);
  static IntPointPtr centre(Pin& pin);
  static double slack(board::facade::BasicBoard& board, const IntPointPtr& from, const IntPointPtr& to, int layer,
                      int half, int net, int traceClass, int allowance, int& largest);
  static double pathSlack(board::facade::BasicBoard& board, const std::vector<PointPtr>& corners, int layer, int half,
                          int net, int traceClass, int allowance);
  static int ruleClearance(board::facade::BasicBoard& board, int traceClass, board::model::items::Item& item, int layer,
                           int allowance);
  static int copperAllowance(board::facade::BasicBoard& board, const settings::RouterSettings* settings);
  static int modelExcess(board::facade::BasicBoard& board, board::model::items::Item& item,
                         const geometry::planar::TileShape& shape);
  static double segmentDistance(const FloatPoint& a, const FloatPoint& b, const geometry::planar::TileShape& shape);
  /// nullopt (Java null) when there are no placed stubs among itemIds.
  static std::optional<std::string> release(board::facade::RoutingBoard& board, const std::vector<int>& itemIds);
  static IntPointPtr nearestOnLine(const std::vector<PointPtr>& line, const IntPointPtr& at);
  static std::vector<PointPtr> joints(board::model::items::Trace& trace);
  static int open(board::facade::RoutingBoard& board, const std::set<int>& nets);

 private:
  struct RowEntry {
    Stub stub;
    IntPointPtr centre;
    int lateral;
  };
  struct DiagEntry {
    Stub stub;
    IntPointPtr centre;
    double lateral;
  };
  using StubsSupplier = std::function<std::vector<Stub>()>;

  static std::vector<Stub> fans(board::facade::BasicBoard& board, const std::vector<Stub>& stubs, int allowance);
  static std::vector<Stub> diagonalFans(board::facade::BasicBoard& board, const std::vector<Stub>& stubs,
                                        int allowance, const rules::ClearanceMatrix& matrix, int margin);
  static std::vector<Stub> diagonalFanOut(board::facade::BasicBoard& board, const std::vector<DiagEntry>& run, int dx,
                                          int dy, int allowance, const rules::ClearanceMatrix& matrix, int margin,
                                          bool force);
  static std::vector<Stub> reachable(board::facade::BasicBoard& board, const std::vector<Stub>& planned,
                                     const StubsSupplier& fanned, const rules::ClearanceMatrix& matrix,
                                     const StubsSupplier& staircase, int runCount, const std::set<int>* inwardPins);
  static std::vector<Stub> staircase(board::facade::BasicBoard& board, const std::vector<RowEntry>& run, int dx,
                                     int dy, int line, int allowance, const rules::ClearanceMatrix& matrix,
                                     int margin);
  static std::vector<Stub> fanOut(board::facade::BasicBoard& board, const std::vector<RowEntry>& run, int dx, int dy,
                                  int line, int allowance, const rules::ClearanceMatrix& matrix, int margin,
                                  bool force);
  static int traceClass(board::facade::BasicBoard& board, Pin& pin);
  static std::vector<Stub> candidates(board::facade::BasicBoard& board, const settings::RouterSettings* settings,
                                      Pin& pin, const std::vector<Pin*>& partPins,
                                      const std::map<int, int>& pinsOfNet, double cx, double cy, int allowance);
  static std::optional<Stub> outward(board::facade::BasicBoard& board, const settings::RouterSettings* settings,
                                     Pin& pin, const std::vector<Pin*>& partPins, const std::map<int, int>& pinsOfNet,
                                     double cx, double cy, int allowance, std::optional<Stub>& inwardHolder);
  static std::optional<Stub> diagonalOutward(board::facade::BasicBoard& board, Pin& pin,
                                             const geometry::planar::TileShape& shape, const IntPointPtr& centre,
                                             int half, int classHalf, int net, int layer, int traceClass, double cx,
                                             double cy, int allowance);
  static bool routerPasses(board::facade::BasicBoard& board, const IntPointPtr& from, const IntPointPtr& to,
                           int layer, int half, int net, int traceClass);
  static bool isTolerancePin(board::facade::BasicBoard& board, Pin& pin);
  static std::string padNumber(const Pin& pin);
  static int widest(board::facade::BasicBoard& board, const IntPointPtr& from, const IntPointPtr& to, int layer,
                    int half, int classHalf, int net, int traceClass, int allowance);
  static double pointSegment(const FloatPoint& p, const FloatPoint& a, const FloatPoint& b);
  static bool cross(const FloatPoint& a, const FloatPoint& b, const FloatPoint& c, const FloatPoint& d);
  static double side(const FloatPoint& p, const FloatPoint& q, const FloatPoint& r);
  static int snapNearJoints(board::facade::RoutingBoard& board, board::model::items::Trace& stub);
};

}  // namespace freerouting::autoroute::pipeline
