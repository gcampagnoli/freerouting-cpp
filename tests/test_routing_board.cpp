// Smoke tests for RoutingBoard: obstacle checks, pull tight and forced (shoving) trace insertion.
#include <boost/test/unit_test.hpp>

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/structure/Layer.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/Net.hpp"

#include <climits>

using namespace freerouting;
using namespace freerouting::geometry::planar;
using board::facade::RoutingBoard;
using board::model::structure::FixedState;
using board::model::structure::Layer;
using board::model::structure::LayerStructure;

namespace {

std::unique_ptr<RoutingBoard> makeRoutingBoard() {
  auto layers = std::make_shared<const LayerStructure>(
      std::vector<Layer>{Layer("Top", true), Layer("Bottom", true)});
  IntBoxPtr box = IntBox::make(-10000, -10000, 10000, 10000);
  auto rules = std::make_unique<rules::BoardRules>(
      layers, rules::ClearanceMatrix::getDefaultInstance(layers, 10));
  auto board = std::make_unique<RoutingBoard>(box, layers, std::vector<PolylineShapePtr>{box}, 1,
                                              std::move(rules),
                                              std::make_unique<board::state::Communication>());
  board->library->padstacks = std::make_unique<core::library::Padstacks>(layers);
  board->rules->nets.add("N1", 1, false);
  board->rules->nets.add("N2", 1, false);
  return board;
}

std::vector<PointPtr> points(std::initializer_list<std::pair<int, int>> coords) {
  std::vector<PointPtr> result;
  for (auto [x, y] : coords) result.push_back(IntPoint::make(x, y));
  return result;
}

}  // namespace

BOOST_AUTO_TEST_SUITE(routing_board)

BOOST_AUTO_TEST_CASE(is_a_routing_board) {
  auto board = makeRoutingBoard();
  BOOST_CHECK(board->asRoutingBoard() == board.get());
  BOOST_CHECK(board->normalizeClipShape(0) == nullptr);
  board->startMarkingChangedArea();
  BOOST_CHECK(board->changedArea != nullptr);
}

BOOST_AUTO_TEST_CASE(check_trace_segment_stops_before_obstacle) {
  auto board = makeRoutingBoard();
  board->insertTrace(points({{1000, -2000}, {1000, 2000}}), 0, 50, {2}, 1, FixedState::UNFIXED);
  double okLength = board->checkTraceSegment(IntPoint::make(0, 0), IntPoint::make(2000, 0), 0, {1},
                                             50, 1, false);
  BOOST_CHECK_GT(okLength, 0.0);
  BOOST_CHECK_LT(okLength, 1000.0);
  double freeLength = board->checkTraceSegment(IntPoint::make(0, 0), IntPoint::make(0, 900), 0,
                                               {1}, 50, 1, false);
  BOOST_CHECK_EQUAL(freeLength, static_cast<double>(INT_MAX));
}

BOOST_AUTO_TEST_CASE(pull_tight_shortens_a_detour) {
  auto board = makeRoutingBoard();
  board->insertTrace(points({{0, 0}, {1000, 1000}, {2000, 0}}), 0, 50, {1}, 1,
                     FixedState::UNFIXED);
  auto traces = board->getTraces();
  BOOST_REQUIRE_EQUAL(traces.size(), 1u);
  double before = traces[0]->getLength();
  auto* trace = dynamic_cast<board::model::trace::PolylineTrace*>(traces[0]);
  BOOST_REQUIRE(trace != nullptr);
  trace->pullTight(true, 1, nullptr);
  traces = board->getTraces();
  BOOST_REQUIRE_EQUAL(traces.size(), 1u);
  BOOST_CHECK_LT(traces[0]->getLength(), before);
}

BOOST_AUTO_TEST_CASE(forced_trace_shoves_other_net) {
  auto board = makeRoutingBoard();
  board->insertTrace(points({{-3000, 100}, {5000, 100}}), 0, 50, {2}, 1, FixedState::UNFIXED);
  PointPtr result = board->insertForcedTraceSegment(
      IntPoint::make(0, 0), IntPoint::make(2000, 0), 50, 0, {1}, 1, 5, 5, 5, INT_MAX, 1, true,
      nullptr);
  BOOST_REQUIRE(result != nullptr);
  BOOST_CHECK(result->equals(*IntPoint::make(2000, 0)));
  // The net 1 trace is in place and no net 2 trace overlaps it any more.
  bool foundNet1 = false;
  for (auto* trace : board->getTraces()) {
    if (trace->containsNet(1)) foundNet1 = true;
  }
  BOOST_CHECK(foundNet1);
  for (auto* trace : board->getTraces()) {
    if (!trace->containsNet(2)) continue;
    for (int i = 0; i < trace->tileShapeCount(); i++) {
      auto overlaps = board->overlappingItemsWithClearance(*trace->getTileShape(i), 0, {2}, 1);
      for (auto* item : overlaps) BOOST_CHECK(!item->containsNet(1));
    }
  }
}

BOOST_AUTO_TEST_SUITE_END()
