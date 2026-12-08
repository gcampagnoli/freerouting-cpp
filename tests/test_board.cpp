// Smoke tests for the board package: insertion, trace normalization and contacts.
#include <boost/test/unit_test.hpp>

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Layer.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/Net.hpp"

using namespace freerouting;
using namespace freerouting::geometry::planar;
using board::facade::BasicBoard;
using board::model::structure::FixedState;
using board::model::structure::Layer;
using board::model::structure::LayerStructure;

namespace {

std::unique_ptr<BasicBoard> makeBoard() {
  auto layers = std::make_shared<const LayerStructure>(
      std::vector<Layer>{Layer("Top", true), Layer("Bottom", true)});
  IntBoxPtr box = IntBox::make(-10000, -10000, 10000, 10000);
  auto rules = std::make_unique<rules::BoardRules>(
      layers, rules::ClearanceMatrix::getDefaultInstance(layers, 10));
  auto board = std::make_unique<BasicBoard>(box, layers, std::vector<PolylineShapePtr>{box}, 1,
                                            std::move(rules),
                                            std::make_unique<board::state::Communication>());
  board->library->padstacks = std::make_unique<core::library::Padstacks>(layers);
  board->rules->nets.add("N1", 1, false);
  return board;
}

std::vector<PointPtr> points(std::initializer_list<std::pair<int, int>> coords) {
  std::vector<PointPtr> result;
  for (auto [x, y] : coords) result.push_back(IntPoint::make(x, y));
  return result;
}

}  // namespace

BOOST_AUTO_TEST_SUITE(board_basic)

BOOST_AUTO_TEST_CASE(collinear_traces_are_combined) {
  auto board = makeBoard();
  board->insertTrace(points({{0, 0}, {1000, 0}}), 0, 50, {1}, 1, FixedState::UNFIXED);
  board->insertTrace(points({{1000, 0}, {2000, 0}}), 0, 50, {1}, 1, FixedState::UNFIXED);
  auto traces = board->getTraces();
  BOOST_REQUIRE_EQUAL(traces.size(), 1u);
  BOOST_CHECK_CLOSE(traces[0]->getLength(), 2000.0, 1e-9);
  BOOST_CHECK(traces[0]->firstCorner()->equals(*IntPoint::make(0, 0)) ||
              traces[0]->lastCorner()->equals(*IntPoint::make(0, 0)));
}

BOOST_AUTO_TEST_CASE(via_at_trace_end_is_a_contact) {
  auto board = makeBoard();
  auto* padstack = board->library->padstacks->add(IntBox::make(-100, -100, 100, 100), 0, 1);
  board->insertTrace(points({{0, 0}, {2000, 0}}), 0, 50, {1}, 1, FixedState::UNFIXED);
  auto* via = board->insertVia(padstack, IntPoint::make(2000, 0), {1}, 1, FixedState::UNFIXED, false);
  BOOST_REQUIRE(via != nullptr);
  auto traces = board->getTraces();
  BOOST_REQUIRE_EQUAL(traces.size(), 1u);
  auto* trace = traces[0];
  BOOST_CHECK_EQUAL(via->firstLayer(), 0);
  BOOST_CHECK_EQUAL(via->lastLayer(), 1);
  BOOST_CHECK_EQUAL(trace->getNormalContacts().count(via), 1u);
  BOOST_CHECK_EQUAL(via->getNormalContacts().count(trace), 1u);
  // One end connected to the via, the other open: still a tail.
  BOOST_CHECK(trace->isTail());
  // The via sees only one contact layer range: a tail as well.
  BOOST_CHECK(via->isTail());
}

BOOST_AUTO_TEST_CASE(other_net_trace_is_obstacle) {
  auto board = makeBoard();
  board->rules->nets.add("N2", 1, false);
  board->insertTrace(points({{0, 0}, {1000, 0}}), 0, 50, {1}, 1, FixedState::UNFIXED);
  board->insertTrace(points({{0, 500}, {1000, 500}}), 0, 50, {2}, 1, FixedState::UNFIXED);
  auto traces = board->getTraces();
  BOOST_REQUIRE_EQUAL(traces.size(), 2u);
  BOOST_CHECK(traces[0]->isObstacle(*traces[1]));
  BOOST_CHECK(traces[0]->getNormalContacts().empty());
}

BOOST_AUTO_TEST_SUITE_END()
