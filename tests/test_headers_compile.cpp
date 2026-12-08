// Compile check for header-only parts of the board package that are not yet used by a .cpp.
#include <boost/test/unit_test.hpp>

#include "freerouting/board/actions/ItemIdGenerator.hpp"
#include "freerouting/board/actions/ItemSearchTreesInfo.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/model/items/BoardItemType.hpp"
#include "freerouting/board/model/items/PadPlaneConnection.hpp"
#include "freerouting/board/searchtree/SearchTreeObject.hpp"
#include "freerouting/board/state/ChangedArea.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/DifferentialPairDetector.hpp"

using namespace freerouting;

BOOST_AUTO_TEST_CASE(board_state_basics) {
  board::state::Communication comm;
  BOOST_TEST(comm.idGenerator->newId() == 1);
  BOOST_TEST(comm.idGenerator->newId() == 2);
  BOOST_TEST(!comm.hostCadIsKiCad());

  board::state::ChangedArea area(2);
  area.join(geometry::planar::FloatPoint(1.5, 2.5), 0);
  area.join(geometry::planar::FloatPoint(10, 20), 1);
  auto box = area.surroundingBox();
  BOOST_TEST(box->ll->x == 1);
  BOOST_TEST(box->ur->y == 20);
}

BOOST_AUTO_TEST_CASE(rules_basics) {
  using board::model::structure::Layer;
  using board::model::structure::LayerStructure;
  auto layers = std::make_shared<const LayerStructure>(
      std::vector<Layer>{Layer("F.Cu", true), Layer("B.Cu", true)});
  rules::BoardRules boardRules(layers, rules::ClearanceMatrix::getDefaultInstance(layers, 201));
  BOOST_TEST(boardRules.clearanceMatrix.getValue(1, 1, 0, false) == 202);  // rounded up to even
  BOOST_TEST(boardRules.clearanceMatrix.getValue(1, 1, 0, true) == 218);
  BOOST_TEST(boardRules.getDefaultNetClass()->getName() == "default");

  rules::Net* p = boardRules.nets.add("USB_D+", 1, false);
  rules::Net* n = boardRules.nets.add("USB_D-", 1, false);
  boardRules.nets.add("GND", 1, false);
  boardRules.nets.add("CLK_P", 1, false);
  boardRules.nets.add("CLK_N", 1, false);
  auto pairs = rules::DifferentialPairDetector::detectAndRegister(boardRules);
  BOOST_REQUIRE(pairs.size() == 2u);
  BOOST_TEST(pairs[0].baseName() == "USB");
  BOOST_TEST(pairs[0].positiveNet() == p);
  BOOST_TEST(pairs[0].negativeNet() == n);
  BOOST_TEST(pairs[1].baseName() == "CLK");
  BOOST_TEST(boardRules.differentialPairs.findForNet(n)->baseName() == "USB");
  BOOST_TEST(rules::DifferentialPairDetector::isExcludedNet("3V3"));
  BOOST_TEST(rules::DifferentialPairDetector::isExcludedNet("/power/+5V"));
  BOOST_TEST(!rules::DifferentialPairDetector::isExcludedNet("DATA0"));
}

BOOST_AUTO_TEST_CASE(library_basics) {
  using board::model::structure::Layer;
  using board::model::structure::LayerStructure;
  auto layers = std::make_shared<const LayerStructure>(
      std::vector<Layer>{Layer("F.Cu", true), Layer("B.Cu", true)});
  core::library::Padstacks padstacks(layers);
  auto* ps = padstacks.add(geometry::planar::IntBox::make(-500, -500, 500, 500), 0, 1);
  BOOST_TEST(ps->name == "padstack#1");
  BOOST_TEST(ps->fromLayer() == 0);
  BOOST_TEST(ps->toLayer() == 1);
  BOOST_TEST(ps->getDrillRadius() == 225.0);  // 0.45 * smallest radius
  auto* named = padstacks.add("Round_1.6:0.8_mm", {ps->getShape(0), ps->getShape(1)}, true, false);
  // outer "1.6", drill "0.8" -> 500 * 0.8 / 1.6
  BOOST_TEST(named->getDrillRadius() == 250.0);
  BOOST_TEST(padstacks.get("ROUND_1.6:0.8_MM") == named);
}
