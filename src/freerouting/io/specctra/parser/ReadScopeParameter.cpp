#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/datastructures/IdGenerator.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/DefaultItemClearanceClasses.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>

namespace freerouting::io::specctra::parser {

BoardHandling::BoardHandling() = default;
BoardHandling::~BoardHandling() = default;

void BoardHandling::createBoard(
    geometry::planar::IntBoxPtr boundingBox,
    std::shared_ptr<const board::model::structure::LayerStructure> layerStructure,
    const std::vector<geometry::planar::PolylineShapePtr>& outlineShapes,
    const std::optional<std::string>& outlineClearanceClassName, std::unique_ptr<rules::BoardRules> rules,
    std::unique_ptr<board::state::Communication> boardCommunication) {
  int outlineClearanceNo = 0;
  if (rules != nullptr) {
    if (outlineClearanceClassName) {
      outlineClearanceNo = std::max(0, rules->clearanceMatrix.getNo(*outlineClearanceClassName));
    } else {
      outlineClearanceNo = rules->getDefaultNetClass()->defaultItemClearanceClasses.get(
          rules::DefaultItemClearanceClasses::ItemClass::AREA);
    }
  }
  board_ = std::make_unique<board::facade::RoutingBoard>(std::move(boundingBox), std::move(layerStructure),
                                                         outlineShapes, outlineClearanceNo, std::move(rules),
                                                         std::move(boardCommunication));
}

std::unique_ptr<board::facade::RoutingBoard> BoardHandling::releaseBoard() { return std::move(board_); }

ReadScopeParameter::ReadScopeParameter(IJFlexScanner& scanner,
                                       std::unique_ptr<board::state::BoardObservers> observers,
                                       std::unique_ptr<datastructures::IdGenerator> idGenerator,
                                       bool canonicalPlacementOrder)
    : scanner(scanner),
      observers(std::move(observers)),
      idGenerator(std::move(idGenerator)),
      canonicalPlacementOrder(canonicalPlacementOrder) {}

ReadScopeParameter::~ReadScopeParameter() = default;

board::facade::BasicBoard* ReadScopeParameter::getBoard() const { return boardHandling.getRoutingBoard(); }

}  // namespace freerouting::io::specctra::parser
