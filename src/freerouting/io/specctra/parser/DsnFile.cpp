#include "freerouting/io/specctra/parser/DsnFile.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <typeinfo>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
using board::model::items::ObstacleArea;
using board::model::structure::FixedState;
namespace planar = geometry::planar;

namespace {

bool isPlainObstacleArea(board::model::items::Item* item) { return typeid(*item) == typeid(ObstacleArea); }

bool contains(const planar::IntBox& outer, const planar::IntBox& inner) {
  return outer.ll->x <= inner.ll->x && outer.ll->y <= inner.ll->y && outer.ur->x >= inner.ur->x &&
         outer.ur->y >= inner.ur->y;
}

bool enclosesRoutableSmdPinCenter(ObstacleArea& keepout, board::facade::BasicBoard& routingBoard) {
  int layer = keepout.getLayer();
  planar::IntBoxPtr keepoutBox = keepout.boundingBox();
  for (board::model::items::Pin* pin : routingBoard.getPins()) {
    if (pin->firstLayer() != layer || pin->lastLayer() != layer || pin->netCount() == 0 ||
        pin->hasIgnoredNets()) {
      continue;
    }
    planar::PointPtr center = pin->getCenter();
    if (center != nullptr && keepoutBox->contains(*center) && keepout.getArea()->contains(*center)) {
      return true;
    }
  }
  return false;
}

bool isInsideThroughHolePad(ObstacleArea& keepout, board::facade::BasicBoard& routingBoard) {
  int layer = keepout.getLayer();
  std::vector<planar::FloatPoint> corners = keepout.getArea()->cornerApproxArr();
  if (corners.empty()) {
    return false;
  }
  for (board::model::items::Pin* pin : routingBoard.getPins()) {
    if (pin->firstLayer() == pin->lastLayer() || !pin->isOnLayer(layer)) {
      continue;
    }
    planar::ShapePtr padShape = pin->getShape(layer - pin->firstLayer());
    if (padShape == nullptr || !contains(*padShape->boundingBox(), *keepout.boundingBox())) {
      continue;
    }
    bool inside = true;
    for (const planar::FloatPoint& corner : corners) {
      if (!padShape->contains(corner)) {
        inside = false;
        break;
      }
    }
    if (inside) {
      return true;
    }
  }
  return false;
}

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

std::string tokenText(const Token& token) {
  if (token.isNull()) return "null";
  if (token.isKeyword()) return token.keyword()->getName();
  if (token.isString()) return token.string();
  if (token.isInteger()) return std::to_string(token.integer());
  if (token.isDecimal()) return token.decimalText();
  return std::to_string(token.doubleValue());
}

}  // namespace

int DsnFile::convertPlatedSlotKeepouts(board::facade::BasicBoard* routingBoard) {
  if (routingBoard == nullptr) {
    return 0;
  }
  std::vector<ObstacleArea*> slotKeepouts;
  for (board::model::items::Item* item : routingBoard->getItems()) {
    if (isPlainObstacleArea(item) && item->getComponentId() <= 0 &&
        isInsideThroughHolePad(static_cast<ObstacleArea&>(*item), *routingBoard)) {
      slotKeepouts.push_back(static_cast<ObstacleArea*>(item));
    }
  }
  for (ObstacleArea* keepout : slotKeepouts) {
    FixedState fixedState = keepout->getFixedState();
    keepout->setFixedState(FixedState::UNFIXED);
    planar::AreaPtr area = keepout->getArea();
    int layer = keepout->getLayer();
    int clearanceClass = keepout->clearanceClassIndex();
    routingBoard->removeItem(*keepout);
    routingBoard->insertViaObstacle(area, layer, clearanceClass, fixedState);
  }
  if (!slotKeepouts.empty()) {
    logger::info("Converted " + std::to_string(slotKeepouts.size()) +
                 " keepout(s) inside through-hole pads (plated slots) into via keepouts.");
  }
  return static_cast<int>(slotKeepouts.size());
}

int DsnFile::removePinEnclosingKeepouts(board::facade::BasicBoard* routingBoard) {
  if (routingBoard == nullptr) {
    return 0;
  }
  std::vector<ObstacleArea*> pinBlockingKeepouts;
  for (board::model::items::Item* item : routingBoard->getItems()) {
    if (isPlainObstacleArea(item) && item->getComponentId() <= 0) {
      auto& area = static_cast<ObstacleArea&>(*item);
      if (area.name.empty() && enclosesRoutableSmdPinCenter(area, *routingBoard)) {
        pinBlockingKeepouts.push_back(&area);
      }
    }
  }
  for (ObstacleArea* keepout : pinBlockingKeepouts) {
    keepout->setFixedState(FixedState::UNFIXED);
    routingBoard->removeItem(*keepout);
  }
  if (!pinBlockingKeepouts.empty()) {
    logger::warn("Removed " + std::to_string(pinBlockingKeepouts.size()) +
                 " board keepout(s) enclosing routable SMD pin center(s) (likely KiCad copper-pour-only "
                 "keepout exported as generic keepout).");
  }
  return static_cast<int>(pinBlockingKeepouts.size());
}

bool DsnFile::adjustPlaneAutorouteSettings(board::facade::BasicBoard* routingBoard) {
  if (routingBoard == nullptr) {
    return false;
  }
  const auto& boardLayerStructure = *routingBoard->layerStructure;
  if (boardLayerStructure.layers.empty()) {
    return false;
  }
  for (const auto& currentLayer : boardLayerStructure.layers) {
    if (!currentLayer.isSignal) {
      return false;
    }
  }
  std::vector<bool> changedLayerArr(boardLayerStructure.layers.size(), false);
  std::vector<board::model::items::ConductionArea*> conductionAreaList = routingBoard->getConductionAreas();
  bool nothingChanged = true;
  board::model::structure::BoardOutline* boardOutline = routingBoard->getOutline();
  double boardArea = 0;
  if (boardOutline != nullptr) {
    for (int i = 0; i < boardOutline->shapeCount(); i++) {
      for (const planar::TileShapePtr& currentPiece : boardOutline->getShape(i)->splitToConvex()) {
        boardArea += currentPiece->area();
      }
    }
  }
  if (boardArea <= 0) {
    return false;
  }
  for (board::model::items::ConductionArea* currentConductionArea : conductionAreaList) {
    int layerIndex = currentConductionArea->getLayer();
    if (layerIndex < 0 || layerIndex >= static_cast<int>(boardLayerStructure.layers.size())) {
      continue;
    }
    if (!boardLayerStructure.layers[layerIndex].isSignal) {
      continue;
    }
    std::vector<planar::TileShapePtr> convexPieces = currentConductionArea->getArea()->splitToConvex();
    double currentArea = 0;
    for (const planar::TileShapePtr& currentPiece : convexPieces) {
      currentArea += currentPiece->area();
    }
    if (currentArea < 0.3 * boardArea) {
      continue;
    }
    for (int i = 0; i < currentConductionArea->netCount(); i++) {
      rules::Net* currentNet = routingBoard->rules->nets.get(currentConductionArea->getNetNumber(i));
      if (currentNet != nullptr) {
        currentNet->setContainsPlane(true);
        nothingChanged = false;
      }
    }
    changedLayerArr[layerIndex] = true;
    if (static_cast<int>(currentConductionArea->getFixedState()) < static_cast<int>(FixedState::USER_FIXED)) {
      currentConductionArea->setFixedState(FixedState::USER_FIXED);
    }
  }
  for (std::size_t i = 0; i < changedLayerArr.size(); i++) {
    if (changedLayerArr[i]) {
      logger::info("Layer '" + boardLayerStructure.layers[i].name +
                   "' contains a power plane / large copper pour covering >=30% of the board; associated "
                   "net(s) configured for plane routing.");
    }
  }
  return !nothingChanged;
}

bool DsnFile::readOnOffScope(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  bool result = false;
  if (nextToken.is(Keyword::ON)) {
    result = true;
  } else if (!nextToken.is(Keyword::OFF)) {
    logger::warn("DsnFile.read_boolean: Keyword.OFF expected" + at(scanner));
  }
  ScopeKeyword::skipScope(scanner);
  return result;
}

int DsnFile::readIntegerScope(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  if (!nextToken.isInteger()) {
    logger::warn("DsnFile.read_integer_scope: number expected" + at(scanner));
    return 0;
  }
  int value = nextToken.integer();
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("DsnFile.read_integer_scope: closing bracket expected" + at(scanner));
    return 0;
  }
  return value;
}

double DsnFile::readFloatScope(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  double value = 0;
  if (!tokenToDoubleOrInteger(nextToken, value)) {
    logger::warn("DsnFile.read_float_scope: number expected" + at(scanner));
    return 0;
  }
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("DsnFile.read_float_scope: closing bracket expected" + at(scanner));
    return 0;
  }
  return value;
}

std::string DsnFile::readStringScope(IJFlexScanner& scanner) {
  std::string result = scanner.nextString(true);
  Token nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    // Java prints the token object itself (Keyword has no toString).
    logger::warn("DsnFile.read_string_scope: closing bracket expected at '" + scanner.getScopeIdentifier() +
                 "', got: " + tokenText(nextToken));
    while (!nextToken.isNull() && !nextToken.is(Keyword::CLOSED_BRACKET)) {
      nextToken = scanner.nextToken();
    }
  }
  return result;
}

std::optional<std::vector<std::string>> DsnFile::readStringListScope(IJFlexScanner& scanner) {
  std::vector<std::string> result = scanner.nextStringList();
  if (!scanner.nextClosingBracket()) {
    return std::nullopt;
  }
  return result;
}

}  // namespace freerouting::io::specctra::parser
