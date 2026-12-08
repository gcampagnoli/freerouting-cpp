#include "freerouting/io/specctra/parser/Wiring.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polygon.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/Net.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/io/specctra/parser/Circle.hpp"
#include "freerouting/io/specctra/parser/Path.hpp"
#include "freerouting/io/specctra/parser/Polygon.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/DefaultItemClearanceClasses.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <exception>
#include <regex>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
using board::facade::BasicBoard;
using board::facade::RoutingBoard;
using board::model::items::DrillItem;
using board::model::items::Item;
using board::model::items::Trace;
using board::model::structure::FixedState;
using ItemClass = rules::DefaultItemClearanceClasses::ItemClass;
namespace planar = geometry::planar;
namespace library = core::library;

namespace {

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

std::string removeNumberSuffixes(const std::string& name) {
  static const std::regex pattern(R"(\.\d+)");
  return std::regex_replace(name, pattern, "");
}

std::vector<rules::Net*> getSubnets(const std::optional<Net::Id>& netId, rules::BoardRules& rules) {
  std::vector<rules::Net*> foundNets;
  if (netId) {
    if (netId->subnetNumber > 0) {
      rules::Net* foundNet = rules.nets.get(netId->name, netId->subnetNumber);
      if (foundNet != nullptr) {
        foundNets.push_back(foundNet);
      }
    } else {
      foundNets = rules.nets.get(netId->name);
    }
  }
  return foundNets;
}

bool viaExists(const planar::IntPointPtr& location, const library::Padstack* padstack,
               const std::vector<int>& netNumbers, BasicBoard& board) {
  board::actions::ItemSelectionFilter filter{board::actions::ItemSelectionFilter::SelectableChoices::VIAS};
  int fromLayer = padstack->fromLayer();
  int toLayer = padstack->toLayer();
  for (Item* currentItem : board.pickItems(location, padstack->fromLayer(), &filter)) {
    auto* currentVia = static_cast<board::model::items::Via*>(currentItem);
    if (currentVia->netsEqual(netNumbers) && currentVia->getCenter()->equals(*location) &&
        currentVia->firstLayer() == fromLayer && currentVia->lastLayer() == toLayer) {
      return true;
    }
  }
  return false;
}

std::optional<Net::Id> readNetId(IJFlexScanner& scanner) {
  int subnetNumber = 0;
  const std::string netName = scanner.nextString();
  scanner.setScopeIdentifier(netName);
  Token nextToken = scanner.nextToken();
  if (nextToken.isInteger()) {
    subnetNumber = nextToken.integer();
    nextToken = scanner.nextToken();
  }
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Wiring.read_net_id: closing bracket expected" + at(scanner));
  }
  return Net::Id(netName, subnetNumber);
}

DrillItem* enclosingPad(BasicBoard& board, Trace& wire, const planar::PointPtr& end) {
  for (Item* item : board.pickItems(end, wire.getLayer(), nullptr)) {
    auto* pad = dynamic_cast<DrillItem*>(item);
    if (pad != nullptr && pad->sharesNet(wire) && pad->containsCopper(end, wire.getLayer())) {
      return pad;
    }
  }
  return nullptr;
}

bool isConnected(Trace& wire, DrillItem* pad) {
  for (int netNo : wire.netNumbers) {
    if (pad->containsNet(netNo) && wire.getConnectedSet(netNo).count(pad) > 0) {
      return true;
    }
  }
  return false;
}

void connectEndToEnclosingPad(BasicBoard& board, Trace& wire, const planar::PointPtr& end) {
  DrillItem* pad = enclosingPad(board, wire, end);
  if (pad == nullptr || pad->getCenter()->equals(*end) || isConnected(wire, pad)) {
    return;
  }
  planar::PolylinePtr stub = planar::Polyline::make(end, pad->getCenter());
  int layer = wire.getLayer();
  int halfWidth = wire.getHalfWidth();
  int clearanceClass = wire.clearanceClassIndex();
  if (!board.checkPolylineTrace(stub, layer, halfWidth, wire.netNumbers, clearanceClass)) {
    return;
  }
  board.insertTraceWithoutCleaning(stub, layer, halfWidth, wire.netNumbers, clearanceClass, wire.getFixedState());
}

void connectWireEndsInsidePads(BasicBoard& board) {
  for (Trace* wire : board.getTraces()) {
    connectEndToEnclosingPad(board, *wire, wire->firstCorner());
    connectEndToEnclosingPad(board, *wire, wire->lastCorner());
  }
}

void tryCorrectNet(Item* item) {
  auto* currentTrace = dynamic_cast<Trace*>(item);
  if (currentTrace == nullptr) {
    return;
  }
  board::model::items::ItemSet contacts = currentTrace->getNormalContacts(currentTrace->firstCorner(), true);
  board::model::items::ItemSet endContacts = currentTrace->getNormalContacts(currentTrace->lastCorner(), true);
  contacts.insert(endContacts.begin(), endContacts.end());
  int correctedNetNo = 0;
  for (Item* currentContact : contacts) {
    if (currentContact->netCount() == 1) {
      correctedNetNo = currentContact->getNetNumber(0);
      break;
    }
  }
  if (correctedNetNo != 0) {
    item->assignNetNo(correctedNetNo);
  }
}

Item* readWireScope(ReadScopeParameter& scopeParameter) {
  IJFlexScanner& scanner = scopeParameter.scanner;
  const LayerStructure* layerStructure = scopeParameter.layerStructure.get();
  std::optional<Net::Id> netId;
  std::optional<std::string> clearanceClassName;
  FixedState fixed = FixedState::UNFIXED;
  std::shared_ptr<const Path> path;
  ShapePtr borderShape;
  std::list<ShapePtr> holeList;
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Wiring.read_wire_scope: unexpected end of file" + at(scanner));
      return nullptr;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::POLYGON_PATH)) {
        path = Shape::readPolygonPathScope(scanner, layerStructure);
      } else if (nextToken.is(Keyword::POLYLINE_PATH)) {
        path = Shape::readPolylinePathScope(scanner, layerStructure);
      } else if (nextToken.is(Keyword::RECTANGLE)) {
        borderShape = Shape::readRectangleScope(scanner, layerStructure);
      } else if (nextToken.is(Keyword::POLYGON)) {
        borderShape = Shape::readPolygonScope(scanner, layerStructure);
      } else if (nextToken.is(Keyword::CIRCLE)) {
        borderShape = Shape::readCircleScope(scanner, layerStructure);
      } else if (nextToken.is(Keyword::WINDOW)) {
        ShapePtr holeShape = Shape::readScope(scanner, layerStructure);
        holeList.push_back(holeShape);
        nextToken = scanner.nextToken();
        if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
          logger::warn("Wiring.read_wire_scope: closing bracket expected" + at(scanner));
          return nullptr;
        }
      } else if (nextToken.is(Keyword::NET)) {
        netId = readNetId(scanner);
      } else if (nextToken.is(Keyword::CLEARANCE_CLASS)) {
        clearanceClassName = DsnFile::readStringScope(scanner);
      } else if (nextToken.is(Keyword::TYPE)) {
        fixed = Wiring::calcFixed(scanner);
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  if (path == nullptr && borderShape == nullptr) {
    std::string msg = "Wiring: wire has no shape" + at(scanner);
    logger::warn(msg);
    scopeParameter.warnings.push_back(msg);
    return nullptr;
  }
  RoutingBoard& board = *scopeParameter.boardHandling.getRoutingBoard();
  if (!scopeParameter.coordinateTransform) throwJavaNullPointer("Wiring.read_wire_scope: coordinate transform");
  const CoordinateTransform& transform = *scopeParameter.coordinateTransform;
  rules::NetClass* netClass = board.rules->getDefaultNetClass();
  std::vector<int> netNumbers;
  for (rules::Net* currentNet : getSubnets(netId, *board.rules)) {
    netNumbers.push_back(currentNet->netNumber);
    netClass = currentNet->getNetClass();
  }
  int clearanceClassIndex = -1;
  if (clearanceClassName) {
    clearanceClassIndex = board.rules->clearanceMatrix.getNo(*clearanceClassName);
  }
  int layerIndex;
  int halfWidth;
  if (path != nullptr) {
    layerIndex = path->layer->no;
    halfWidth = static_cast<int>(javaRound(transform.dsnToBoard(path->width / 2)));
  } else {
    layerIndex = borderShape->layer->no;
    halfWidth = 0;
  }
  if (layerIndex < 0 || layerIndex >= board.getLayerCount()) {
    std::string layerName = path != nullptr ? path->layer->name : borderShape->layer->name;
    std::string msg = "Wiring: wire ignored — unknown layer '" + layerName + "'" + at(scanner);
    logger::warn(msg);
    scopeParameter.warnings.push_back(msg);
    return nullptr;
  }
  const planar::IntBoxPtr& boundingBox = board.getBoundingBox();
  Item* result = nullptr;
  if (borderShape != nullptr) {
    if (clearanceClassIndex < 0) {
      clearanceClassIndex = netClass->defaultItemClearanceClasses.get(ItemClass::AREA);
    }
    std::list<ShapePtr> area;
    area.push_back(borderShape);
    area.insert(area.end(), holeList.begin(), holeList.end());
    planar::AreaPtr conductionArea = Shape::transformAreaToBoard(area, transform);
    result = board.insertConductionArea(conductionArea, layerIndex, netNumbers, clearanceClassIndex, false, fixed);
  } else if (dynamic_cast<const PolygonPath*>(path.get()) != nullptr) {
    if (clearanceClassIndex < 0) {
      clearanceClassIndex = netClass->defaultItemClearanceClasses.get(ItemClass::TRACE);
    }
    std::vector<planar::PointPtr> corners(path->coordinateArr.size() / 2);
    for (std::size_t i = 0; i < corners.size(); i++) {
      double currentPoint[2] = {path->coordinateArr[2 * i], path->coordinateArr[2 * i + 1]};
      planar::FloatPoint currentCorner = transform.dsnToBoard(currentPoint);
      if (!boundingBox->contains(currentCorner)) {
        std::string msg = "Wiring: wire corner (" + std::to_string(javaDoubleToInt(currentPoint[0])) + "," +
                          std::to_string(javaDoubleToInt(currentPoint[1])) + ") is outside board bounds" +
                          at(scanner);
        logger::warn(msg);
        scopeParameter.warnings.push_back(msg);
        return nullptr;
      }
      corners[i] = currentCorner.round();
    }
    planar::Polygon polygon(corners);
    std::vector<planar::PointPtr> polygonCorners = polygon.cornerArray();
    bool hasDistinctCorner = false;
    for (std::size_t i = 1; i < polygonCorners.size(); i++) {
      if (!polygonCorners[i]->equals(*polygonCorners[0])) {
        hasDistinctCorner = true;
        break;
      }
    }
    bool isDegenerate = polygonCorners.size() < 2 || !hasDistinctCorner;
    if (!isDegenerate) {
      planar::PolylinePtr tracePolyline = planar::Polyline::make(polygon);
      result = board.insertTraceWithoutCleaning(tracePolyline, layerIndex, halfWidth, netNumbers,
                                                clearanceClassIndex, fixed);
    } else {
      std::string msg = "Wiring: degenerate wire trace skipped (all " + std::to_string(polygonCorners.size()) +
                        " corners are identical — zero-length trace) on layer '" + path->layer->name +
                        "'. This is likely a DSN export issue in your EDA tool.";
      logger::debug(msg);
      scopeParameter.warnings.push_back(msg);
    }
  } else if (dynamic_cast<const PolylinePath*>(path.get()) != nullptr) {
    if (clearanceClassIndex < 0) {
      clearanceClassIndex = netClass->defaultItemClearanceClasses.get(ItemClass::TRACE);
    }
    std::vector<planar::LinePtr> lines(path->coordinateArr.size() / 4);
    for (std::size_t i = 0; i < lines.size(); i++) {
      double a[2] = {path->coordinateArr[4 * i], path->coordinateArr[4 * i + 1]};
      double b[2] = {path->coordinateArr[4 * i + 2], path->coordinateArr[4 * i + 3]};
      planar::FloatPoint currentA = transform.dsnToBoard(a);
      planar::FloatPoint currentB = transform.dsnToBoard(b);
      lines[i] = planar::Line::make(currentA.round(), currentB.round());
    }
    planar::PolylinePtr tracePolyline = planar::Polyline::make(lines);
    result =
        board.insertTraceWithoutCleaning(tracePolyline, layerIndex, halfWidth, netNumbers, clearanceClassIndex, fixed);
  } else {
    logger::warn("Wiring.read_wire_scope: unexpected Path subclass" + at(scanner));
    return nullptr;
  }
  if (result != nullptr && result->netCount() == 0) {
    tryCorrectNet(result);
  }
  return result;
}

bool readViaScope(ReadScopeParameter& scopeParameter) {
  IJFlexScanner& scanner = scopeParameter.scanner;
  FixedState fixed = FixedState::UNFIXED;
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Wiring.read_via_scope: padstack name expected" + at(scanner));
    return false;
  }
  const std::string padstackName = nextToken.string();
  scanner.setScopeIdentifier(padstackName);
  double location[2];
  for (int i = 0; i < 2; i++) {
    nextToken = scanner.nextToken();
    if (nextToken.isDouble()) {
      location[i] = nextToken.doubleValue();
    } else if (nextToken.isInteger()) {
      location[i] = nextToken.integer();
    } else {
      logger::warn("Wiring.read_via_scope: number expected" + at(scanner));
      return false;
    }
  }
  std::optional<Net::Id> netId;
  std::optional<std::string> clearanceClassName;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Wiring.read_via_scope: unexpected end of file" + at(scanner));
      return false;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::NET)) {
        netId = readNetId(scanner);
      } else if (nextToken.is(Keyword::CLEARANCE_CLASS)) {
        clearanceClassName = DsnFile::readStringScope(scanner);
      } else if (nextToken.is(Keyword::TYPE)) {
        fixed = Wiring::calcFixed(scanner);
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  RoutingBoard& board = *scopeParameter.boardHandling.getRoutingBoard();
  library::Padstack* currentPadstack = board.library->padstacks->get(padstackName);
  if (currentPadstack == nullptr) {
    currentPadstack = board.library->padstacks->get(removeNumberSuffixes(padstackName));
  }
  if (currentPadstack == nullptr) {
    std::string msg = "Wiring: via padstack '" + padstackName + "' not found" + at(scanner);
    logger::warn(msg);
    scopeParameter.warnings.push_back(msg);
    return false;
  }
  rules::NetClass* netClass = board.rules->getDefaultNetClass();
  std::vector<rules::Net*> foundNets = getSubnets(netId, *board.rules);
  if (netId && foundNets.empty()) {
    std::string msg = "Wiring: via net '" + netId->name + "' not found" + at(scanner);
    logger::warn(msg);
    scopeParameter.warnings.push_back(msg);
  }
  std::vector<int> netNumbers;
  for (rules::Net* currentNet : foundNets) {
    netNumbers.push_back(currentNet->netNumber);
    netClass = currentNet->getNetClass();
  }
  int clearanceClassIndex = -1;
  if (clearanceClassName) {
    clearanceClassIndex = board.rules->clearanceMatrix.getNo(*clearanceClassName);
  }
  if (clearanceClassIndex < 0) {
    clearanceClassIndex = netClass->defaultItemClearanceClasses.get(ItemClass::VIA);
  }
  if (!scopeParameter.coordinateTransform) throwJavaNullPointer("Wiring.read_via_scope: coordinate transform");
  planar::IntPointPtr boardLocation = scopeParameter.coordinateTransform->dsnToBoard(location).round();
  std::string locationText = "(" + std::to_string(boardLocation->x) + ", " + std::to_string(boardLocation->y) + ")";
  if (viaExists(boardLocation, currentPadstack, netNumbers, board)) {
    std::string msg = "Wiring: duplicate via skipped at " + locationText;
    logger::warn(msg);
    scopeParameter.warnings.push_back(msg);
  } else {
    bool attachAllowed = scopeParameter.viaAtSmdAllowed && currentPadstack->attachAllowed;
    board.insertVia(currentPadstack, boardLocation, netNumbers, clearanceClassIndex, fixed, attachAllowed);
    if (currentPadstack->hasAuxiliaryShapes()) {
      std::string msg = "Wiring: Via at " + locationText + " uses non-convex padstack '" + currentPadstack->name +
                        "'. Non-convex geometry on vias is not routable and auxiliary companion tiles are omitted.";
      logger::warn(msg);
      scopeParameter.warnings.push_back(msg);
    }
  }
  return true;
}

}  // namespace

FixedState Wiring::calcFixed(IJFlexScanner& scanner) {
  FixedState result = FixedState::UNFIXED;
  Token nextToken = scanner.nextToken();
  if (nextToken.is(Keyword::SHOVE_FIXED)) {
    result = FixedState::SHOVE_FIXED;
  } else if (nextToken.is(Keyword::FIX)) {
    result = FixedState::INPUT_FIXED;
  } else if (!nextToken.is(Keyword::NORMAL)) {
    result = FixedState::USER_FIXED;
  }
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Wiring.is_fixed: ) expected" + at(scanner));
    return FixedState::UNFIXED;
  }
  return result;
}

bool Wiring::readScope(ReadScopeParameter& scopeParameter) const {
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Wiring.read_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    bool readOk = true;
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(Keyword::WIRE)) {
        readWireScope(scopeParameter);
      } else if (nextToken.is(Keyword::VIA)) {
        readOk = readViaScope(scopeParameter);
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
    if (!readOk) {
      return false;
    }
  }
  RoutingBoard* board = scopeParameter.boardHandling.getRoutingBoard();
  if (board == nullptr) throwJavaNullPointer("Wiring.read_scope: board");
  connectWireEndsInsidePads(*board);
  try {
    board->normalizeAllTraces();
  } catch (const std::exception&) {
    std::string msg = "Wiring: normalization of traces failed";
    logger::debug(msg);
    scopeParameter.warnings.push_back(msg);
  }
  return true;
}

}  // namespace freerouting::io::specctra::parser
