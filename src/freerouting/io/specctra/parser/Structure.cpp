#include "freerouting/io/specctra/parser/Structure.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/structure/Layer.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/datastructures/IdGenerator.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/AutorouteSettings.hpp"
#include "freerouting/io/specctra/parser/Circuit.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/Path.hpp"
#include "freerouting/io/specctra/parser/PlaceControl.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/DefaultItemClearanceClasses.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
using board::model::structure::AngleRestriction;
using board::model::structure::FixedState;
using rules::DefaultItemClearanceClasses;
namespace planar = geometry::planar;

namespace {

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

enum class KeepoutType { keepout, via_keepout, wire_keepout, place_keepout };

struct LayerRule {
  std::string layerName;
  /// nullopt where Java holds a null rule collection.
  std::optional<std::list<RulePtr>> rule;
};

struct BoardConstructionInfo {
  std::list<LayerPtr> layerInfo;
  ShapePtr boundingShape;
  std::list<ShapePtr> outlineShapes;
  std::optional<std::string> outlineClearanceClassName;
  int foundLayerCount = 0;
  std::list<RulePtr> defaultRules;
  std::list<LayerRule> layerDependentRules;
};

std::vector<LayerPtr> toVector(const std::list<LayerPtr>& layers) { return {layers.begin(), layers.end()}; }

/// Java String.split(separator, 2) for a literal separator.
std::vector<std::string> splitFirst(const std::string& s, const std::string& separator) {
  std::size_t pos = separator.empty() ? std::string::npos : s.find(separator);
  if (pos == std::string::npos) {
    return {s};
  }
  return {s.substr(0, pos), s.substr(pos + separator.size())};
}

void addBoundaryShape(BoardConstructionInfo& info, const ShapePtr& shape) {
  if (shape == nullptr) {
    return;
  }
  if (dynamic_cast<const Path*>(shape.get()) != nullptr) {
    info.outlineShapes.push_back(shape);
    return;
  }
  if (shape->layer == Layer::PCB) {
    if (info.boundingShape == nullptr) {
      info.boundingShape = shape;
    } else {
      info.outlineShapes.push_back(shape);
    }
  } else if (shape->layer == Layer::SIGNAL) {
    info.outlineShapes.push_back(shape);
  } else {
    logger::warn("Structure.add_boundary_shape: unexpected layer at boundary");
  }
}

bool readBoundaryScope(IJFlexScanner& scanner, BoardConstructionInfo& info) {
  ShapePtr currentShape = Shape::readScope(scanner, nullptr);
  Token prevToken;
  for (;;) {
    Token nextToken = scanner.nextToken();
    // Java loops forever at end of file here; stop instead.
    if (nextToken.is(Keyword::CLOSED_BRACKET) || nextToken.isNull()) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::CLEARANCE_CLASS)) {
        info.outlineClearanceClassName = DsnFile::readStringScope(scanner);
      } else {
        ShapePtr additionalShape = Shape::readScopeFromKeyword(scanner, nextToken, nullptr);
        addBoundaryShape(info, additionalShape);
      }
    }
    prevToken = nextToken;
  }
  if (currentShape == nullptr) {
    logger::warn("Structure.read_boundary_scope: shape is null" + at(scanner));
    return true;
  }
  addBoundaryShape(info, currentShape);
  return true;
}

std::optional<double> readLayerPropertyScope(IJFlexScanner& scanner) {
  std::optional<double> zMm;
  Token nextToken = scanner.nextToken();
  while (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    if (nextToken.isNull()) {
      return zMm;
    }
    if (nextToken.is(Keyword::OPEN_BRACKET)) {
      Token propToken = scanner.nextToken();
      if (Keyword::matches(propToken, Keyword::Z_MM)) {
        Token valueToken = scanner.nextToken();
        if (valueToken.is(Keyword::CLOSED_BRACKET)) {
          logger::warn("Structure.readLayerPropertyScope: missing z_mm value" + at(scanner));
        } else {
          std::optional<double> parsed = Circuit::parseDouble(valueToken);
          if (parsed && std::isfinite(*parsed)) {
            zMm = parsed;
          } else {
            std::string text = valueToken.isString() ? valueToken.string()
                               : valueToken.isKeyword() ? valueToken.keyword()->getName()
                                                         : (valueToken.isDecimal() ? valueToken.decimalText() : "");
            logger::warn("Structure.readLayerPropertyScope: invalid z_mm value '" + text + "'" + at(scanner));
          }
          if (valueToken.is(Keyword::OPEN_BRACKET)) {
            ScopeKeyword::skipScope(scanner);
          }
          Token closeToken = scanner.nextToken();
          if (!closeToken.is(Keyword::CLOSED_BRACKET)) {
            logger::warn("Structure.readLayerPropertyScope: ) expected" + at(scanner));
            if (closeToken.is(Keyword::OPEN_BRACKET)) {
              ScopeKeyword::skipScope(scanner);
            }
            ScopeKeyword::skipScope(scanner);
          }
        }
      } else if (!propToken.is(Keyword::CLOSED_BRACKET)) {
        ScopeKeyword::skipScope(scanner);
      }
    }
    nextToken = scanner.nextToken();
  }
  return zMm;
}

bool readLayerScope(IJFlexScanner& scanner, BoardConstructionInfo& info) {
  bool layerOk = true;
  bool isSignal = true;
  std::optional<double> zMm;
  std::string layerString = scanner.nextString();
  std::list<std::string> netNames;
  Token nextToken = scanner.nextToken();
  while (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    if (!nextToken.is(Keyword::OPEN_BRACKET)) {
      logger::warn("Structure.read_layer_scope: ( expected" + at(scanner));
      return false;
    }
    nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::TYPE)) {
      nextToken = scanner.nextToken();
      if (nextToken.is(Keyword::POWER)) {
        isSignal = false;
      } else if (!nextToken.is(Keyword::SIGNAL) &&
                 !(nextToken.isString() && nextToken.string() == Keyword::JUMPER->getName())) {
        if (nextToken.isString()) {
          logger::error("Structure.read_layer_scope: the layer '" + layerString + "' has an unknown layer type '" +
                        nextToken.string() + "'");
        } else {
          logger::warn("Structure.read_layer_scope: the layer '" + layerString + "' has an unknown layer type" +
                       at(scanner));
        }
        layerOk = false;
      }
      nextToken = scanner.nextToken();
      if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
        logger::warn("Structure.read_layer_scope: ) expected" + at(scanner));
        return false;
      }
    } else if (nextToken.is(Keyword::RULE)) {
      info.layerDependentRules.push_back(LayerRule{layerString, Rule::readScope(scanner)});
    } else if (nextToken.is(Keyword::USE_NET)) {
      for (;;) {
        scanner.yybegin(SpecctraDsnStreamReader::NAME);
        nextToken = scanner.nextToken();
        // Java loops forever at end of file here; stop instead.
        if (nextToken.is(Keyword::CLOSED_BRACKET) || nextToken.isNull()) {
          break;
        }
        if (nextToken.isString()) {
          netNames.push_back(nextToken.string());
        } else {
          logger::warn("Structure.read_layer_scope: string expected" + at(scanner));
        }
      }
    } else if (Keyword::matches(nextToken, Keyword::PROPERTY)) {
      std::optional<double> parsedZ = readLayerPropertyScope(scanner);
      if (parsedZ) {
        zMm = parsedZ;
      }
    } else {
      ScopeKeyword::skipScope(scanner);
    }
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      // Java would loop forever (or fail) at end of file here.
      return false;
    }
  }
  if (layerOk) {
    info.layerInfo.push_back(std::make_shared<Layer>(layerString, info.foundLayerCount, isSignal, netNames, zMm));
    ++info.foundLayerCount;
  }
  return true;
}

bool readControlScope(ReadScopeParameter& scopeParameter) {
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Structure.read_control_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::VIA_AT_SMD)) {
        scopeParameter.viaAtSmdAllowed = DsnFile::readOnOffScope(scopeParameter.scanner);
      } else {
        ScopeKeyword::skipScope(scopeParameter.scanner);
      }
    }
  }
  return true;
}

void insertMissingPowerPlanes(const std::list<LayerPtr>& layerInfo, NetList& netlist,
                              board::facade::BasicBoard& board, const std::set<std::string>& layersWithWireCopper) {
  std::vector<board::model::items::ConductionArea*> conductionAreas = board.getConductionAreas();
  for (const LayerPtr& currentLayer : layerInfo) {
    if (currentLayer->isSignal || layersWithWireCopper.count(currentLayer->name) > 0) {
      continue;
    }
    bool conductionAreaFound = false;
    for (board::model::items::ConductionArea* currentConductionArea : conductionAreas) {
      if (currentConductionArea->getLayer() == currentLayer->no) {
        conductionAreaFound = true;
        break;
      }
    }
    if (!conductionAreaFound && !currentLayer->netNames.empty()) {
      std::string currentNetName = currentLayer->netNames.front();
      Net::Id currentNetId(currentNetName, 1);
      if (!netlist.contains(currentNetId)) {
        Net* newNet = netlist.addNet(currentNetId);
        if (newNet != nullptr) {
          board.rules->nets.add(newNet->id.name, newNet->id.subnetNumber, true);
        }
      }
      rules::Net* currentNet = board.rules->nets.get(currentNetId.name, currentNetId.subnetNumber);
      if (currentNet == nullptr) {
        logger::warn("Structure.insert_missing_power_planes: net not found at '" + currentNetId.name + "'");
        continue;
      }
      board.insertConductionArea(board.boundingBox, currentLayer->no, {currentNet->netNumber},
                                 rules::BoardRules::clearanceClassNone(), false, FixedState::SYSTEM_FIXED);
    }
  }
}

struct OutlineShape {
  planar::PolylineShapePtr shape;
  planar::IntBoxPtr boundingBox;
  std::vector<planar::TileShapePtr> convexShapes;
  bool isHole = false;

  explicit OutlineShape(planar::PolylineShapePtr s)
      : shape(std::move(s)), boundingBox(shape->boundingBox()), convexShapes(shape->splitToConvex()) {}

  bool containsAllCorners(const OutlineShape& otherShape) const {
    int cornerCount = otherShape.shape->borderLineCount();
    for (int i = 0; i < cornerCount; i++) {
      planar::PointPtr currentCorner = otherShape.shape->corner(i);
      bool isContained = false;
      for (const planar::TileShapePtr& convexShape : convexShapes) {
        if (convexShape->contains(*currentCorner)) {
          isContained = true;
          break;
        }
      }
      if (!isContained) {
        return false;
      }
    }
    return true;
  }
};

std::list<planar::PolylineShapePtr> separateHoles(std::list<planar::PolylineShapePtr>& outlineShapes) {
  std::vector<OutlineShape> shapes;
  shapes.reserve(outlineShapes.size());
  for (const auto& shape : outlineShapes) {
    shapes.emplace_back(shape);
  }
  for (std::size_t i = 0; i < shapes.size(); i++) {
    OutlineShape& currentShape = shapes[i];
    for (std::size_t j = 0; j < shapes.size(); j++) {
      const OutlineShape& otherShape = shapes[j];
      if (i == j || otherShape.isHole) {
        continue;
      }
      if (!otherShape.boundingBox->contains(*currentShape.boundingBox)) {
        continue;
      }
      currentShape.isHole = otherShape.containsAllCorners(currentShape);
    }
  }
  std::list<planar::PolylineShapePtr> holeList;
  for (const OutlineShape& shape : shapes) {
    if (shape.isHole) {
      auto it = std::find(outlineShapes.begin(), outlineShapes.end(), shape.shape);
      if (it != outlineShapes.end()) outlineShapes.erase(it);
      holeList.push_back(shape.shape);
    }
  }
  return holeList;
}

int appendClearanceClass(rules::BoardRules& boardRules, const std::string& name) {
  boardRules.clearanceMatrix.appendClass(name);
  int result = boardRules.clearanceMatrix.getNo(name);
  rules::NetClass* defaultNetClass = boardRules.getDefaultNetClass();
  using ItemClass = DefaultItemClearanceClasses::ItemClass;
  if (name == "via") {
    defaultNetClass->defaultItemClearanceClasses.set(ItemClass::VIA, result);
  } else if (name == "pin") {
    defaultNetClass->defaultItemClearanceClasses.set(ItemClass::PIN, result);
  } else if (name == "smd") {
    defaultNetClass->defaultItemClearanceClasses.set(ItemClass::SMD, result);
  } else if (name == "area") {
    defaultNetClass->defaultItemClearanceClasses.set(ItemClass::AREA, result);
  }
  return result;
}

void createDefaultClearanceClasses(rules::BoardRules& boardRules) {
  appendClearanceClass(boardRules, "via");
  appendClearanceClass(boardRules, "smd");
  appendClearanceClass(boardRules, "pin");
  appendClearanceClass(boardRules, "area");
}

void updateBoardRules(ReadScopeParameter& scopeParameter, BoardConstructionInfo& info,
                      rules::BoardRules& boardRules) {
  const CoordinateTransform& transform = *scopeParameter.coordinateTransform;
  bool smdToTurnGapFound = false;
  for (const RulePtr& currentObject : info.defaultRules) {
    if (const auto* currentRule = dynamic_cast<const Rule::ClearanceRule*>(currentObject.get())) {
      if (Structure::setClearanceRule(*currentRule, -1, transform, boardRules, scopeParameter.stringQuote)) {
        smdToTurnGapFound = true;
      }
    }
  }
  for (const RulePtr& currentObject : info.defaultRules) {
    if (const auto* rule = dynamic_cast<const Rule::WidthRule*>(currentObject.get())) {
      const double wireWidth = rule->value;
      int traceHalfwidth = static_cast<int>(javaRound(transform.dsnToBoard(wireWidth) / 2));
      logger::debug("Set default trace width (all layers): DSN=" + javaDoubleToString(wireWidth) +
                    " â†’ board=" + std::to_string(traceHalfwidth * 2) + " (" +
                    javaDoubleToString(traceHalfwidth * 2 / 40000.0) + " mm)");
      boardRules.setDefaultTraceHalfWidths(traceHalfwidth);
    } else if (const auto* meanderRule = dynamic_cast<const Rule::MeanderRule*>(currentObject.get())) {
      rules::NetMeanderConstraint currentDefault =
          boardRules.getDefaultMeanderConstraint(rules::MeanderPatternType::SINGLE_TRACK);
      rules::NetMeanderConstraint updated = meanderRule->applyTo(&currentDefault, &transform);
      boardRules.setDefaultMeanderConstraint(rules::MeanderPatternType::SINGLE_TRACK, updated);
    }
  }
  for (const LayerRule& layerRule : info.layerDependentRules) {
    int layerIndex = scopeParameter.layerStructure->getNo(layerRule.layerName);
    if (layerIndex < 0) {
      continue;
    }
    if (!layerRule.rule) throwJavaNullPointer("Structure.update_board_rules: layer rule");
    for (const RulePtr& currentObject : *layerRule.rule) {
      if (const auto* rule = dynamic_cast<const Rule::WidthRule*>(currentObject.get())) {
        int traceHalfwidth = static_cast<int>(javaRound(transform.dsnToBoard(rule->value) / 2));
        boardRules.setDefaultTraceHalfWidth(layerIndex, traceHalfwidth);
      } else if (const auto* currentRule = dynamic_cast<const Rule::ClearanceRule*>(currentObject.get())) {
        Structure::setClearanceRule(*currentRule, layerIndex, transform, boardRules, scopeParameter.stringQuote);
      }
    }
  }
  if (!smdToTurnGapFound) {
    boardRules.setPinEdgeToTurnDist(boardRules.getMinTraceHalfWidth());
  }
}

void insertKeepout(board::facade::BasicBoard& board, const planar::AreaPtr& area, int layer,
                   const std::optional<std::string>& clearanceClassName, KeepoutType keepoutType,
                   FixedState fixedState, const std::optional<std::string>& name) {
  int clearanceClassIndex;
  if (!clearanceClassName) {
    clearanceClassIndex = board.rules->getDefaultNetClass()->defaultItemClearanceClasses.get(
        DefaultItemClearanceClasses::ItemClass::AREA);
  } else {
    clearanceClassIndex = board.rules->clearanceMatrix.getNo(*clearanceClassName);
    if (clearanceClassIndex < 0) {
      logger::warn("Keepout.insert_keepout: clearance class not found at '" + *clearanceClassName + "'");
      clearanceClassIndex = rules::BoardRules::clearanceClassNone();
    }
  }
  bool named = name && !name->empty();
  planar::VectorPtr zero = planar::Vector::ZERO();
  if (keepoutType == KeepoutType::via_keepout && named) {
    board.insertViaObstacle(area, layer, zero, 0, false, clearanceClassIndex, 0, *name, fixedState);
  } else if (keepoutType == KeepoutType::via_keepout) {
    board.insertViaObstacle(area, layer, clearanceClassIndex, fixedState);
  } else if (keepoutType == KeepoutType::wire_keepout) {
    board.insertWireObstacle(area, layer, clearanceClassIndex, fixedState);
  } else if (keepoutType == KeepoutType::place_keepout) {
    board.insertComponentObstacle(area, layer, clearanceClassIndex, fixedState);
  } else if (named) {
    board.insertObstacle(area, layer, zero, 0, false, clearanceClassIndex, 0, *name, fixedState);
  } else {
    board.insertObstacle(area, layer, clearanceClassIndex, fixedState);
  }
}

bool insertKeepout(const std::optional<Shape::ReadAreaScopeResult>& area, ReadScopeParameter& scopeParameter,
                   KeepoutType keepoutType, FixedState fixedState) {
  if (!area || area->shapeList.empty()) {
    logger::warn("Structure.insert_keepout: area shapeList is empty or null");
    return true;
  }
  planar::AreaPtr keepoutArea = Shape::transformAreaToBoard(area->shapeList, *scopeParameter.coordinateTransform);
  if (keepoutArea == nullptr || keepoutArea->dimension() < 2) {
    logger::warn("Keepout zone '" + area->areaName.value_or("null") +
                 "' was skipped because its geometry is degenerate (e.g. zero-area polygon). This is likely a "
                 "DSN export issue in your EDA tool. The board will be routed without this keepout constraint.");
    return true;
  }
  board::facade::BasicBoard* board = scopeParameter.boardHandling.getRoutingBoard();
  if (board == nullptr) {
    logger::warn("Structure.insert_keepout: board not initialized");
    return false;
  }
  const LayerPtr currentLayer = area->shapeList.front()->layer;
  if (currentLayer == Layer::SIGNAL) {
    for (int i = 0; i < board->getLayerCount(); i++) {
      if (scopeParameter.layerStructure->layers[i]->isSignal) {
        insertKeepout(*board, keepoutArea, i, area->clearanceClassName, keepoutType, fixedState, area->areaName);
      }
    }
  } else if (currentLayer->no >= 0) {
    insertKeepout(*board, keepoutArea, currentLayer->no, area->clearanceClassName, keepoutType, fixedState,
                  area->areaName);
  } else {
    logger::warn("Structure.insert_keepout: unknown layer name" + at(scopeParameter.scanner));
    return false;
  }
  return true;
}

std::string javaSetToString(const std::vector<std::string>& values) {
  std::string result = "[";
  for (std::size_t i = 0; i < values.size(); i++) {
    if (i > 0) result += ", ";
    result += values[i];
  }
  return result + "]";
}

void promotePowerLayersWithoutPlane(ReadScopeParameter& scopeParameter, BoardConstructionInfo& info) {
  std::set<int> layersWithPlane;
  for (const ReadScopeParameter::PlaneInfo& planeInfo : scopeParameter.planeList) {
    if (!planeInfo.area) throwJavaNullPointer("Structure.promote_power_layers: plane area");
    for (const ShapePtr& planeShape : planeInfo.area->shapeList) {
      if (planeShape == nullptr) throwJavaNullPointer("Structure.promote_power_layers: plane shape");
      layersWithPlane.insert(planeShape->layer->no);
    }
  }
  std::list<LayerPtr> updatedLayers;
  bool changed = false;
  for (const LayerPtr& currentLayer : info.layerInfo) {
    if (currentLayer->isSignal || !currentLayer->netNames.empty() || layersWithPlane.count(currentLayer->no) > 0) {
      updatedLayers.push_back(currentLayer);
      continue;
    }
    const std::vector<std::string>* wireNets = scopeParameter.polygonWireNets(currentLayer->name);
    if (wireNets != nullptr && !wireNets->empty()) {
      logger::info("Layer '" + currentLayer->name +
                   "' is declared as a power layer and its copper is given as wire polygon(s) of net(s) " +
                   javaSetToString(*wireNets) + " in the wiring. It stays a plane layer.");
      updatedLayers.push_back(std::make_shared<Layer>(currentLayer->name, currentLayer->no, false,
                                                      std::list<std::string>(wireNets->begin(), wireNets->end()),
                                                      currentLayer->zMm));
      changed = true;
    } else {
      std::string message = "Layer '" + currentLayer->name +
                            "' is declared as a power layer but no plane is defined for it. It will be treated "
                            "as a signal layer.";
      if (scopeParameter.wiringIsRead) {
        logger::warn(message);
      } else {
        logger::debug(message);
      }
      updatedLayers.push_back(std::make_shared<Layer>(currentLayer->name, currentLayer->no, true,
                                                      currentLayer->netNames, currentLayer->zMm));
      changed = true;
    }
  }
  if (changed) {
    info.layerInfo = std::move(updatedLayers);
  }
}

bool createBoard(ReadScopeParameter& scopeParameter, BoardConstructionInfo& info) {
  int layerCount = static_cast<int>(info.layerInfo.size());
  if (layerCount == 0) {
    logger::warn("Structure.create_board: layers missing in structure scope" + at(scopeParameter.scanner));
    return false;
  }
  promotePowerLayersWithoutPlane(scopeParameter, info);
  if (info.boundingShape == nullptr) {
    if (info.outlineShapes.empty()) {
      logger::warn("Structure.create_board: outline missing" + at(scopeParameter.scanner));
      scopeParameter.boardOutlineOk = false;
      return false;
    }
    auto it = info.outlineShapes.begin();
    RectanglePtr boundingBox = (*it++)->boundingBox();
    for (; it != info.outlineShapes.end(); ++it) {
      RectanglePtr other = (*it)->boundingBox();
      if (boundingBox == nullptr || other == nullptr) throwJavaNullPointer("Structure.create_board: bounding box");
      boundingBox = boundingBox->unionWith(*other);
    }
    info.boundingShape = boundingBox;
  }
  RectanglePtr boundingBox = info.boundingShape->boundingBox();
  if (boundingBox == nullptr) throwJavaNullPointer("Structure.create_board: bounding box");
  std::vector<board::model::structure::Layer> boardLayerArr;
  for (const LayerPtr& currentLayer : info.layerInfo) {
    if (currentLayer->no < 0 || currentLayer->no >= layerCount) {
      logger::warn("Structure.create_board: illegal layer number" + at(scopeParameter.scanner));
      return false;
    }
    boardLayerArr.emplace_back(currentLayer->name, currentLayer->isSignal, currentLayer->zMm);
  }
  auto boardLayerStructure = std::make_shared<const board::model::structure::LayerStructure>(boardLayerArr);
  scopeParameter.layerStructure = std::make_unique<LayerStructure>(toVector(info.layerInfo));
  double scaleFactor = std::max(scopeParameter.resolution, 1);
  double maxCoor = 0;
  for (int i = 0; i < 4; i++) {
    maxCoor = std::max(maxCoor, std::fabs(boundingBox->coor[i] * scaleFactor));
  }
  if (maxCoor == 0) {
    scopeParameter.boardOutlineOk = false;
    return false;
  }
  while (5 * maxCoor >= planar::Limits::CRIT_INT) {
    scaleFactor /= 10.0;
    maxCoor /= 10.0;
  }
  scopeParameter.coordinateTransform.emplace(scaleFactor, 0, 0);
  auto boundsBox = std::dynamic_pointer_cast<const planar::IntBox>(
      boundingBox->transformToBoard(*scopeParameter.coordinateTransform));
  planar::IntBoxPtr bounds = boundsBox->offset(1000);
  std::list<planar::PolylineShapePtr> boardOutlineShapes;
  for (ShapePtr currentShape : info.outlineShapes) {
    if (const auto* currentPath = dynamic_cast<const PolygonPath*>(currentShape.get())) {
      if (currentPath->width != 0) {
        currentShape = std::make_shared<PolygonPath>(currentPath->layer, 0, currentPath->coordinateArr);
      }
    }
    auto currentBoardShape = std::dynamic_pointer_cast<const planar::PolylineShape>(
        currentShape->transformToBoard(*scopeParameter.coordinateTransform));
    if (currentBoardShape == nullptr) {
      // Java: ClassCastException (circle) or NullPointerException (polyline path).
      throw std::runtime_error("Structure.create_board: outline shape is not a polyline shape");
    }
    if (currentBoardShape->dimension() > 0) {
      boardOutlineShapes.push_back(currentBoardShape);
    }
  }
  if (boardOutlineShapes.empty()) {
    auto currentBoardShape = std::dynamic_pointer_cast<const planar::PolylineShape>(
        info.boundingShape->transformToBoard(*scopeParameter.coordinateTransform));
    if (currentBoardShape == nullptr) {
      throw std::runtime_error("Structure.create_board: bounding shape is not a polyline shape");
    }
    boardOutlineShapes.push_back(currentBoardShape);
  }
  const std::list<planar::PolylineShapePtr> holeShapes = separateHoles(boardOutlineShapes);
  rules::ClearanceMatrix clearanceMatrix = rules::ClearanceMatrix::getDefaultInstance(boardLayerStructure, 0);
  auto boardRules = std::make_unique<rules::BoardRules>(boardLayerStructure, std::move(clearanceMatrix));
  board::state::Communication::SpecctraParserInfo specctraParserInfo{
      scopeParameter.stringQuote,
      scopeParameter.hostCad,
      scopeParameter.hostVersion,
      std::vector<std::array<std::string, 2>>(scopeParameter.constants.begin(), scopeParameter.constants.end()),
      scopeParameter.writeResolution,
      scopeParameter.dsnFileGeneratedByHost};
  auto boardCommunication = std::make_unique<board::state::Communication>(
      scopeParameter.unit, scopeParameter.resolution, std::move(specctraParserInfo),
      scopeParameter.coordinateTransform, std::move(scopeParameter.idGenerator),
      std::move(scopeParameter.observers));
  if (boardCommunication->hostIsOldKicad()) {
    logger::warn(
        "Structure.create_board: The DSN file was exported from an old KiCad version that has known "
        "compatibility issues. Please update KiCad to version 6 or newer.");
  }
  std::vector<planar::PolylineShapePtr> outlineShapes(boardOutlineShapes.begin(), boardOutlineShapes.end());
  updateBoardRules(scopeParameter, info, *boardRules);
  boardRules->setTraceAngleRestriction(scopeParameter.snapAngle);
  scopeParameter.boardHandling.createBoard(bounds, boardLayerStructure, outlineShapes,
                                           info.outlineClearanceClassName, std::move(boardRules),
                                           std::move(boardCommunication));
  board::facade::BasicBoard* board = scopeParameter.boardHandling.getRoutingBoard();
  for (const planar::PolylineShapePtr& currentOutlineHole : holeShapes) {
    for (std::size_t i = 0; i < boardLayerStructure->layers.size(); i++) {
      board->insertObstacle(currentOutlineHole, static_cast<int>(i), 0, FixedState::SYSTEM_FIXED);
    }
  }
  return true;
}

}  // namespace

std::optional<std::list<std::string>> Structure::readViaPadstacks(IJFlexScanner& scanner) {
  std::list<std::string> normalVias;
  std::list<std::string> spareVias;
  for (;;) {
    Token nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (nextToken.is(Keyword::OPEN_BRACKET)) {
      nextToken = scanner.nextToken();
      if (nextToken.is(Keyword::SPARE)) {
        std::optional<std::list<std::string>> spare = readViaPadstacks(scanner);
        if (!spare) throwJavaNullPointer("Structure.read_via_padstack: spare vias");
        spareVias = std::move(*spare);
      } else {
        skipScope(scanner);
      }
    } else if (nextToken.isString()) {
      normalVias.push_back(nextToken.string());
    } else {
      logger::warn("Structure.read_via_padstack: String expected" + at(scanner));
      return std::nullopt;
    }
  }
  normalVias.insert(normalVias.end(), spareVias.begin(), spareVias.end());
  return normalVias;
}

std::optional<AngleRestriction> Structure::readSnapAngle(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  AngleRestriction snapAngle;
  if (nextToken.is(Keyword::NINETY_DEGREE)) {
    snapAngle = AngleRestriction::NINETY_DEGREE;
  } else if (nextToken.is(Keyword::FORTYFIVE_DEGREE)) {
    snapAngle = AngleRestriction::FORTYFIVE_DEGREE;
  } else if (nextToken.is(Keyword::NONE)) {
    snapAngle = AngleRestriction::NONE;
  } else {
    logger::warn("Structure.read_snap_angle_scope: unexpected token" + at(scanner));
    return std::nullopt;
  }
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Structure.read_selection_layer_scop: closing bracket expected" + at(scanner));
    return std::nullopt;
  }
  return snapAngle;
}

bool Structure::containsWireClearancePair(const std::list<std::string>& clearancePairs) {
  for (const std::string& currentPair : clearancePairs) {
    if (currentPair.rfind("wire_", 0) == 0 ||
        (currentPair.size() >= 5 && currentPair.compare(currentPair.size() - 5, 5, "_wire") == 0)) {
      return true;
    }
  }
  return false;
}

bool Structure::setClearanceRule(const Rule::ClearanceRule& rule, int layerIndex,
                                 const CoordinateTransform& coordinateTransform, rules::BoardRules& boardRules,
                                 const std::string& stringQuote) {
  bool result = false;
  int currentClearance = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(rule.value)));
  if (rule.clearanceClassPairs.empty()) {
    if (layerIndex < 0) {
      boardRules.clearanceMatrix.setDefaultValue(currentClearance);
      logger::debug("Set DEFAULT clearance (all layers): " + std::to_string(currentClearance) + " (" +
                    javaDoubleToString(currentClearance / 40000.0) + " mm) from DSN value " +
                    javaDoubleToString(rule.value));
    } else {
      boardRules.clearanceMatrix.setDefaultValue(layerIndex, currentClearance);
      logger::debug("Set DEFAULT clearance (layer " + std::to_string(layerIndex) + "): " +
                    std::to_string(currentClearance) + " (" + javaDoubleToString(currentClearance / 40000.0) +
                    " mm) from DSN value " + javaDoubleToString(rule.value));
    }
    return result;
  }
  if (containsWireClearancePair(rule.clearanceClassPairs)) {
    createDefaultClearanceClasses(boardRules);
  }
  for (std::string currentString : rule.clearanceClassPairs) {
    if (javaEqualsIgnoreCase("smd_to_turn_gap", currentString)) {
      boardRules.setPinEdgeToTurnDist(currentClearance);
      result = true;
      continue;
    }
    std::vector<std::string> currentPair(2);
    if (rule.clearanceClassPairs.size() == 2) {
      auto iterator = rule.clearanceClassPairs.begin();
      currentPair[0] = *iterator++;
      currentPair[1] = *iterator;
      for (int i = 0; i < 2; i++) {
        currentPair[i].erase(std::remove(currentPair[i].begin(), currentPair[i].end(), '"'), currentPair[i].end());
        if (!currentPair[1].empty() && currentPair[1][0] == '_') {
          currentPair[1] = currentPair[1].substr(1);
        }
      }
    } else if (currentString.rfind(stringQuote, 0) == 0) {
      currentString = currentString.substr(stringQuote.size());
      currentPair = splitFirst(currentString, stringQuote);
      if (currentPair.size() != 2 || currentPair[1].empty() || currentPair[1][0] != '_') {
        logger::warn("Structure.set_clearance_rule: '_' expected at '" + currentString + "'");
        logger::warn(
            "You probably get this error because your clearance rule name has spaces or special characters in "
            "its name. Please change them first, and try again.");
        continue;
      }
      currentPair[1] = currentPair[1].substr(1);
    } else {
      currentPair = splitFirst(currentString, "_");
      if (currentPair.size() != 2) {
        continue;
      }
    }
    int firstClassNo = currentPair[0] == "wire" ? 1 : boardRules.clearanceMatrix.getNo(currentPair[0]);
    if (firstClassNo < 0) {
      firstClassNo = appendClearanceClass(boardRules, currentPair[0]);
    }
    int secondClassNo = currentPair[1] == "wire" ? 1 : boardRules.clearanceMatrix.getNo(currentPair[1]);
    if (secondClassNo < 0) {
      secondClassNo = appendClearanceClass(boardRules, currentPair[1]);
    }
    std::string pairText = currentPair[0] + "_" + currentPair[1];
    std::string details = " = " + std::to_string(currentClearance) + " (" +
                          javaDoubleToString(currentClearance / 40000.0) + " mm), classes [" +
                          std::to_string(firstClassNo) + "," + std::to_string(secondClassNo) + "]";
    if (layerIndex < 0) {
      boardRules.clearanceMatrix.setValue(firstClassNo, secondClassNo, currentClearance);
      boardRules.clearanceMatrix.setValue(secondClassNo, firstClassNo, currentClearance);
      logger::debug("Set clearance (all layers): " + pairText + details);
    } else {
      boardRules.clearanceMatrix.setValue(firstClassNo, secondClassNo, layerIndex, currentClearance);
      boardRules.clearanceMatrix.setValue(secondClassNo, firstClassNo, layerIndex, currentClearance);
      logger::debug("Set clearance (layer " + std::to_string(layerIndex) + "): " + pairText + details);
    }
  }
  return result;
}

bool Structure::readScope(ReadScopeParameter& scopeParameter) const {
  BoardConstructionInfo info;
  bool flipStyleRotateFirst = false;
  std::list<std::optional<Shape::ReadAreaScopeResult>> keepoutList;
  std::list<std::optional<Shape::ReadAreaScopeResult>> viaKeepoutList;
  std::list<std::optional<Shape::ReadAreaScopeResult>> wireKeepoutList;
  std::list<std::optional<Shape::ReadAreaScopeResult>> placeKeepoutList;
  auto ensureLayerStructure = [&]() {
    if (scopeParameter.layerStructure == nullptr) {
      scopeParameter.layerStructure = std::make_unique<LayerStructure>(toVector(info.layerInfo));
    }
  };
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Structure.read_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    bool readOk = true;
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(BOUNDARY)) {
        readBoundaryScope(scopeParameter.scanner, info);
      } else if (nextToken.is(LAYER)) {
        readOk = readLayerScope(scopeParameter.scanner, info);
        if (scopeParameter.layerStructure != nullptr) {
          scopeParameter.layerStructure = std::make_unique<LayerStructure>(toVector(info.layerInfo));
        }
      } else if (nextToken.is(VIA)) {
        scopeParameter.viaPadstackNames = readViaPadstacks(scopeParameter.scanner);
      } else if (nextToken.is(RULE)) {
        std::optional<std::list<RulePtr>> rules = Rule::readScope(scopeParameter.scanner);
        if (!rules) throwJavaNullPointer("Structure.read_scope: rule");
        info.defaultRules.insert(info.defaultRules.end(), rules->begin(), rules->end());
      } else if (nextToken.is(KEEPOUT)) {
        ensureLayerStructure();
        keepoutList.push_back(
            Shape::readAreaScope(scopeParameter.scanner, scopeParameter.layerStructure.get(), false));
      } else if (nextToken.is(VIA_KEEPOUT)) {
        ensureLayerStructure();
        viaKeepoutList.push_back(
            Shape::readAreaScope(scopeParameter.scanner, scopeParameter.layerStructure.get(), false));
      } else if (nextToken.is(WIRE_KEEPOUT)) {
        ensureLayerStructure();
        wireKeepoutList.push_back(
            Shape::readAreaScope(scopeParameter.scanner, scopeParameter.layerStructure.get(), false));
      } else if (nextToken.is(PLACE_KEEPOUT)) {
        ensureLayerStructure();
        placeKeepoutList.push_back(
            Shape::readAreaScope(scopeParameter.scanner, scopeParameter.layerStructure.get(), false));
      } else if (nextToken.is(PLANE_SCOPE)) {
        ensureLayerStructure();
        PLANE_SCOPE->readScope(scopeParameter);
      } else if (nextToken.is(AUTOROUTE_SETTINGS)) {
        ensureLayerStructure();
        scopeParameter.autorouteSettings =
            AutorouteSettings::readScope(scopeParameter.scanner, *scopeParameter.layerStructure);
      } else if (nextToken.is(CONTROL)) {
        readOk = readControlScope(scopeParameter);
      } else if (nextToken.is(FLIP_STYLE)) {
        flipStyleRotateFirst = PlaceControl::readFlipStyleRotateFirst(scopeParameter.scanner);
      } else if (nextToken.is(SNAP_ANGLE)) {
        std::optional<AngleRestriction> snapAngle = readSnapAngle(scopeParameter.scanner);
        if (snapAngle) {
          scopeParameter.snapAngle = *snapAngle;
        }
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
    if (!readOk) {
      return false;
    }
  }
  bool result = true;
  if (scopeParameter.boardHandling.getRoutingBoard() == nullptr) {
    result = createBoard(scopeParameter, info);
  }
  board::facade::RoutingBoard* board = scopeParameter.boardHandling.getRoutingBoard();
  if (board == nullptr) {
    return false;
  }
  if (flipStyleRotateFirst) {
    board->components.setFlipStyleRotateFirst(true);
  }
  for (const auto& currentArea : keepoutList) {
    if (!insertKeepout(currentArea, scopeParameter, KeepoutType::keepout, FixedState::SYSTEM_FIXED)) {
      return false;
    }
  }
  for (const auto& currentArea : viaKeepoutList) {
    if (!insertKeepout(currentArea, scopeParameter, KeepoutType::via_keepout, FixedState::SYSTEM_FIXED)) {
      return false;
    }
  }
  for (const auto& currentArea : wireKeepoutList) {
    if (!insertKeepout(currentArea, scopeParameter, KeepoutType::wire_keepout, FixedState::SYSTEM_FIXED)) {
      return false;
    }
  }
  for (const auto& currentArea : placeKeepoutList) {
    if (!insertKeepout(currentArea, scopeParameter, KeepoutType::place_keepout, FixedState::SYSTEM_FIXED)) {
      return false;
    }
  }
  for (const ReadScopeParameter::PlaneInfo& planeInfo : scopeParameter.planeList) {
    Net::Id netId(planeInfo.netName, 1);
    if (!scopeParameter.netlist.contains(netId)) {
      Net* newNet = scopeParameter.netlist.addNet(netId);
      if (newNet != nullptr) {
        board->rules->nets.add(newNet->id.name, newNet->id.subnetNumber, true);
      }
    }
    rules::Net* currentNet = board->rules->nets.get(planeInfo.netName, 1);
    if (currentNet == nullptr) {
      logger::warn("Plane.read_scope: net not found" + at(scopeParameter.scanner));
      continue;
    }
    if (!planeInfo.area) throwJavaNullPointer("Structure.read_scope: plane area");
    planar::AreaPtr planeArea =
        Shape::transformAreaToBoard(planeInfo.area->shapeList, *scopeParameter.coordinateTransform);
    const LayerPtr currentLayer = planeInfo.area->shapeList.front()->layer;
    if (currentLayer->no >= 0) {
      int clearanceClassIndex;
      if (planeInfo.area->clearanceClassName) {
        clearanceClassIndex = board->rules->clearanceMatrix.getNo(*planeInfo.area->clearanceClassName);
        if (clearanceClassIndex < 0) {
          logger::warn("Structure.read_scope: clearance class not found" + at(scopeParameter.scanner));
          clearanceClassIndex = rules::BoardRules::clearanceClassNone();
        }
      } else {
        clearanceClassIndex = currentNet->getNetClass()->defaultItemClearanceClasses.get(
            DefaultItemClearanceClasses::ItemClass::AREA);
      }
      board::model::items::ConductionArea* insertedPlane =
          board->insertConductionArea(planeArea, currentLayer->no, {currentNet->netNumber}, clearanceClassIndex,
                                      false, FixedState::SYSTEM_FIXED);
      if (insertedPlane != nullptr && !planeInfo.area->clearanceClassName) {
        scopeParameter.planesWithInheritedClearance.push_back(insertedPlane);
      }
    } else {
      logger::warn("Plane.read_scope: unexpected layer name" + at(scopeParameter.scanner));
      return false;
    }
  }
  std::set<std::string> layersWithWireCopper;
  for (const auto& [layerName, nets] : scopeParameter.polygonWireNetsByLayer) {
    layersWithWireCopper.insert(layerName);
  }
  insertMissingPowerPlanes(info.layerInfo, scopeParameter.netlist, *board, layersWithWireCopper);
  // Java applies the DSN autoroute settings to the current routing job here; the parser callback
  // never has one (getCurrentRoutingJob() returns null).
  return result;
}

}  // namespace freerouting::io::specctra::parser
