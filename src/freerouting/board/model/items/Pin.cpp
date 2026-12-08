// Port of app.freerouting.board.model.items.Pin
//
// printInfo / getHoverInfo (GUI) and Java serialization are not ported.

#include "freerouting/board/model/items/Pin.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/LogicalPart.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/PlacementTransform.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using core::library::Package;
using core::library::Padstack;
using structure::Component;
using logger = freerouting::logger::FRLogger;

Pin::Pin(int componentId, int pinIndex, std::vector<int> netNumbers, int clearanceClassIndex,
         int id, FixedState fixedState, facade::BasicBoard* board)
    : DrillItem(nullptr, std::move(netNumbers), clearanceClassIndex, id, componentId, fixedState,
                board),
      pinIndex(pinIndex) {}

VectorPtr Pin::relativeLocation() const {
  Component* component = board->components.get(getComponentId());
  const Package* libPackage = component->getPackage();
  const Package::Pin* packagePin = libPackage->getPin(pinIndex);
  IntPointPtr placed = component->placementTransform(board->components.getFlipStyleRotateFirst())
                           .point(packagePin->getExactRelativeLocation())
                           .round();
  return placed->differenceBy(*component->getLocation());
}

PointPtr Pin::getCenter() {
  PointPtr pinCenter = DrillItem::getCenter();
  if (!pinCenter) {
    Component* component = board->components.get(getComponentId());
    pinCenter = component->getLocation()->translateBy(*relativeLocation());
    Padstack* padstack = getPadstack();
    int fromLayer = padstack->fromLayer();
    int toLayer = padstack->toLayer();
    ShapePtr currentShape;
    for (int i = 0; i < toLayer - fromLayer + 1; i++) {
      currentShape = getShape(i);
      if (currentShape) break;
    }
    if (!currentShape) {
      logger::warn("Pin: At least 1 shape != null expected");
    } else if (!currentShape->containsInside(*pinCenter)) {
      pinCenter = currentShape->centreOfGravity().round();
    }
    setCenter(pinCenter);
    pinCenter = DrillItem::getCenter();
  }
  return pinCenter;
}

Padstack* Pin::getPadstack() const {
  Component* component = board->components.get(getComponentId());
  if (component == nullptr) {
    logger::warn("Pin.get_padstack; component not found");
    return nullptr;
  }
  int padstackId = component->getPackage()->getPin(pinIndex)->padstackId;
  return board->library->padstacks->get(padstackId);
}

ItemPtr Pin::copy(int id) const {
  std::vector<int> currentNetNumbers;
  for (int i = 0; i < netCount(); i++) currentNetNumbers.push_back(getNetNumber(i));
  auto copiedPin = std::make_shared<Pin>(getComponentId(), pinIndex, std::move(currentNetNumbers),
                                         clearanceClassIndex(), id, getFixedState(), board);
  copiedPin->netTieClusterId_ = netTieClusterId_;
  copiedPin->planeConnection_ = planeConnection_;
  return copiedPin;
}

void Pin::assignComponentId(int id) {
  DrillItem::assignComponentId(id);
  setCenter(nullptr);
}

std::optional<std::string> Pin::name() const {
  Component* component = board->components.get(getComponentId());
  if (component == nullptr) {
    logger::warn("Pin.name: component not found");
    return std::nullopt;
  }
  return component->getPackage()->getPin(pinIndex)->name;
}

void Pin::setNetTieClusterId(int netTieClusterId) { netTieClusterId_ = std::max(0, netTieClusterId); }

ShapePtr Pin::getShape(int index) {
  Padstack* padstack = getPadstack();
  if (!precalculatedShapes_) {
    int shapeCount = std::max(0, padstack->toLayer() - padstack->fromLayer() + 1);
    // Java allocates the (null-filled) array before the checks below.
    precalculatedShapes_ = std::vector<ShapePtr>(static_cast<size_t>(shapeCount));
    Component* component = board->components.get(getComponentId());
    if (component == nullptr) {
      logger::warn("Pin.get_shape: component not found");
      return nullptr;
    }
    const Package* libPackage = component->getPackage();
    if (libPackage == nullptr) {
      logger::warn("Pin.get_shape: package not found");
      return nullptr;
    }
    if (libPackage->getPin(getPinIndex()) == nullptr) {
      logger::warn("Pin.get_shape: pinNo out of range");
      return nullptr;
    }
    for (int shapeIndex = 0; shapeIndex < shapeCount; shapeIndex++) {
      int padstackLayer = getPadstackLayer(shapeIndex);
      ConvexShapePtr currentShape = padstack->getShape(padstackLayer);
      if (!currentShape) continue;
      (*precalculatedShapes_)[static_cast<size_t>(shapeIndex)] = transformToBoard(currentShape);
    }
  }
  return (*precalculatedShapes_)[static_cast<size_t>(index)];
}

ShapePtr Pin::transformToBoard(const ShapePtr& padstackShape) const {
  if (!padstackShape) return nullptr;
  Component* component = board->components.get(getComponentId());
  if (component == nullptr) {
    logger::warn("Pin.transformToBoard: component not found");
    return nullptr;
  }
  const Package* libPackage = component->getPackage();
  if (libPackage == nullptr) {
    logger::warn("Pin.transformToBoard: package not found");
    return nullptr;
  }
  const Package::Pin* packagePin = libPackage->getPin(getPinIndex());
  if (packagePin == nullptr) {
    logger::warn("Pin.transformToBoard: pinNo out of range");
    return nullptr;
  }
  return component->placementTransform(board->components.getFlipStyleRotateFirst())
      .shape(padstackShape, packagePin->getExactRelativeLocation(), packagePin->rotationInDegree);
}

std::optional<core::library::PadOval> Pin::getPlacedOval(int index) const {
  Padstack* padstack = getPadstack();
  if (padstack == nullptr || index < 0 || index >= padstack->toLayer() - padstack->fromLayer() + 1) {
    return std::nullopt;
  }
  const core::library::PadOval* oval = padstack->getOval(getPadstackLayer(index));
  if (oval == nullptr) return std::nullopt;
  Component* component = board->components.get(getComponentId());
  const Package* libPackage = component != nullptr ? component->getPackage() : nullptr;
  const Package::Pin* packagePin = libPackage != nullptr ? libPackage->getPin(getPinIndex()) : nullptr;
  if (packagePin == nullptr) return std::nullopt;
  PlacementTransform placement =
      component->placementTransform(board->components.getFlipStyleRotateFirst());
  FloatPoint offset = packagePin->getExactRelativeLocation();
  return core::library::PadOval{
      placement.padPoint(oval->start, offset, packagePin->rotationInDegree),
      placement.padPoint(oval->end, offset, packagePin->rotationInDegree), oval->radius};
}

int Pin::getPadstackLayer(int index) const {
  Padstack* padstack = getPadstack();
  Component* component = board->components.get(getComponentId());
  if (component->placedOnFront() || padstack->placedAbsolute) {
    return index + firstLayer();
  }
  return padstack->boardLayerCount() - index - firstLayer() - 1;
}

std::vector<Pin::TraceExitRestriction> Pin::getTraceExitRestrictions(int layer) {
  std::vector<TraceExitRestriction> result;
  int padstackLayer = getPadstackLayer(layer - firstLayer());
  double padXyFactor = 1.5;
  Component* component = board->components.get(getComponentId());
  if (component != nullptr && component->getPackage()->pinCount() <= 3) padXyFactor *= 2;
  std::vector<DirectionPtr> padstackExitDirections =
      getPadstack()->getTraceExitDirections(padstackLayer, padXyFactor);
  if (padstackExitDirections.empty() || component == nullptr) return result;
  TileShapePtr padShape = as<TileShape>(getShape(layer - firstLayer()));
  if (!padShape) return result;
  PointPtr pinCenter = getCenter();
  FloatPoint centerApprox = pinCenter->toFloat();
  for (const DirectionPtr& currentPadstackExitDirection : padstackExitDirections) {
    const Package* libPackage = component->getPackage();
    if (libPackage == nullptr) continue;
    const Package::Pin* packagePin = libPackage->getPin(pinIndex);
    if (packagePin == nullptr) continue;
    FloatPoint localDirection = PlacementTransform::rotate(
        currentPadstackExitDirection->getVector()->toFloat(), packagePin->rotationInDegree);
    FloatPoint worldDirection =
        component->placementTransform(board->components.getFlipStyleRotateFirst())
            .direction(localDirection);
    DirectionPtr currentExitDirection =
        Direction::getInstanceApprox(std::atan2(worldDirection.y, worldDirection.x));
    int intersectingBorderLineNo = padShape->intersectingBorderLineNo(pinCenter, *currentExitDirection);
    if (intersectingBorderLineNo < 0) {
      logger::warn("Pin.get_trace_exit_restrictions: border line not found");
      continue;
    }
    Line currentExitLine(pinCenter, *currentExitDirection);
    FloatPoint nearestBorderPoint =
        currentExitLine.intersectionApprox(*padShape->borderLine(intersectingBorderLineNo));
    result.push_back(
        TraceExitRestriction{currentExitDirection, centerApprox.distance(nearestBorderPoint)});
  }
  return result;
}

bool Pin::hasTraceExitRestrictions() {
  for (int i = firstLayer(); i <= lastLayer(); i++) {
    if (!getTraceExitRestrictions(i).empty()) return true;
  }
  return false;
}

bool Pin::isObstacle(const Item& other) const {
  if (&other == this) return false;
  if (auto* conductionArea = dynamic_cast<const ConductionArea*>(&other)) {
    if (!conductionArea->getIsObstacle()) return false;
  }
  if (auto* obstacleArea = dynamic_cast<const ObstacleArea*>(&other)) {
    if (sharesNet(*obstacleArea)) return false;
    return obstacleArea->netCount() > 0;
  }
  if (!other.sharesNet(*this)) {
    if (auto* otherPin = dynamic_cast<const Pin*>(&other)) {
      if (netTieClusterId_ > 0 && netTieClusterId_ == otherPin->netTieClusterId_) return false;
      if (getComponentId() > 0 && getComponentId() == otherPin->getComponentId() &&
          netCount() == 0 && otherPin->netCount() == 0 && isSameLogicalPad(*this, *otherPin)) {
        return false;
      }
    }
    return true;
  }
  if (dynamic_cast<const Trace*>(&other) != nullptr || dynamic_cast<const Pin*>(&other) != nullptr) {
    return false;
  }
  return !drillAllowed() || dynamic_cast<const Via*>(&other) == nullptr;
}

bool Pin::arePiecesOfOnePad(const Pin& pin1, const Pin& pin2) { return isSameLogicalPad(pin1, pin2); }

bool Pin::isSameLogicalPad(const Pin& pin1, const Pin& pin2) {
  if (pin1.board == nullptr) return false;
  Component* comp = pin1.board->components.get(pin1.getComponentId());
  if (comp == nullptr || comp->getPackage() == nullptr) return false;
  const Package* pkg = comp->getPackage();
  if (pin1.pinIndex >= pkg->pinCount() || pin2.pinIndex >= pkg->pinCount()) return false;
  const std::string& name1 = pkg->getPin(pin1.pinIndex)->name;
  const std::string& name2 = pkg->getPin(pin2.pinIndex)->name;
  std::string base1 = getBasePinName(name1);
  std::string base2 = getBasePinName(name2);
  return !base1.empty() && base1 == base2;
}

namespace {

bool isAllDigits(const std::string& str) {
  for (char c : str) {
    if (!std::isdigit(static_cast<unsigned char>(c))) return false;
  }
  return true;
}

}  // namespace

std::string Pin::getBasePinName(const std::string& pinName) {
  size_t atIdx = pinName.find('@');
  if (atIdx != std::string::npos) return atIdx > 0 ? pinName.substr(0, atIdx) : "@";
  size_t hashIdx = pinName.find('#');
  if (hashIdx != std::string::npos) return hashIdx > 0 ? pinName.substr(0, hashIdx) : "#";
  size_t lastUnderscore = pinName.rfind('_');
  if (lastUnderscore != std::string::npos && lastUnderscore > 0 &&
      lastUnderscore < pinName.size() - 1) {
    if (isAllDigits(pinName.substr(lastUnderscore + 1))) return pinName.substr(0, lastUnderscore);
  }
  size_t lastHyphen = pinName.rfind('-');
  if (lastHyphen != std::string::npos && lastHyphen > 0 && lastHyphen < pinName.size() - 1) {
    if (isAllDigits(pinName.substr(lastHyphen + 1))) return pinName.substr(0, lastHyphen);
  }
  return pinName;
}

void Pin::turn90Degree(int factor, const IntPoint& pole) {
  (void)factor;
  (void)pole;
  setCenter(nullptr);
  clearDerivedData();
}

void Pin::rotateApprox(double angleInDegree, const FloatPoint& pole) {
  (void)angleInDegree;
  (void)pole;
  setCenter(nullptr);
  clearDerivedData();
}

void Pin::changePlacementSide(const IntPoint& pole) {
  (void)pole;
  setCenter(nullptr);
  clearDerivedData();
}

void Pin::clearDerivedData() {
  DrillItem::clearDerivedData();
  precalculatedShapes_.reset();
}

std::set<Pin*, datastructures::ComparableLess> Pin::getSwappablePins() {
  std::set<Pin*, datastructures::ComparableLess> result;
  Component* component = board->components.get(getComponentId());
  if (component == nullptr) return result;
  const core::library::LogicalPart* logicalPart = component->getLogicalPart();
  if (logicalPart == nullptr) return result;
  const core::library::LogicalPart::PartPin* thisPartPin = logicalPart->getPin(pinIndex);
  if (thisPartPin == nullptr || thisPartPin->gatePinSwapCode <= 0) return result;
  for (int i = 0; i < logicalPart->pinCount(); i++) {
    if (i == pinIndex) continue;
    const core::library::LogicalPart::PartPin* currentPartPin = logicalPart->getPin(i);
    if (currentPartPin != nullptr && currentPartPin->gatePinSwapCode == thisPartPin->gatePinSwapCode &&
        currentPartPin->gateName == thisPartPin->gateName) {
      Pin* currentSwappablePin = board->getPin(getComponentId(), currentPartPin->pinIndex);
      if (currentSwappablePin != nullptr) {
        result.insert(currentSwappablePin);
      } else {
        logger::warn("Pin.get_swappable_pins: swappable pin not found");
      }
    }
  }
  return result;
}

bool Pin::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::PINS);
}

bool Pin::swap(Pin& other) {
  if (netCount() > 1 || other.netCount() > 1) {
    logger::warn("Pin.swap not yet implemented for pins belonging to more than 1 net ");
    return false;
  }
  int thisNetNo = netCount() > 0 ? getNetNumber(0) : 0;
  int otherNetNo = other.netCount() > 0 ? other.getNetNumber(0) : 0;
  assignNetNo(otherNetNo);
  other.assignNetNo(thisNetNo);
  std::swap(changedTo_, other.changedTo_);
  return true;
}

bool Pin::isPlacedOnFront() const {
  Component* component = board->components.get(getComponentId());
  return component != nullptr ? component->placedOnFront() : true;
}

double Pin::getMinWidth(int layer) const {
  int padstackLayer = getPadstackLayer(layer - firstLayer());
  ConvexShapePtr padstackShape = getPadstack()->getShape(padstackLayer);
  if (!padstackShape) {
    logger::warn("Pin.get_min_width: padstackShape is null");
    return 0;
  }
  IntBoxPtr padstackBoundingBox = padstackShape->boundingBox();
  if (!padstackBoundingBox) {
    logger::warn("Pin.get_min_width: padstackBoundingBox is null");
    return 0;
  }
  return padstackBoundingBox->minWidth();
}

int Pin::getTraceNeckdownHalfwidth(int layer) const {
  double result = std::max(0.5 * getMinWidth(layer) - 1, 1.0);
  int minAllowed = (board != nullptr && board->rules) ? board->rules->getMinAllowedTraceHalfWidth() : 0;
  return std::max(static_cast<int>(result), minAllowed);
}

double Pin::getMaxWidth(int layer) const {
  int padstackLayer = getPadstackLayer(layer - firstLayer());
  ConvexShapePtr padstackShape = getPadstack()->getShape(padstackLayer);
  if (!padstackShape) {
    logger::warn("Pin.get_max_width: padstackShape is null");
    return 0;
  }
  IntBoxPtr padstackBoundingBox = padstackShape->boundingBox();
  if (!padstackBoundingBox) {
    logger::warn("Pin.get_max_width: padstackBoundingBox is null");
    return 0;
  }
  return padstackBoundingBox->maxWidth();
}

DirectionPtr Pin::calcNearestExitRestrictionDirection(const Polyline& tracePolyline,
                                                      int traceHalfWidth, int layer) {
  std::vector<TraceExitRestriction> traceExitRestrictions = getTraceExitRestrictions(layer);
  if (traceExitRestrictions.empty()) return nullptr;
  TileShapePtr pinShape = as<TileShape>(getShape(layer - firstLayer()));
  if (!pinShape) return nullptr;
  const double edgeToTurnDist = board->rules->getPinEdgeToTurnDist();
  if (edgeToTurnDist < 0) return nullptr;
  TileShapePtr offsetPinShape = as<TileShape>(pinShape->offset(edgeToTurnDist + traceHalfWidth));
  std::vector<std::array<int, 2>> entries = offsetPinShape->entrancePoints(tracePolyline);
  if (entries.empty()) return nullptr;
  const std::array<int, 2>& latestEntryTuple = entries.back();
  FloatPoint traceEntryLocationApprox =
      tracePolyline.lines[static_cast<size_t>(latestEntryTuple[0])]->intersectionApprox(
          *offsetPinShape->borderLine(latestEntryTuple[1]));
  double minExitCornerDistance = DBL_MAX;
  std::optional<FloatPoint> nearestExitCorner;
  DirectionPtr pinExitDirection;
  const double tolerance = 1;
  PointPtr pinCenter = getCenter();
  for (const TraceExitRestriction& currentExitRestriction : traceExitRestrictions) {
    int currentIntersectingBorderLineNo =
        offsetPinShape->intersectingBorderLineNo(pinCenter, *currentExitRestriction.direction);
    Line currentPinExitRay(pinCenter, *currentExitRestriction.direction);
    FloatPoint currentExitCorner = currentPinExitRay.intersectionApprox(
        *offsetPinShape->borderLine(currentIntersectingBorderLineNo));
    double currentExitCornerDistance = currentExitCorner.distanceSquare(traceEntryLocationApprox);
    bool newNearestCornerFound = false;
    if (currentExitCornerDistance + tolerance < minExitCornerDistance) {
      newNearestCornerFound = true;
    } else if (currentExitCornerDistance < minExitCornerDistance + tolerance) {
      // nearestExitCorner is set here: minExitCornerDistance < DBL_MAX implies an earlier hit.
      for (int i = 1; i < tracePolyline.cornerCount(); i++) {
        FloatPoint currentTraceCorner = tracePolyline.cornerApprox(i);
        double currentTraceCornerDistance = currentTraceCorner.distanceSquare(currentExitCorner);
        double oldTraceCornerDistance = currentTraceCorner.distanceSquare(*nearestExitCorner);
        if (currentTraceCornerDistance + tolerance < oldTraceCornerDistance) {
          newNearestCornerFound = true;
          break;
        } else if (currentTraceCornerDistance > oldTraceCornerDistance + tolerance) {
          break;
        }
      }
    }
    if (newNearestCornerFound) {
      minExitCornerDistance = currentExitCornerDistance;
      pinExitDirection = currentExitRestriction.direction;
      nearestExitCorner = currentExitCorner;
    }
  }
  return pinExitDirection;
}

std::optional<FloatPoint> Pin::nearestTraceExitCorner(const FloatPoint& fromPoint,
                                                      int traceHalfWidth, int layer) {
  std::vector<TraceExitRestriction> traceExitRestrictions = getTraceExitRestrictions(layer);
  if (traceExitRestrictions.empty()) return std::nullopt;
  TileShapePtr pinShape = as<TileShape>(getShape(layer - firstLayer()));
  PointPtr pinCenter = getCenter();
  if (!pinShape) return std::nullopt;
  const double edgeToTurnDist = board->rules->getPinEdgeToTurnDist();
  if (edgeToTurnDist < 0) return std::nullopt;
  TileShapePtr offsetPinShape = as<TileShape>(pinShape->offset(edgeToTurnDist + traceHalfWidth));
  double minExitCornerDistance = DBL_MAX;
  std::optional<FloatPoint> nearestExitCorner;
  for (const TraceExitRestriction& currentExitRestriction : traceExitRestrictions) {
    int currentIntersectingBorderLineNo =
        offsetPinShape->intersectingBorderLineNo(pinCenter, *currentExitRestriction.direction);
    Line currentPinExitRay(pinCenter, *currentExitRestriction.direction);
    FloatPoint currentExitCorner = currentPinExitRay.intersectionApprox(
        *offsetPinShape->borderLine(currentIntersectingBorderLineNo));
    double currentExitCornerDistance = currentExitCorner.distanceSquare(fromPoint);
    if (currentExitCornerDistance < minExitCornerDistance) {
      minExitCornerDistance = currentExitCornerDistance;
      nearestExitCorner = currentExitCorner;
    }
  }
  return nearestExitCorner;
}

std::string Pin::toString() const {
  std::string simpleName = "pin";
  if (pinIndex > 0) simpleName += " #" + std::to_string(pinIndex);
  if (componentId > 0) simpleName += " of component #" + std::to_string(componentId);
  return simpleName;
}

ItemSet Pin::getNormalContacts() {
  ItemSet result = DrillItem::getNormalContacts();
  if (board == nullptr || getComponentId() == 0) return result;
  for (Pin* other : copperOverlappingPins([this](const Pin& o) { return o.sharesNet(*this); })) {
    result.insert(other);
  }
  return result;
}

std::list<Pin*> Pin::copperOverlappingPins(const std::function<bool(const Pin&)>& accept) {
  std::list<Pin*> result;
  if (board == nullptr) return result;
  IntBoxPtr box = boundingBox();
  searchtree::ObjectSet candidates =
      board->searchTreeManager->getDefaultTree().overlappingObjects(
          box.get(), -1, [&](searchtree::SearchTreeObject* obj) {
            auto* other = dynamic_cast<Pin*>(obj);
            return other != nullptr && other != this && accept(*other) && other->sharesLayer(*this) &&
                   box->intersects(*other->boundingBox());
          });
  for (searchtree::SearchTreeObject* obj : candidates) {
    auto* other = static_cast<Pin*>(dynamic_cast<Pin*>(obj));
    bool overlaps = false;
    for (int i = 0; i < tileShapeCount() && !overlaps; i++) {
      ShapePtr mine = getShape(i);
      for (int j = 0; j < other->tileShapeCount() && !overlaps; j++) {
        ShapePtr theirs = other->getShape(j);
        overlaps = mine && theirs && shapeLayer(i) == other->shapeLayer(j) && mine->intersects(*theirs);
      }
    }
    if (overlaps) result.push_back(other);
  }
  return result;
}

std::list<Pin*> Pin::overlappingNettedPins() {
  if (board == nullptr || netCount() != 0) return {};
  return copperOverlappingPins([](const Pin& other) { return other.netCount() != 0; });
}

}  // namespace freerouting::board::model::items
