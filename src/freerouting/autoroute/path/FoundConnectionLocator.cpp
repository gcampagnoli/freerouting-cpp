// Port of app.freerouting.autoroute.path.FoundConnectionLocator, FoundConnectionLocator45Degree
// and FoundConnectionLocatorAnyAngle.

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/path/FoundConnectionLocator.hpp"

#include "freerouting/autoroute/drill/ExpansionDrill.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/MazeSearchElement.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <functional>

namespace freerouting::autoroute::path {

using board::model::items::ConductionArea;
using board::model::items::DrillItem;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using board::model::structure::AngleRestriction;
using board::searchtree::ShapeSearchTree;
using drill::ExpansionDrill;
using expansion::CompleteExpansionRoom;
using expansion::ExpandableObject;
using expansion::ExpansionDoor;
using expansion::ObstacleExpansionRoom;
using expansion::TargetItemExpansionDoor;
using maze::AutorouteControl;
using maze::MazeSearchElement;
using maze::MazeSearchEngine;
using maze::RipupCosts;
namespace planar = geometry::planar;
using planar::FloatLine;
using planar::FloatPoint;
using planar::IntPoint;
using planar::IntPointPtr;
using planar::Side;
using planar::TileShape;
using planar::TileShapePtr;
using logger = freerouting::logger::FRLogger;

namespace {

std::shared_ptr<CompleteExpansionRoom> sharedRoom(CompleteExpansionRoom* room) {
  if (room == nullptr) {
    return nullptr;
  }
  return std::dynamic_pointer_cast<CompleteExpansionRoom>(room->shared_from_this());
}

TileShapePtr offsetTile(const TileShape& shape, double distance) {
  return planar::as<TileShape>(shape.offset(distance));
}

TileShapePtr calculateWidthSafeTargetShape(const TargetItemExpansionDoor& door, const TileShape& targetShape,
                                           const AutorouteControl& ctrl) {
  if (dynamic_cast<DrillItem*>(door.item) != nullptr) {
    return targetShape.intersection(*door.room->getShape());
  }
  int layer = door.room->getLayer();
  int shrinkOffset = fastCast<ObstacleExpansionRoom>(door.room.get()) != nullptr
                         ? ctrl.compensatedTraceHalfWidth[static_cast<size_t>(layer)]
                         : ctrl.getTraceClearanceOffset(layer);
  TileShapePtr safeRoomShape = offsetTile(*door.room->getShape(), -shrinkOffset);
  if (!safeRoomShape->isEmpty()) {
    TileShapePtr safeTargetShape = targetShape.intersection(*safeRoomShape);
    if (!safeTargetShape->isEmpty()) {
      return safeTargetShape;
    }
  }
  return targetShape.intersection(*door.room->getShape());
}

TileShapePtr insideConductionArea(Item* item, TileShapePtr shape) {
  auto* area = dynamic_cast<ConductionArea*>(item);
  if (area == nullptr || shape == nullptr || shape->isEmpty()) {
    return shape;
  }
  auto pieces = area->splitToConvex();
  if (!pieces) {
    return shape;
  }
  for (const TileShapePtr& piece : *pieces) {
    TileShapePtr inside = shape->intersection(*piece);
    if (!inside->isEmpty()) {
      return inside;
    }
  }
  return shape;
}

FloatPoint calculateStartingPoint(TargetItemExpansionDoor& fromDoor, ShapeSearchTree& searchTree,
                                  const AutorouteControl& ctrl) {
  TileShapePtr connectionShape = fromDoor.item->getTraceConnectionShape(searchTree, fromDoor.treeEntryNo);
  if (connectionShape == nullptr || connectionShape->isEmpty()) {
    return fromDoor.room->getShape()->centreOfGravity().round()->toFloat();
  }
  connectionShape =
      insideConductionArea(fromDoor.item, calculateWidthSafeTargetShape(fromDoor, *connectionShape, ctrl));
  return connectionShape->centreOfGravity().round()->toFloat();
}

FloatPoint ninetyDegreeCorner(const FloatPoint& fromPoint, const FloatPoint& toPoint, bool horizontalFirst) {
  if (horizontalFirst) {
    return FloatPoint(toPoint.x, fromPoint.y);
  }
  return FloatPoint(fromPoint.x, toPoint.y);
}

FloatPoint fortyfiveDegreeCorner(const FloatPoint& fromPoint, const FloatPoint& toPoint, bool horizontalFirst) {
  double absDx = std::abs(toPoint.x - fromPoint.x);
  double absDy = std::abs(toPoint.y - fromPoint.y);
  double x;
  double y;
  if (absDx <= absDy) {
    if (horizontalFirst) {
      x = toPoint.x;
      y = toPoint.y >= fromPoint.y ? fromPoint.y + absDx : fromPoint.y - absDx;
    } else {
      x = fromPoint.x;
      y = toPoint.y > fromPoint.y ? toPoint.y - absDx : toPoint.y + absDx;
    }
  } else {
    if (horizontalFirst) {
      y = fromPoint.y;
      x = toPoint.x > fromPoint.x ? toPoint.x - absDy : toPoint.x + absDy;
    } else {
      y = toPoint.y;
      x = toPoint.x > fromPoint.x ? fromPoint.x + absDy : fromPoint.x - absDy;
    }
  }
  return FloatPoint(x, y);
}

Item* treeEntryItem(const ShapeSearchTree::TreeEntry& entry) { return fastCast<Item>(entry.object); }

bool endBlockedByUnshovableCopper(board::facade::BasicBoard& board, const TileShape& shape, int layer,
                                  int netNumber, int clearanceClassIndex) {
  if (!shape.isContainedIn(*board.getBoundingBox())) {
    return true;
  }
  ShapeSearchTree& defaultTree = board.searchTreeManager->getDefaultTree();
  std::vector<ShapeSearchTree::TreeEntry> treeEntries;
  std::vector<int> ignoreNetNos;
  if (defaultTree.isClearanceCompensationUsed()) {
    defaultTree.overlappingTreeEntries(&shape, layer, ignoreNetNos, treeEntries);
  } else {
    defaultTree.overlappingTreeEntriesWithClearance(&shape, layer, ignoreNetNos, clearanceClassIndex,
                                                    treeEntries);
  }
  for (const auto& entry : treeEntries) {
    Item* item = treeEntryItem(entry);
    if (item == nullptr || !item->isTraceObstacle(netNumber, entry.shapeIndexInObject)) {
      continue;
    }
    if (dynamic_cast<Pin*>(item) != nullptr || item->isUserFixed() ||
        !(dynamic_cast<Trace*>(item) != nullptr || dynamic_cast<Via*>(item) != nullptr)) {
      return true;
    }
  }
  return false;
}

std::string pointToString(const IntPointPtr& p) { return p != nullptr ? p->toString() : "none"; }

}  // namespace

// --- FoundConnectionLocator ----------------------------------------------------------------------

FoundConnectionLocator::FoundConnectionLocator(AutorouteControl& ctrl, ShapeSearchTree& searchTree,
                                               AngleRestriction angleRestriction)
    : ctrl(ctrl), searchTree(searchTree), angleRestriction(angleRestriction) {}

std::unique_ptr<FoundConnectionLocator> FoundConnectionLocator::getInstance(
    const MazeSearchEngine::Result& mazeSearchResult, AutorouteControl& ctrl, ShapeSearchTree& searchTree,
    AngleRestriction angleRestriction, ItemSet& rippedItemList, RipupCosts* ripupCosts) {
  std::unique_ptr<FoundConnectionLocator> result;
  if (angleRestriction == AngleRestriction::NINETY_DEGREE || angleRestriction == AngleRestriction::FORTYFIVE_DEGREE) {
    result = std::make_unique<FoundConnectionLocator45Degree>(ctrl, searchTree, angleRestriction);
  } else {
    result = std::make_unique<FoundConnectionLocatorAnyAngle>(ctrl, searchTree, angleRestriction);
  }
  result->locate(mazeSearchResult, rippedItemList, ripupCosts);
  return result;
}

void FoundConnectionLocator::locate(const MazeSearchEngine::Result& mazeSearchResult, ItemSet& rippedItemList,
                                    RipupCosts* ripupCosts) {
  backtrackArray = backtrack(mazeSearchResult, rippedItemList, ripupCosts);
  connectionItems.emplace();
  const BacktrackElement& startInfo = backtrackArray.at(backtrackArray.size() - 1);
  startDoor = std::dynamic_pointer_cast<TargetItemExpansionDoor>(startInfo.door);
  if (startDoor == nullptr) {
    logger::warn("FoundConnectionLocator: ItemExpansionDoor expected for startInfo.door");
    startItem = nullptr;
    startLayer = 0;
    targetItem = nullptr;
    targetLayer = 0;
    return;
  }
  startItem = startDoor->item;
  startLayer = startDoor->room->getLayer();
  currentFromDoorIndex = 0;
  bool atFanoutEnd = false;
  if (auto* currentDestinationDoor = fastCast<TargetItemExpansionDoor>(mazeSearchResult.destinationDoor.get())) {
    targetItem = currentDestinationDoor->item;
    targetLayer = currentDestinationDoor->room->getLayer();
    currentFromPoint = calculateStartingPoint(*currentDestinationDoor, searchTree, ctrl);
  } else if (auto* currentDrill = fastCast<ExpansionDrill>(mazeSearchResult.destinationDoor.get())) {
    targetItem = nullptr;
    currentFromPoint = currentDrill->location->toFloat();
    targetLayer = currentDrill->firstLayer + mazeSearchResult.sectionNoOfDoor;
    atFanoutEnd = true;
  } else {
    logger::warn("FoundConnectionLocator: unexpected type of destinationDoor");
    targetItem = nullptr;
    targetLayer = 0;
    return;
  }
  currentTraceLayer = targetLayer;
  previousFromPoint = currentFromPoint;
  const int backtrackLength = static_cast<int>(backtrackArray.size());
  bool connectionDone = false;
  while (!connectionDone) {
    bool layerChanged = false;
    if (atFanoutEnd) {
      layerChanged = true;
    } else {
      currentTargetDoorIndex = currentFromDoorIndex + 1;
      while (currentTargetDoorIndex < backtrackLength && !layerChanged) {
        if (fastCast<ExpansionDrill>(backtrackArray[static_cast<size_t>(currentTargetDoorIndex)].door.get()) !=
            nullptr) {
          layerChanged = true;
        } else {
          ++currentTargetDoorIndex;
        }
      }
    }
    if (layerChanged) {
      auto* currentTargetDrill =
          fastCast<ExpansionDrill>(backtrackArray.at(static_cast<size_t>(currentTargetDoorIndex)).door.get());
      if (currentTargetDrill == nullptr) {
        throw std::runtime_error("FoundConnectionLocator: ClassCastException, ExpansionDrill expected");
      }
      currentTargetShape = TileShape::getInstance(*currentTargetDrill->location);
    } else {
      connectionDone = true;
      currentTargetDoorIndex = backtrackLength - 1;
      TileShapePtr targetShape = startItem->getTraceConnectionShape(searchTree, startDoor->treeEntryNo);
      if (targetShape == nullptr) {
        throwJavaNullPointer("FoundConnectionLocator: trace connection shape of the start item");
      }
      TileShapePtr boundedShape =
          insideConductionArea(startItem, calculateWidthSafeTargetShape(*startDoor, *targetShape, ctrl));
      if (boundedShape->dimension() >= 2 && dynamic_cast<DrillItem*>(startItem) == nullptr) {
        double traceHalfWidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(startDoor->room->getLayer())];
        TileShapePtr shrinkedShape = offsetTile(*boundedShape, -traceHalfWidth);
        if (!shrinkedShape->isEmpty()) {
          boundedShape = shrinkedShape;
        }
      }
      currentTargetShape = boundedShape;
      if (auto* targetPin = dynamic_cast<Pin*>(startItem)) {
        TileShapePtr copper = targetPin->getTileShape(startDoor->treeEntryNo);
        double traceHalfWidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(startDoor->room->getLayer())];
        TileShapePtr targetRoomShape = startDoor->room->getShape();
        IntPointPtr usualEnd = currentTargetShape->nearestPointApprox(currentFromPoint).round();
        TileShapePtr shrunkTargetRoom = offsetTile(*targetRoomShape, -traceHalfWidth);
        IntPointPtr clearEnd = padEndWithClearStub(*targetPin, copper != nullptr ? *copper : *targetShape,
                                                   *shrunkTargetRoom, usualEnd, startDoor->room->getLayer(), false);
        if (clearEnd != nullptr) {
          currentTargetShape = TileShape::getInstance(*clearEnd);
        }
      }
    }
    currentToDoorIndex = currentFromDoorIndex + 1;
    ResultItem nextTrace = calculateNextTrace(layerChanged, atFanoutEnd);
    atFanoutEnd = false;
    connectionItems->push_back(std::move(nextTrace));
  }
}

std::vector<FoundConnectionLocator::BacktrackElement> FoundConnectionLocator::backtrack(
    const MazeSearchEngine::Result& mazeSearchResult, ItemSet& rippedItemList, RipupCosts* ripupCosts) {
  std::vector<BacktrackElement> result;
  std::shared_ptr<CompleteExpansionRoom> currentNextRoom;
  expansion::ExpandableObjectPtr currentBacktrackDoor = mazeSearchResult.destinationDoor;
  MazeSearchElement* currentMazeSearchElement =
      &currentBacktrackDoor->getMazeSearchElement(mazeSearchResult.sectionNoOfDoor);
  if (auto* door = fastCast<TargetItemExpansionDoor>(currentBacktrackDoor.get())) {
    currentNextRoom = door->room;
  } else if (auto* currentDrill = fastCast<ExpansionDrill>(currentBacktrackDoor.get())) {
    // Java indexes roomArr with firstLayer + sectionNo here (kept as is).
    currentNextRoom = currentDrill->roomArr.at(
        static_cast<size_t>(currentDrill->firstLayer + mazeSearchResult.sectionNoOfDoor));
    if (currentMazeSearchElement->roomRipped) {
      for (const auto& tmpRoom : currentDrill->roomArr) {
        if (auto* room = fastCast<ObstacleExpansionRoom>(tmpRoom.get())) {
          rippedItemList.insert(room->getItem());
          if (ripupCosts != nullptr) {
            (*ripupCosts)[room->getItem()] = currentMazeSearchElement->ripupCost;
          }
        }
      }
    }
  }
  BacktrackElement currentBacktrackElement{currentBacktrackDoor, mazeSearchResult.sectionNoOfDoor, currentNextRoom};
  for (;;) {
    result.push_back(currentBacktrackElement);
    currentBacktrackDoor = currentMazeSearchElement->backtrackDoor;
    if (currentBacktrackDoor == nullptr) {
      break;
    }
    int currentSectionNo = currentMazeSearchElement->sectionNoOfBacktrackDoor;
    if (currentSectionNo >= currentBacktrackDoor->mazeSearchElementCount()) {
      logger::warn("FoundConnectionLocator: currentSectionNo to big");
      currentSectionNo = currentBacktrackDoor->mazeSearchElementCount() - 1;
    }
    if (auto* currentDrill = fastCast<ExpansionDrill>(currentBacktrackDoor.get())) {
      currentNextRoom = currentDrill->roomArr.at(static_cast<size_t>(currentSectionNo));
    } else {
      currentNextRoom = sharedRoom(currentBacktrackDoor->otherRoom(currentNextRoom.get()));
    }
    currentMazeSearchElement = &currentBacktrackDoor->getMazeSearchElement(currentSectionNo);
    currentBacktrackElement = BacktrackElement{currentBacktrackDoor, currentSectionNo, currentNextRoom};
    if (currentMazeSearchElement->roomRipped) {
      if (auto* room = fastCast<ObstacleExpansionRoom>(currentNextRoom.get())) {
        rippedItemList.insert(room->getItem());
        if (ripupCosts != nullptr) {
          (*ripupCosts)[room->getItem()] = currentMazeSearchElement->ripupCost;
        }
      }
    }
  }
  return result;
}

FloatPoint FoundConnectionLocator::calculateAdditionalCorner(const FloatPoint& fromPoint, const FloatPoint& toPoint,
                                                             bool horizontalFirst, AngleRestriction angleRestriction) {
  if (angleRestriction == AngleRestriction::NINETY_DEGREE) {
    return ninetyDegreeCorner(fromPoint, toPoint, horizontalFirst);
  }
  if (angleRestriction == AngleRestriction::FORTYFIVE_DEGREE) {
    return fortyfiveDegreeCorner(fromPoint, toPoint, horizontalFirst);
  }
  return toPoint;
}

FoundConnectionLocator::ResultItem FoundConnectionLocator::calculateNextTrace(bool layerChanged, bool atFanoutEnd) {
  std::vector<FloatPoint> cornerList;
  cornerList.push_back(currentFromPoint);
  if (!atFanoutEnd) {
    std::optional<FloatPoint> adjustedStartCorner = adjustStartCorner();
    cornerList[0] = currentFromPoint;
    if (adjustedStartCorner) {
      FloatPoint addCorner = calculateAdditionalCorner(currentFromPoint, *adjustedStartCorner, true, angleRestriction);
      cornerList.push_back(addCorner);
      cornerList.push_back(*adjustedStartCorner);
      previousFromPoint = currentFromPoint;
      currentFromPoint = *adjustedStartCorner;
    }
  }
  for (;;) {
    std::vector<NextCorner> nextCorners = calculateNextTraceCorners();
    if (nextCorners.empty()) {
      break;
    }
    for (const NextCorner& currentNextCorner : nextCorners) {
      // Java: currentNextCorner != prevCorner (reference compare); prevCorner is always the
      // current from point here.
      if (!currentNextCorner.isCurrentFromPoint) {
        cornerList.push_back(currentNextCorner.point);
        previousFromPoint = currentFromPoint;
        currentFromPoint = currentNextCorner.point;
      }
    }
  }
  int nextLayer = currentTraceLayer;
  if (layerChanged) {
    currentFromDoorIndex = currentTargetDoorIndex + 1;
    const auto& nextRoom = backtrackArray.at(static_cast<size_t>(currentFromDoorIndex)).nextRoom;
    if (nextRoom != nullptr) {
      nextLayer = nextRoom->getLayer();
    }
  }
  ResultItem result;
  IntPointPtr prevPoint;
  for (const FloatPoint& corner : cornerList) {
    IntPointPtr currentPoint = corner.round();
    if (prevPoint == nullptr || !currentPoint->equals(*prevPoint)) {
      result.corners.push_back(currentPoint);
      prevPoint = currentPoint;
    }
  }
  result.layer = currentTraceLayer;
  currentTraceLayer = nextLayer;
  return result;
}

void FoundConnectionLocator::emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) const {
  if (!sink || intensity <= 0) {
    return;
  }
  for (const BacktrackElement& element : backtrackArray) {
    if (element.nextRoom != nullptr) {
      element.nextRoom->emitDiagnostic(sink, intensity);
    }
    if (auto* drill = fastCast<ExpansionDrill>(element.door.get())) {
      drill->emitDiagnostic(sink, intensity);
    }
  }
}

std::optional<FloatPoint> FoundConnectionLocator::adjustStartCorner() {
  if (currentFromDoorIndex < 0) {
    return std::nullopt;
  }
  const BacktrackElement& currentFromInfo = backtrackArray.at(static_cast<size_t>(currentFromDoorIndex));
  if (currentFromInfo.nextRoom == nullptr) {
    return std::nullopt;
  }
  double shrinkOffset = fastCast<ObstacleExpansionRoom>(currentFromInfo.nextRoom.get()) != nullptr
                            ? ctrl.compensatedTraceHalfWidth[static_cast<size_t>(currentTraceLayer)]
                            : ctrl.getTraceClearanceOffset(currentTraceLayer);
  TileShapePtr shrinkedRoomShape = offsetTile(*currentFromInfo.nextRoom->getShape(), -shrinkOffset);
  if (shrinkedRoomShape->isEmpty() || shrinkedRoomShape->contains(currentFromPoint)) {
    return std::nullopt;
  }
  if (currentFromDoorIndex == 0) {
    if (auto* padDoor = fastCast<TargetItemExpansionDoor>(currentFromInfo.door.get())) {
      if (auto* pin = dynamic_cast<Pin*>(padDoor->item)) {
        TileShapePtr copper = pin->getTileShape(padDoor->treeEntryNo);
        if (copper != nullptr) {
          IntPointPtr clearEnd = padEndWithClearStub(*pin, *copper, *shrinkedRoomShape, currentFromPoint.round(),
                                                     currentTraceLayer, true);
          if (clearEnd != nullptr) {
            currentFromPoint = clearEnd->toFloat();
            previousFromPoint = currentFromPoint;
          }
        }
      }
    }
  }
  return shrinkedRoomShape->nearestPointApprox(currentFromPoint).round()->toFloat();
}

IntPointPtr FoundConnectionLocator::padEndWithClearStub(Pin& pin, const TileShape& copper, const TileShape& shrunkRoom,
                                                        const IntPointPtr& usualEnd, int layer, bool fromPad) {
  if (copper.dimension() < 2 || pin.board == nullptr || shrunkRoom.isEmpty() ||
      !unshovableCopperOverlapsPad(*pin.board, pin, copper, layer, ctrl.netNumber)) {
    return nullptr;
  }
  const int halfWidth = ctrl.traceHalfWidth[static_cast<size_t>(layer)];
  auto clear = [&](const IntPoint& end) -> bool {
    FloatPoint endPoint = end.toFloat();
    FloatPoint corner = shrunkRoom.nearestPointApprox(endPoint).round()->toFloat();
    std::vector<FloatPoint> path;
    if (fromPad) {
      path = {endPoint, calculateAdditionalCorner(endPoint, corner, true, angleRestriction), corner};
    } else {
      FloatPoint add = calculateAdditionalCorner(corner, endPoint, true, angleRestriction);
      if (!shrunkRoom.contains(add)) {
        add = calculateAdditionalCorner(corner, endPoint, false, angleRestriction);
      }
      path = {corner, add, endPoint};
    }
    std::vector<planar::PointPtr> corners;
    for (const FloatPoint& p : path) {
      IntPointPtr rounded = p.round();
      if (corners.empty() || !rounded->equals(*corners.back())) {
        corners.push_back(rounded);
      }
    }
    if (corners.size() < 2) {
      // Shared, not on the stack: the search tree may call shared_from_this on the shape.
      auto box = std::make_shared<const planar::IntBox>(end.x - halfWidth, end.y - halfWidth, end.x + halfWidth,
                                                        end.y + halfWidth);
      return !endBlockedByUnshovableCopper(*pin.board, *box, layer, ctrl.netNumber, ctrl.traceClearanceClassIndex);
    }
    planar::Polyline stub(corners);
    for (int i = 0; i < stub.cornerCount() - 1; i++) {
      TileShapePtr segmentShape = stub.offsetShape(halfWidth, i);
      if (endBlockedByUnshovableCopper(*pin.board, *segmentShape, layer, ctrl.netNumber,
                                       ctrl.traceClearanceClassIndex)) {
        return false;
      }
    }
    return true;
  };
  if (clear(*usualEnd)) {
    return nullptr;
  }
  planar::IntBoxPtr box = copper.boundingBox();
  constexpr int steps = 32;
  double stepX = (box->ur->x - box->ll->x) / static_cast<double>(steps);
  double stepY = (box->ur->y - box->ll->y) / static_cast<double>(steps);
  IntPointPtr best;
  double bestDistance = DBL_MAX;
  for (int i = 1; i < steps; i++) {
    for (int j = 1; j < steps; j++) {
      auto at = std::make_shared<const IntPoint>(static_cast<int>(javaRound(box->ll->x + i * stepX)),
                                                 static_cast<int>(javaRound(box->ll->y + j * stepY)));
      double distance = at->toFloat().distance(usualEnd->toFloat());
      if (distance >= bestDistance || !copper.contains(static_cast<const planar::Point&>(*at)) || !clear(*at)) {
        continue;
      }
      best = at;
      bestDistance = distance;
    }
  }
  if (logger::isTraceEnabled()) {
    logger::trace("pad_end_with_clear_stub pin=" + std::to_string(pin.getId()) + ", layer=" + std::to_string(layer) +
                  ", usual=" + pointToString(usualEnd) + ", result=" + pointToString(best));
  }
  return best;
}

bool FoundConnectionLocator::unshovableCopperOverlapsPad(board::facade::BasicBoard& board, Pin& pin,
                                                         const TileShape& copper, int layer, int netNumber) {
  ShapeSearchTree& defaultTree = board.searchTreeManager->getDefaultTree();
  std::vector<ShapeSearchTree::TreeEntry> treeEntries;
  defaultTree.overlappingTreeEntries(&copper, layer, std::vector<int>{}, treeEntries);
  for (const auto& entry : treeEntries) {
    Item* item = treeEntryItem(entry);
    if (item == nullptr || item == &pin || !item->isTraceObstacle(netNumber, entry.shapeIndexInObject)) {
      continue;
    }
    if (!(dynamic_cast<Pin*>(item) != nullptr || item->isUserFixed() ||
          !(dynamic_cast<Trace*>(item) != nullptr || dynamic_cast<Via*>(item) != nullptr))) {
      continue;
    }
    TileShapePtr shape = item->getTileShape(entry.shapeIndexInObject);
    if (shape != nullptr && shape->intersection(copper)->dimension() >= 2) {
      return true;
    }
  }
  return false;
}

// --- FoundConnectionLocator45Degree ----------------------------------------------------------------

namespace {

FloatPoint roundToInteger(const FloatPoint& point) { return point.round()->toFloat(); }

struct DoorCorners {
  FloatPoint left;
  FloatPoint right;
};

/// The corners of the diagonal corner segment of a door of dimension 1, sorted from left to right.
DoorCorners sortedDoorCorners(const TileShape& doorShape) {
  std::optional<FloatLine> doorLineSegment = doorShape.diagonalCornerSegment();
  if (!doorLineSegment) {
    throwJavaNullPointer("FoundConnectionLocator45Degree: diagonal corner segment of door");
  }
  const FloatLine& seg = *doorLineSegment;
  if (seg.a.x < seg.b.x || (seg.a.x == seg.b.x && seg.a.y <= seg.b.y)) {
    return {seg.a, seg.b};
  }
  return {seg.b, seg.a};
}

bool calcHorizontalFirstFromDoor(const ExpandableObject& fromDoor, const FloatPoint& fromPoint,
                                 const FloatPoint& toPoint) {
  TileShapePtr doorShape = fromDoor.getShape();
  planar::IntBoxPtr fromDoorBox = doorShape->boundingBox();
  if (fromDoor.getDimension() != 1) {
    return fromDoorBox->height() >= fromDoorBox->width();
  }
  DoorCorners c = sortedDoorCorners(*doorShape);
  double doorDx = c.right.x - c.left.x;
  double doorDy = c.right.y - c.left.y;
  double doorMaxWidth = std::max(doorDx, std::abs(doorDy));
  double doorHalfMaxWidth = 0.5 * doorMaxWidth;
  if (fromDoorBox->width() <= doorHalfMaxWidth) {
    return true;
  }
  if (fromDoorBox->height() <= doorHalfMaxWidth) {
    return false;
  }
  double dx = toPoint.x - fromPoint.x;
  double dy = toPoint.y - fromPoint.y;
  bool sameSign = datastructures::signum::of(dx) == datastructures::signum::of(dy);
  if (c.left.y < c.right.y) {
    return sameSign ? std::abs(dx) > std::abs(dy) : std::abs(dx) < std::abs(dy);
  }
  return sameSign ? std::abs(dx) < std::abs(dy) : std::abs(dx) > std::abs(dy);
}

bool calcHorizontalFirstToDoor(const ExpandableObject& toDoor, const FloatPoint& fromPoint, const FloatPoint& toPoint) {
  TileShapePtr doorShape = toDoor.getShape();
  planar::IntBoxPtr fromDoorBox = doorShape->boundingBox();
  if (toDoor.getDimension() != 1) {
    return fromDoorBox->height() <= fromDoorBox->width();
  }
  DoorCorners c = sortedDoorCorners(*doorShape);
  double doorDx = c.right.x - c.left.x;
  double doorDy = c.right.y - c.left.y;
  double doorMaxWidth = std::max(doorDx, std::abs(doorDy));
  double doorHalfMaxWidth = 0.5 * doorMaxWidth;
  if (fromDoorBox->width() <= doorHalfMaxWidth) {
    return false;
  }
  if (fromDoorBox->height() <= doorHalfMaxWidth) {
    return true;
  }
  double dx = toPoint.x - fromPoint.x;
  double dy = toPoint.y - fromPoint.y;
  bool sameSign = datastructures::signum::of(dx) == datastructures::signum::of(dy);
  if (c.left.y < c.right.y) {
    return sameSign ? std::abs(dx) < std::abs(dy) : std::abs(dx) > std::abs(dy);
  }
  return sameSign ? std::abs(dx) > std::abs(dy) : std::abs(dx) < std::abs(dy);
}

}  // namespace

std::vector<FoundConnectionLocator::NextCorner> FoundConnectionLocator45Degree::calculateNextTraceCorners() {
  std::vector<NextCorner> result;
  if (currentToDoorIndex > currentTargetDoorIndex) {
    return result;
  }
  const BacktrackElement& currentFromInfo = backtrackArray.at(static_cast<size_t>(currentToDoorIndex - 1));
  if (currentFromInfo.nextRoom == nullptr) {
    logger::warn("FoundConnectionLocator45Degree.calculate_next_trace_corners: nextRoom is null");
    return result;
  }
  TileShapePtr roomShape = currentFromInfo.nextRoom->getShape();
  int traceHalfwidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(currentTraceLayer)];
  int shrinkOffset = fastCast<ObstacleExpansionRoom>(currentFromInfo.nextRoom.get()) != nullptr
                         ? traceHalfwidth
                         : ctrl.getTraceClearanceOffset(currentTraceLayer);
  int traceHalfwidthAdd = shrinkOffset;
  TileShapePtr shrinkedRoomShape = offsetTile(*roomShape, -shrinkOffset);
  if (!shrinkedRoomShape->isEmpty()) {
    FloatPoint nearestRoomPoint = shrinkedRoomShape->nearestPointApprox(currentFromPoint);
    bool horizontalFirst = calcHorizontalFirstFromDoor(*currentFromInfo.door, currentFromPoint, nearestRoomPoint);
    nearestRoomPoint = roundToInteger(nearestRoomPoint);
    result.push_back({calculateAdditionalCorner(currentFromPoint, nearestRoomPoint, horizontalFirst, angleRestriction)});
    result.push_back({nearestRoomPoint});
    currentFromPoint = nearestRoomPoint;
  } else {
    shrinkedRoomShape = roomShape;
  }
  if (currentToDoorIndex == currentTargetDoorIndex) {
    FloatPoint nearestPoint = roundToInteger(currentTargetShape->nearestPointApprox(currentFromPoint));
    FloatPoint addCorner = calculateAdditionalCorner(currentFromPoint, nearestPoint, true, angleRestriction);
    if (!shrinkedRoomShape->contains(addCorner)) {
      addCorner = calculateAdditionalCorner(currentFromPoint, nearestPoint, false, angleRestriction);
    }
    result.push_back({addCorner});
    result.push_back({nearestPoint});
    ++currentToDoorIndex;
    return result;
  }
  const BacktrackElement& currentToInfo = backtrackArray.at(static_cast<size_t>(currentToDoorIndex));
  auto currentToDoor = std::dynamic_pointer_cast<ExpansionDoor>(currentToInfo.door);
  if (currentToDoor == nullptr) {
    logger::warn("FoundConnectionLocator45Degree.calculate_next_trace_corners: ExpansionDoor expected");
    return result;
  }
  FloatPoint nearestToDoorPoint;
  if (currentToDoor->dimension == 2) {
    TileShapePtr toDoorShape = currentToDoor->getShape();
    TileShapePtr shrinkedToDoorShape = planar::as<TileShape>(toDoorShape->shrink(shrinkOffset));
    nearestToDoorPoint = roundToInteger(shrinkedToDoorShape->nearestPointApprox(currentFromPoint));
  } else {
    std::vector<FloatLine> lineSections = currentToDoor->getSectionSegments(traceHalfwidth);
    if (currentToInfo.sectionNoOfDoor >= static_cast<int>(lineSections.size())) {
      logger::warn("FoundConnectionLocator45Degree.calculate_next_trace_corners: lineSections inconsistent");
      return result;
    }
    const FloatLine& currentLineSection = lineSections[static_cast<size_t>(currentToInfo.sectionNoOfDoor)];
    double sectionLen = currentLineSection.b.distance(currentLineSection.a);
    if (sectionLen <= 2.5 * traceHalfwidthAdd) {
      nearestToDoorPoint = currentLineSection.a.middlePoint(currentLineSection.b);
    } else {
      FloatLine safeLineSection = currentLineSection.shrinkSegment(traceHalfwidthAdd);
      nearestToDoorPoint = safeLineSection.nearestSegmentPoint(currentFromPoint);
    }
    bool nearestToDoorPointOk = true;
    if (currentToInfo.nextRoom != nullptr) {
      planar::SimplexPtr nextRoomShape = currentToInfo.nextRoom->getShape()->toSimplex();
      std::vector<FloatPoint> nearestPoints = nextRoomShape->nearestBorderPointsApprox(nearestToDoorPoint, 2);
      if (nearestPoints.size() >= 2) {
        nearestToDoorPointOk = nearestPoints[1].distance(nearestToDoorPoint) >= traceHalfwidthAdd;
      }
    }
    if (nearestToDoorPointOk) {
      planar::SimplexPtr prevRoomShape = currentFromInfo.nextRoom->getShape()->toSimplex();
      std::vector<FloatPoint> prevNearestPoints = prevRoomShape->nearestBorderPointsApprox(nearestToDoorPoint, 2);
      if (prevNearestPoints.size() >= 2) {
        nearestToDoorPointOk = prevNearestPoints[1].distance(nearestToDoorPoint) >= traceHalfwidthAdd;
      }
    }
    if (!nearestToDoorPointOk) {
      nearestToDoorPoint = currentLineSection.a.middlePoint(currentLineSection.b);
    }
  }
  nearestToDoorPoint = roundToInteger(nearestToDoorPoint);
  bool horizontalFirst = calcHorizontalFirstToDoor(*currentToInfo.door, currentFromPoint, nearestToDoorPoint);
  result.push_back({calculateAdditionalCorner(currentFromPoint, nearestToDoorPoint, horizontalFirst, angleRestriction)});
  result.push_back({nearestToDoorPoint});
  ++currentToDoorIndex;
  return result;
}

// --- FoundConnectionLocatorAnyAngle ----------------------------------------------------------------

namespace {

FloatPoint calcDoorCorner(const ExpandableObject& door,
                          const CompleteExpansionRoom* nextRoom, bool left) {
  CompleteExpansionRoom* fromRoom = door.otherRoom(nextRoom);
  if (fromRoom == nullptr) {
    throwJavaNullPointer("FoundConnectionLocatorAnyAngle: from room of door");
  }
  FloatPoint pole = fromRoom->getShape()->centreOfGravity();
  TileShapePtr currentToDoorShape = door.getShape();
  int cornerNo = left ? currentToDoorShape->indexOfLeftMostCorner(pole) : currentToDoorShape->indexOfRightMostCorner(pole);
  return currentToDoorShape->cornerApprox(cornerNo);
}

std::optional<FloatPoint> rightLeftTangentialPoint(const FloatPoint& fromPoint, const FloatPoint& toPoint,
                                                   const FloatPoint& center, double dist) {
  std::optional<FloatPoint> currentTangentialPoint = fromPoint.rightTangentialPoint(center, dist);
  if (!currentTangentialPoint) {
    return std::nullopt;
  }
  FloatLine firstLine(fromPoint, *currentTangentialPoint);
  currentTangentialPoint = toPoint.leftTangentialPoint(center, dist);
  if (!currentTangentialPoint) {
    return std::nullopt;
  }
  FloatLine secondLine(toPoint, *currentTangentialPoint);
  return firstLine.intersection(secondLine);
}

std::optional<FloatPoint> leftRightTangentialPoint(const FloatPoint& fromPoint, const FloatPoint& toPoint,
                                                   const FloatPoint& center, double dist) {
  std::optional<FloatPoint> currentTangentialPoint = fromPoint.leftTangentialPoint(center, dist);
  if (!currentTangentialPoint) {
    return std::nullopt;
  }
  FloatLine firstLine(fromPoint, *currentTangentialPoint);
  currentTangentialPoint = toPoint.rightTangentialPoint(center, dist);
  if (!currentTangentialPoint) {
    return std::nullopt;
  }
  FloatLine secondLine(toPoint, *currentTangentialPoint);
  return firstLine.intersection(secondLine);
}

const FloatPoint& requireCorner(const std::optional<FloatPoint>& p) {
  if (!p) {
    throwJavaNullPointer("FoundConnectionLocatorAnyAngle: door corner");
  }
  return *p;
}

}  // namespace

std::optional<FloatPoint> FoundConnectionLocatorAnyAngle::rightTurnNextCorner(const FloatPoint& fromCorner,
                                                                              double dist, const FloatPoint& toCorner,
                                                                              const FloatPoint& nextCorner,
                                                                              bool& returnedFromCorner) {
  returnedFromCorner = false;
  std::optional<FloatPoint> currentTangentialPoint = fromCorner.leftTangentialPoint(toCorner, dist);
  if (!currentTangentialPoint) {
    logger::warn("FoundConnectionLocator.right_turn_next_corner: left tangential point is null");
    returnedFromCorner = true;
    return fromCorner;
  }
  const FloatLine firstLine(fromCorner, *currentTangentialPoint);
  currentTangentialPoint = toCorner.rightTangentialPoint(nextCorner, 2 * dist + cTolerance);
  if (!currentTangentialPoint) {
    logger::warn("FoundConnectionLocator.right_turn_next_corner: right tangential point is null");
    returnedFromCorner = true;
    return fromCorner;
  }
  FloatLine secondLine(toCorner, *currentTangentialPoint);
  secondLine = secondLine.translate(dist);
  return firstLine.intersection(secondLine);
}

std::optional<FloatPoint> FoundConnectionLocatorAnyAngle::leftTurnNextCorner(const FloatPoint& fromCorner,
                                                                             double dist, const FloatPoint& toCorner,
                                                                             const FloatPoint& nextCorner,
                                                                             bool& returnedFromCorner) {
  returnedFromCorner = false;
  std::optional<FloatPoint> currentTangentialPoint = fromCorner.rightTangentialPoint(toCorner, dist);
  if (!currentTangentialPoint) {
    logger::warn("FoundConnectionLocator.left_turn_next_corner: right tangential point is null");
    returnedFromCorner = true;
    return fromCorner;
  }
  const FloatLine firstLine(fromCorner, *currentTangentialPoint);
  currentTangentialPoint = toCorner.leftTangentialPoint(nextCorner, 2 * dist + cTolerance);
  if (!currentTangentialPoint) {
    returnedFromCorner = true;
    return fromCorner;
  }
  FloatLine secondLine(toCorner, *currentTangentialPoint);
  secondLine = secondLine.translate(-dist);
  return firstLine.intersection(secondLine);
}

std::vector<FoundConnectionLocator::NextCorner> FoundConnectionLocatorAnyAngle::calculateNextTraceCorners() {
  std::vector<NextCorner> result;
  if (currentToDoorIndex >= currentTargetDoorIndex) {
    if (currentToDoorIndex == currentTargetDoorIndex) {
      FloatPoint nearestPoint = currentTargetShape->nearestPoint(currentFromPoint.round())->toFloat();
      ++currentToDoorIndex;
      result.push_back({nearestPoint});
    }
    return result;
  }
  double traceHalfwidthExact = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(currentTraceLayer)];
  double traceHalfwidthMax = ctrl.getTraceClearanceOffset(currentTraceLayer);
  const double traceHalfwidthMiddle = traceHalfwidthExact + cTolerance;
  auto doorCorner = [this](int index, bool left) {
    const BacktrackElement& info = backtrackArray.at(static_cast<size_t>(index));
    return calcDoorCorner(*info.door, info.nextRoom.get(), left);
  };
  const FloatPoint fromPoint = currentFromPoint;
  std::optional<FloatPoint> doorLeftCorner = doorCorner(currentToDoorIndex, true);
  std::optional<FloatPoint> doorRightCorner = doorCorner(currentToDoorIndex, false);
  if (fromPoint.sideOf(*doorLeftCorner, *doorRightCorner) != Side::ON_THE_RIGHT) {
    if (fromPoint.scalarProduct(previousFromPoint, *doorLeftCorner) >= 0) {
      doorLeftCorner.reset();
    }
    if (fromPoint.scalarProduct(previousFromPoint, *doorRightCorner) >= 0) {
      doorRightCorner.reset();
    }
    if (!doorLeftCorner && !doorRightCorner) {
      ++currentToDoorIndex;
      result.push_back({currentFromPoint, true});
      return result;
    }
  }
  bool endOfTrace = false;
  std::optional<FloatPoint> leftTangentPoint;
  std::optional<FloatPoint> rightTangentPoint;
  int newDoorInd = currentToDoorIndex;
  int leftInd = newDoorInd;
  int rightInd = newDoorInd;
  int currentDoorInd = currentToDoorIndex + 1;
  std::optional<FloatPoint> resultCorner;
  bool resultIsFromPoint = false;
  for (;;) {
    leftTangentPoint = doorLeftCorner ? fromPoint.rightTangentialPoint(*doorLeftCorner, traceHalfwidthMax)
                                      : std::optional<FloatPoint>();
    if (doorLeftCorner && !leftTangentPoint) {
      logger::warn("FoundConnectionLocator.calculate_next_trace_corner: left tangent point is null");
      leftTangentPoint = doorLeftCorner;
    }
    rightTangentPoint = doorRightCorner ? fromPoint.leftTangentialPoint(*doorRightCorner, traceHalfwidthMax)
                                        : std::optional<FloatPoint>();
    if (doorRightCorner && !rightTangentPoint) {
      logger::warn("FoundConnectionLocator.calculate_next_trace_corner: right tangent point is null");
      rightTangentPoint = doorRightCorner;
    }
    if (leftTangentPoint && rightTangentPoint &&
        rightTangentPoint->sideOf(fromPoint, *leftTangentPoint) != Side::ON_THE_RIGHT) {
      double leftCornerDistance = doorLeftCorner->distance(fromPoint);
      double rightCornerDistance = doorRightCorner->distance(fromPoint);
      if (leftCornerDistance <= rightCornerDistance) {
        newDoorInd = leftInd;
        resultCorner =
            leftTurnNextCorner(fromPoint, traceHalfwidthMax, *doorLeftCorner, *doorRightCorner, resultIsFromPoint);
      } else {
        newDoorInd = rightInd;
        resultCorner =
            rightTurnNextCorner(fromPoint, traceHalfwidthMax, *doorRightCorner, *doorLeftCorner, resultIsFromPoint);
      }
      break;
    }
    if (currentDoorInd >= currentTargetDoorIndex) {
      endOfTrace = true;
      break;
    }
    std::optional<FloatPoint> nextLeftCorner = doorCorner(currentDoorInd, true);
    std::optional<FloatPoint> nextRightCorner = doorCorner(currentDoorInd, false);
    if (fromPoint.sideOf(*nextLeftCorner, *nextRightCorner) != Side::ON_THE_RIGHT) {
      if (!doorLeftCorner && fromPoint.scalarProduct(previousFromPoint, *nextLeftCorner) >= 0) {
        nextLeftCorner.reset();
      }
      if (!doorRightCorner && fromPoint.scalarProduct(previousFromPoint, *nextRightCorner) >= 0) {
        nextRightCorner.reset();
      }
      if (!nextLeftCorner && !nextRightCorner) {
        logger::warn("FoundConnectionLocator.calculate_next_trace_corner: next door passed unexpected");
        ++currentToDoorIndex;
        result.push_back({currentFromPoint, true});
        return result;
      }
    }
    if (doorLeftCorner && doorRightCorner) {
      if (requireCorner(nextLeftCorner).sideOf(fromPoint, *doorRightCorner) == Side::ON_THE_RIGHT) {
        newDoorInd = rightInd + 1;
        resultCorner =
            rightTurnNextCorner(fromPoint, traceHalfwidthMax, *doorRightCorner, *nextLeftCorner, resultIsFromPoint);
        break;
      }
      if (requireCorner(nextRightCorner).sideOf(fromPoint, *doorLeftCorner) == Side::ON_THE_LEFT) {
        newDoorInd = leftInd + 1;
        resultCorner =
            leftTurnNextCorner(fromPoint, traceHalfwidthMax, *doorLeftCorner, *nextRightCorner, resultIsFromPoint);
        break;
      }
    }
    bool visabilityRangeGetsSmallerOnTheRightSide = !doorRightCorner;
    if (doorRightCorner && requireCorner(nextRightCorner).sideOf(fromPoint, *doorRightCorner) != Side::ON_THE_RIGHT) {
      std::optional<FloatPoint> currentTangentialPoint =
          fromPoint.leftTangentialPoint(*nextRightCorner, traceHalfwidthMax);
      if (currentTangentialPoint) {
        FloatLine checkLine(fromPoint, *currentTangentialPoint);
        if (checkLine.segmentDistance(*doorRightCorner) >= traceHalfwidthMax) {
          visabilityRangeGetsSmallerOnTheRightSide = true;
        }
      }
    }
    if (visabilityRangeGetsSmallerOnTheRightSide) {
      doorRightCorner = nextRightCorner;
      rightInd = currentDoorInd;
    }
    bool visabilityRangeGetsSmallerOnTheLeftSide = !doorLeftCorner;
    if (doorLeftCorner && requireCorner(nextLeftCorner).sideOf(fromPoint, *doorLeftCorner) != Side::ON_THE_LEFT) {
      std::optional<FloatPoint> currentTangentialPoint =
          fromPoint.rightTangentialPoint(*nextLeftCorner, traceHalfwidthMax);
      if (currentTangentialPoint) {
        FloatLine checkLine(fromPoint, *currentTangentialPoint);
        if (checkLine.segmentDistance(*doorLeftCorner) >= traceHalfwidthMax) {
          visabilityRangeGetsSmallerOnTheLeftSide = true;
        }
      }
    }
    if (visabilityRangeGetsSmallerOnTheLeftSide) {
      doorLeftCorner = nextLeftCorner;
      leftInd = currentDoorInd;
    }
    ++currentDoorInd;
  }
  if (endOfTrace) {
    FloatPoint nearestPoint = currentTargetShape->nearestPoint(fromPoint.round())->toFloat();
    resultCorner = nearestPoint;
    resultIsFromPoint = false;
    if (leftTangentPoint && nearestPoint.sideOf(fromPoint, *leftTangentPoint) == Side::ON_THE_LEFT) {
      newDoorInd = leftInd + 1;
      FloatPoint targetRightCorner =
          currentTargetShape->cornerApprox(currentTargetShape->indexOfRightMostCorner(fromPoint));
      std::optional<FloatPoint> currentCorner =
          rightLeftTangentialPoint(fromPoint, targetRightCorner, requireCorner(doorLeftCorner), traceHalfwidthMax);
      if (currentCorner) {
        resultCorner = currentCorner;
        endOfTrace = false;
      }
    } else if (rightTangentPoint && nearestPoint.sideOf(fromPoint, *rightTangentPoint) == Side::ON_THE_RIGHT) {
      FloatPoint targetLeftCorner =
          currentTargetShape->cornerApprox(currentTargetShape->indexOfLeftMostCorner(fromPoint));
      newDoorInd = rightInd + 1;
      std::optional<FloatPoint> currentCorner =
          leftRightTangentialPoint(fromPoint, targetLeftCorner, requireCorner(doorRightCorner), traceHalfwidthMax);
      if (currentCorner) {
        resultCorner = currentCorner;
        endOfTrace = false;
      }
    }
  }
  if (endOfTrace) {
    newDoorInd = currentTargetDoorIndex;
  }
  int checkFromDoorIndex = std::max(currentToDoorIndex - 5, currentFromDoorIndex + 1);
  if (checkFromDoorIndex < newDoorInd && !resultCorner) {
    throwJavaNullPointer("FoundConnectionLocatorAnyAngle: result corner");
  }
  std::optional<FloatPoint> correctedResult;
  int correctedDoorInd = 0;
  for (int i = checkFromDoorIndex; i < newDoorInd; i++) {
    FloatLine checkLine(fromPoint, *resultCorner);
    FloatPoint currentLeftCorner = doorCorner(i, true);
    double currentDistance = checkLine.segmentDistance(currentLeftCorner);
    if (std::abs(currentDistance) < traceHalfwidthMiddle) {
      std::optional<FloatPoint> currentCorrectedResult =
          rightLeftTangentialPoint(checkLine.a, checkLine.b, currentLeftCorner, traceHalfwidthMax);
      if (currentCorrectedResult) {
        if (!correctedResult || currentCorrectedResult->sideOf(fromPoint, *correctedResult) == Side::ON_THE_RIGHT) {
          correctedDoorInd = i;
          correctedResult = currentCorrectedResult;
        }
      }
    }
    FloatPoint currentRightCorner = doorCorner(i, false);
    currentDistance = checkLine.segmentDistance(currentRightCorner);
    if (std::abs(currentDistance) < traceHalfwidthMiddle) {
      std::optional<FloatPoint> currentCorrectedResult =
          leftRightTangentialPoint(checkLine.a, checkLine.b, currentRightCorner, traceHalfwidthMax);
      if (currentCorrectedResult) {
        if (!correctedResult || currentCorrectedResult->sideOf(fromPoint, *correctedResult) == Side::ON_THE_LEFT) {
          correctedDoorInd = i;
          correctedResult = currentCorrectedResult;
        }
      }
    }
  }
  if (correctedResult) {
    resultCorner = correctedResult;
    resultIsFromPoint = false;
    newDoorInd = std::max(correctedDoorInd, currentToDoorIndex);
  }
  currentToDoorIndex = newDoorInd;
  if (resultCorner && !resultIsFromPoint) {
    result.push_back({*resultCorner});
  }
  return result;
}

}  // namespace freerouting::autoroute::path
