// Port of app.freerouting.autoroute.maze.MazeSearchEngine

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/maze/MazeSearchEngine.hpp"

#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/autoroute/drill/DrillPage.hpp"
#include "freerouting/autoroute/drill/DrillPageArray.hpp"
#include "freerouting/autoroute/drill/ExpansionDrill.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/autoroute/maze/MazeTraceShover.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/settings/RouterSettings.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <unordered_set>

namespace freerouting::autoroute::maze {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::model::items::ItemSet;
using expansion::CompleteExpansionRoom;
using expansion::CompleteFreeSpaceExpansionRoom;
using expansion::ExpandableObject;
using expansion::ExpandableObjectPtr;
using expansion::ExpansionDoor;
using expansion::ExpansionDoorPtr;
using expansion::ObstacleExpansionRoom;
using expansion::TargetItemExpansionDoor;
using logger = freerouting::logger::FRLogger;
using Ctx = FailureReason::FailureContext;

namespace {

std::shared_ptr<CompleteExpansionRoom> completePtr(CompleteExpansionRoom* room) {
  if (room == nullptr) return nullptr;
  return std::dynamic_pointer_cast<CompleteExpansionRoom>(room->shared_from_this());
}

std::string boundsString(const planar::IntBox& bounds) {
  return "[(" + std::to_string(bounds.ll->x) + "," + std::to_string(bounds.ll->y) + ")..(" +
         std::to_string(bounds.ur->x) + "," + std::to_string(bounds.ur->y) + ")]";
}

void reduceTraceShapesAtTiePins(const ItemSet& itemList, int ownNetNo,
                                board::searchtree::ShapeSearchTree& autorouteTree) {
  for (Item* currentItem : itemList) {
    auto* currentTiePin = dynamic_cast<board::model::items::Pin*>(currentItem);
    if (currentTiePin != nullptr && currentItem->netCount() > 1) {
      ItemSet pinContacts = currentItem->getNormalContacts();
      for (Item* currentContact : pinContacts) {
        auto* trace = dynamic_cast<board::model::trace::PolylineTrace*>(currentContact);
        if (trace == nullptr || currentContact->containsNet(ownNetNo)) {
          continue;
        }
        autorouteTree.reduceTraceShapeAtTiePin(*currentTiePin, *trace);
      }
    }
  }
}

/// Java segmentProjection. Java compares FloatPoint references; value equality is equivalent here
/// (a projection equal in value to a corner of toSegment yields that corner either way).
std::optional<planar::FloatLine> segmentProjection(const planar::FloatLine& fromSegment,
                                                   const planar::FloatLine& toSegment) {
  planar::FloatLine checkSegment = fromSegment.adjustDirection(toSegment);
  std::optional<planar::FloatLine> firstProjection = toSegment.segmentProjection(checkSegment);
  std::optional<planar::FloatLine> secondProjection = toSegment.segmentProjection2(checkSegment);
  if (firstProjection && secondProjection) {
    auto same = [](const planar::FloatPoint& p, const planar::FloatPoint& q) { return p.x == q.x && p.y == q.y; };
    planar::FloatPoint resultA;
    if (same(firstProjection->a, toSegment.a) || same(secondProjection->a, toSegment.a)) {
      resultA = toSegment.a;
    } else if (firstProjection->a.distanceSquare(toSegment.a) <= secondProjection->a.distanceSquare(toSegment.a)) {
      resultA = firstProjection->a;
    } else {
      resultA = secondProjection->a;
    }
    planar::FloatPoint resultB;
    if (same(firstProjection->b, toSegment.b) || same(secondProjection->b, toSegment.b)) {
      resultB = toSegment.b;
    } else if (firstProjection->b.distanceSquare(toSegment.b) <= secondProjection->b.distanceSquare(toSegment.b)) {
      resultB = firstProjection->b;
    } else {
      resultB = secondProjection->b;
    }
    return planar::FloatLine(resultA, resultB);
  }
  if (firstProjection) {
    return firstProjection;
  }
  return secondProjection;
}

planar::FloatPoint middleOf(const std::optional<planar::FloatLine>& line) {
  if (!line) throwJavaNullPointer("MazeListElement.shapeEntry");
  return line->a.middlePoint(line->b);
}

double resolutionUm(const board::facade::RoutingBoard& board) {
  return board.communication->getResolution(board::model::structure::Unit::UM);
}

}  // namespace

MazeSearchEngine::MazeSearchEngine(AutorouteEngine& autorouteEngine, AutorouteControl& ctrl)
    : autorouteEngine(autorouteEngine),
      ctrl(ctrl),
      destinationDistance(ctrl.traceCosts, ctrl.layerActive, ctrl.minNormalViaCost, ctrl.minCheapViaCost),
      searchTree(autorouteEngine.autorouteSearchTree),
      randomGenerator(ctrl.ripupCosts),
      fanoutDiagnostics(ctrl),
      expansionEngine_(std::make_unique<MazeExpansionEngine>(*this)),
      ripupResolver_(std::make_unique<MazeRipupResolver>(*this)) {}

MazeSearchEngine::~MazeSearchEngine() = default;

std::unique_ptr<MazeSearchEngine> MazeSearchEngine::create(const ItemSet& startItems, const ItemSet& destinationItems,
                                                           AutorouteEngine& autorouteDatabase, AutorouteControl& ctrl) {
  auto newInstance = std::make_unique<MazeSearchEngine>(autorouteDatabase, ctrl);
  newInstance->initialized_ = newInstance->init(startItems, destinationItems);
  return newInstance;
}

std::unique_ptr<MazeSearchEngine> MazeSearchEngine::getInstance(const ItemSet& startItems,
                                                                const ItemSet& destinationItems,
                                                                AutorouteEngine& autorouteDatabase,
                                                                AutorouteControl& ctrl) {
  std::unique_ptr<MazeSearchEngine> newInstance = create(startItems, destinationItems, autorouteDatabase, ctrl);
  return newInstance->initialized_ ? std::move(newInstance) : nullptr;
}

bool MazeSearchEngine::addToExpansionList(MazeListElement element) {
  if (ctrl.isFanout && !ctrl.ignoreEscapeWindow && ctrl.fanoutStartPinCenter != nullptr) {
    planar::FloatPoint pinCenterFloat = ctrl.fanoutStartPinCenter->toFloat();
    bool onStartLayer = element.nextRoom != nullptr && element.nextRoom->getLayer() == ctrl.fanoutStartPinLayer;
    const auto* fanout = ctrl.settings->fanout ? &*ctrl.settings->fanout : nullptr;
    if (onStartLayer) {
      double maxLen = fanout != nullptr && fanout->maxEscapeLengthMm ? *fanout->maxEscapeLengthMm * 1000.0 : 3000.0;
      double resolution = resolutionUm(*autorouteEngine.board);
      planar::FloatPoint entryPoint = middleOf(element.shapeEntry);
      double dist = entryPoint.distance(pinCenterFloat);
      if (dist > maxLen * resolution) {
        return false;
      }
    }
    if (auto* drill = dynamic_cast<drill::ExpansionDrill*>(element.door.get())) {
      double minLen = fanout != nullptr && fanout->minEscapeLengthMm ? *fanout->minEscapeLengthMm * 1000.0 : 500.0;
      double resolution = resolutionUm(*autorouteEngine.board);
      double drillDist = drill->location->toFloat().distance(pinCenterFloat);
      if (drillDist < minLen * resolution) {
        return false;
      }
    }
  }
  return mazeExpansionList.insert(std::move(element)).second;
}

std::string MazeSearchEngine::describeExpandable(const ExpandableObject* door) {
  if (door == nullptr) {
    return "null";
  }
  std::string sectionCount;
  try {
    sectionCount = std::to_string(door->mazeSearchElementCount());
  } catch (const std::exception&) {
    sectionCount = "uninitialized";
  }
  if (auto* targetDoor = dynamic_cast<const TargetItemExpansionDoor*>(door)) {
    return "TargetItemExpansionDoor/item=" + std::to_string(targetDoor->item->getId()) +
           "/tree_entry=" + std::to_string(targetDoor->treeEntryNo) + "/dim=" + std::to_string(door->getDimension()) +
           "/sections=" + sectionCount;
  }
  if (auto* drill = dynamic_cast<const drill::ExpansionDrill*>(door)) {
    return "ExpansionDrill/location=" + drill->location->toString() + "/layers=" + std::to_string(drill->firstLayer) +
           "-" + std::to_string(drill->lastLayer) + "/dim=" + std::to_string(door->getDimension()) +
           "/sections=" + sectionCount;
  }
  std::string name = dynamic_cast<const ExpansionDoor*>(door) != nullptr ? "ExpansionDoor" : "DrillPage";
  return name + "/bounds=" + boundsString(*door->getShape()->boundingBox()) +
         "/dim=" + std::to_string(door->getDimension()) + "/sections=" + sectionCount;
}

std::string MazeSearchEngine::describeRoom(const CompleteExpansionRoom* room) {
  if (room == nullptr) {
    return "null";
  }
  std::string name = dynamic_cast<const ObstacleExpansionRoom*>(room) != nullptr ? "ObstacleExpansionRoom"
                                                                                 : "CompleteFreeSpaceExpansionRoom";
  return name + "/layer=" + std::to_string(room->getLayer()) + "/bounds=" +
         boundsString(*room->getShape()->boundingBox());
}

std::optional<MazeSearchEngine::Result> MazeSearchEngine::findConnection() {
  while (occupyNextElement()) {
  }
  if (destinationDoor_ == nullptr) {
    if (!failureReason_) {
      failureReason_ = classifyExhaustedFailure();
    }
    return std::nullopt;
  }
  return Result{destinationDoor_, sectionNoOfDestinationDoor_};
}

FailureReason MazeSearchEngine::classifyExhaustedFailure() const {
  if (!ctrl.ripupAllowed && obstacleRoomsBlockedByRipupDisabled > 0 && rippableRoomsAccepted == 0) {
    return FailureReason(FailureReason::FailureType::RIPUP_DISALLOWED,
                         "Path blocked by existing traces or vias while rip-up is disabled for net #" +
                             std::to_string(ctrl.netNumber) + ".",
                         Ctx{ctrl.netNumber, std::nullopt, std::nullopt, std::nullopt,
                             obstacleRoomsBlockedByRipupDisabled});
  }
  if (viaExpansionAttempts > 0 && viaExpansionSuccesses == 0 && ctrl.layerCount > 1) {
    return FailureReason(FailureReason::FailureType::VIA_PLACEMENT_BLOCKED,
                         "Via placement exhausted; no via could be placed at any attempted location (all"
                         " candidate via layers failed DRC or via-mask checks).",
                         Ctx{ctrl.netNumber, std::nullopt, viaExpansionAttempts, std::nullopt, std::nullopt});
  }
  if (obstacleRoomsBlockedByProtectedOrFixed > 0 && rippableRoomsAccepted == 0) {
    return FailureReason(FailureReason::FailureType::RIPUP_BLOCKED,
                         "Path blocked by unrippable or protected obstacles (fixed items, keepouts, or"
                         " rip-up-protected nets) for net #" +
                             std::to_string(ctrl.netNumber) + ".",
                         Ctx{ctrl.netNumber, std::nullopt, std::nullopt, std::nullopt,
                             obstacleRoomsBlockedByProtectedOrFixed});
  }
  return FailureReason(
      FailureReason::FailureType::CLEARANCE_WALKED_EXHAUSTED,
      "Maze expansion list exhausted; no DRC-legal path to destination found for net #" +
          std::to_string(ctrl.netNumber),
      Ctx{ctrl.netNumber, std::nullopt,
          viaExpansionAttempts > 0 ? std::optional<int>(viaExpansionAttempts) : std::nullopt, std::nullopt,
          std::nullopt});
}

bool MazeSearchEngine::occupyNextElement() {
  if (destinationDoor_ != nullptr) {
    return false;
  }
  std::optional<MazeListElement> listElementOpt;
  MazeSearchElement* currentDoorSection = nullptr;
  bool nextElementFound = false;
  while (!mazeExpansionList.empty()) {
    if (autorouteEngine.isStopRequested()) {
      failureReason_ = FailureReason(FailureReason::FailureType::TIME_LIMIT_EXCEEDED,
                                     "Maze expansion stopped by thread request; net #" +
                                         std::to_string(ctrl.netNumber) + " did not reach destination",
                                     Ctx{ctrl.netNumber, std::nullopt, std::nullopt, std::nullopt, std::nullopt});
      return false;
    }
    auto it = mazeExpansionList.begin();
    listElementOpt = std::move(mazeExpansionList.extract(it).value());
    int currentSectionNo = listElementOpt->sectionNoOfDoor;
    currentDoorSection = &listElementOpt->door->getMazeSearchElement(currentSectionNo);
    if (!currentDoorSection->isOccupied) {
      if (currentDoorSection->backtrackDoor != nullptr && closesBacktrackCycle(*listElementOpt, *currentDoorSection)) {
        continue;
      }
      nextElementFound = true;
      break;
    }
  }
  if (!nextElementFound) {
    if (ctrl.isFanout && firstPlaneDrill_) {
      destinationDoor_ = firstPlaneDrill_->door;
      sectionNoOfDestinationDoor_ = firstPlaneDrill_->sectionNoOfDoor;
    }
    return false;
  }
  const MazeListElement& listElement = *listElementOpt;
  currentDoorSection->backtrackDoor = listElement.backtrackDoor;
  currentDoorSection->sectionNoOfBacktrackDoor = listElement.sectionNoOfBacktrackDoor;
  currentDoorSection->roomRipped = listElement.roomRipped;
  currentDoorSection->ripupCost = listElement.ripupCost;
  currentDoorSection->adjustment = listElement.adjustment;
  if (dynamic_cast<drill::DrillPage*>(listElement.door.get()) != nullptr) {
    expansionEngine_->expandToDrillsOfPage(listElement);
    return true;
  }
  if (auto* currentDoor = dynamic_cast<TargetItemExpansionDoor*>(listElement.door.get())) {
    if (currentDoor->isDestinationDoor()) {
      destinationDoor_ = listElement.door;
      sectionNoOfDestinationDoor_ = listElement.sectionNoOfDoor;
      return false;
    }
  }
  bool doorIsDrill = dynamic_cast<drill::ExpansionDrill*>(listElement.door.get()) != nullptr;
  bool backtrackIsDrill = dynamic_cast<drill::ExpansionDrill*>(listElement.backtrackDoor.get()) != nullptr;
  if (ctrl.isFanout && doorIsDrill && backtrackIsDrill && fanoutMayStopAt(listElement)) {
    const MazeListElement& end =
        firstPlaneDrill_ && isFarFromFirstPlaneDrill(listElement) ? *firstPlaneDrill_ : listElement;
    destinationDoor_ = end.door;
    sectionNoOfDestinationDoor_ = end.sectionNoOfDoor;
    return false;
  }
  if (ctrl.viasAllowed && doorIsDrill && !backtrackIsDrill) {
    expansionEngine_->expandToOtherLayers(listElement);
  }
  if (listElement.nextRoom != nullptr) {
    if (!expandToRoomDoors(listElement)) {
      return true;
    }
  }
  currentDoorSection->isOccupied = true;
  return true;
}

bool MazeSearchEngine::fanoutMayStopAt(const MazeListElement& listElement) {
  auto* drill = dynamic_cast<drill::ExpansionDrill*>(listElement.door.get());
  int layer = drill->firstLayer + listElement.sectionNoOfDoor;
  if (ctrl.layerActive[static_cast<size_t>(layer)]) {
    return true;
  }
  if (autorouteEngine.board->layerStructure->layers[static_cast<size_t>(layer)].isSignal) {
    return false;
  }
  board::actions::ItemSelectionFilter filter{board::actions::ItemSelectionFilter::SelectableChoices::CONDUCTION};
  for (Item* item : autorouteEngine.board->pickItems(drill->location, layer, &filter)) {
    if (item->containsNet(ctrl.netNumber)) {
      return true;
    }
  }
  auto* fromDrill = dynamic_cast<drill::ExpansionDrill*>(listElement.backtrackDoor.get());
  int fromLayer = fromDrill->firstLayer + listElement.sectionNoOfBacktrackDoor;
  if (!firstPlaneDrill_ && everyViaThroughPlaneReachesAnActiveLayer(fromLayer, layer)) {
    firstPlaneDrill_ = listElement;
  }
  return false;
}

bool MazeSearchEngine::isFarFromFirstPlaneDrill(const MazeListElement& listElement) const {
  if (listElement.door == firstPlaneDrill_->door) {
    return false;
  }
  const auto* fanout = ctrl.settings->fanout ? &*ctrl.settings->fanout : nullptr;
  double maxEscapeLengthUm =
      fanout != nullptr && fanout->maxEscapeLengthMm ? *fanout->maxEscapeLengthMm * 1000.0 : 3000.0;
  double resolution = resolutionUm(*autorouteEngine.board);
  planar::FloatPoint end = dynamic_cast<drill::ExpansionDrill&>(*listElement.door).location->toFloat();
  planar::FloatPoint plane = dynamic_cast<drill::ExpansionDrill&>(*firstPlaneDrill_->door).location->toFloat();
  return end.distance(plane) > maxEscapeLengthUm * resolution;
}

bool MazeSearchEngine::everyViaThroughPlaneReachesAnActiveLayer(int fromLayer, int planeLayer) const {
  int low = std::min(fromLayer, planeLayer);
  int high = std::max(fromLayer, planeLayer);
  bool spanningViaFound = false;
  for (const AutorouteControl::ViaMask& via : ctrl.viaInfos) {
    if (via.fromLayer > low || via.toLayer < high) {
      continue;
    }
    spanningViaFound = true;
    bool reaches = false;
    for (int i = via.fromLayer; i <= via.toLayer; i++) {
      if (i != fromLayer && ctrl.layerActive[static_cast<size_t>(i)]) {
        reaches = true;
        break;
      }
    }
    if (!reaches) {
      return false;
    }
  }
  return spanningViaFound;
}

bool MazeSearchEngine::closesBacktrackCycle(const MazeListElement& listElement, const MazeSearchElement& section) {
  std::unordered_set<const MazeSearchElement*> visited;
  ExpandableObject* door = listElement.backtrackDoor.get();
  int sectionNo = listElement.sectionNoOfBacktrackDoor;
  while (door != nullptr) {
    const MazeSearchElement& current =
        door->getMazeSearchElement(std::min(sectionNo, door->mazeSearchElementCount() - 1));
    if (&current == &section) {
      return true;
    }
    if (!visited.insert(&current).second) {
      return false;
    }
    door = current.backtrackDoor.get();
    sectionNo = current.sectionNoOfBacktrackDoor;
  }
  return false;
}

bool MazeSearchEngine::expandToRoomDoors(const MazeListElement& listElement) {
  CompleteExpansionRoom& nextRoom = *listElement.nextRoom;
  int layerIndex = nextRoom.getLayer();
  bool layerActive = ctrl.layerActive[static_cast<size_t>(layerIndex)];
  if (!layerActive) {
    if (autorouteEngine.board->layerStructure->layers[static_cast<size_t>(layerIndex)].isSignal) {
      return true;
    }
  }
  double halfWidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(layerIndex)];
  bool currentDoorIsSmall = false;
  if (auto* currentDoor = dynamic_cast<ExpansionDoor*>(listElement.door.get())) {
    double halfWidthAdd = halfWidth + AutorouteEngine::TRACE_WIDTH_TOLERANCE;
    if (ctrl.withNeckdown) {
      double neckDownHalfWidth = checkNeckDownAtDestPin(nextRoom);
      if (neckDownHalfWidth > 0) {
        halfWidthAdd = std::min(halfWidthAdd, neckDownHalfWidth);
        halfWidth = halfWidthAdd;
      }
    }
    currentDoorIsSmall = doorIsSmall(*currentDoor, 2 * halfWidthAdd);
  }
  autorouteEngine.completeNeighbourRooms(nextRoom);
  planar::FloatPoint shapeEntryMiddle = middleOf(listElement.shapeEntry);
  if (ctrl.withNeckdown) {
    if (auto* door = dynamic_cast<TargetItemExpansionDoor*>(listElement.door.get())) {
      if (auto* pin = dynamic_cast<board::model::items::Pin*>(door->item)) {
        double neckdownHalfWidth = pin->getTraceNeckdownHalfwidth(layerIndex);
        if (neckdownHalfWidth > 0) {
          halfWidth = std::min(halfWidth, neckdownHalfWidth);
        }
      }
    }
  }
  bool nextRoomIsThick = true;
  if (auto* room = dynamic_cast<ObstacleExpansionRoom*>(&nextRoom)) {
    nextRoomIsThick = roomShapeIsThick(*room);
  } else {
    planar::TileShapePtr nextRoomShape = nextRoom.getShape();
    if (nextRoomShape->minWidth() < 2 * halfWidth) {
      nextRoomIsThick = false;
    } else if (!listElement.alreadyChecked && listElement.door->getDimension() == 1 && !currentDoorIsSmall) {
      std::vector<planar::FloatPoint> nearestPoints = nextRoomShape->nearestBorderPointsApprox(shapeEntryMiddle, 2);
      if (nearestPoints.size() < 2) {
        logger::warn("MazeSearchEngine.expand_to_room_doors: nearestPoints.length == 2 expected");
        nextRoomIsThick = false;
      } else {
        double currentDistance = nearestPoints[1].distance(shapeEntryMiddle);
        nextRoomIsThick = currentDistance > halfWidth + 1;
      }
    }
  }
  if (!layerActive) {
    if (auto* drill = dynamic_cast<drill::ExpansionDrill*>(listElement.door.get())) {
      board::actions::ItemSelectionFilter filter{board::actions::ItemSelectionFilter::SelectableChoices::CONDUCTION};
      ItemSet pickedItems = autorouteEngine.board->pickItems(drill->location, layerIndex, &filter);
      for (Item* currentItem : pickedItems) {
        if (!currentItem->containsNet(ctrl.netNumber)) {
          return true;
        }
      }
    }
  }
  bool somethingExpanded = expandToTargetDoors(listElement, nextRoomIsThick, currentDoorIsSmall, shapeEntryMiddle);
  if (!layerActive) {
    return true;
  }
  int ripupCosts = 0;
  if (dynamic_cast<expansion::FreeSpaceExpansionRoom*>(&nextRoom) != nullptr) {
    if (!listElement.alreadyChecked) {
      if (currentDoorIsSmall) {
        bool enterThroughSmallDoor = false;
        if (nextRoomIsThick) {
          enterThroughSmallDoor = ripupResolver_->checkLeavingRippedItem(listElement);
        }
        if (!enterThroughSmallDoor) {
          return somethingExpanded;
        }
      }
    }
  } else if (auto* obstacleRoom = dynamic_cast<ObstacleExpansionRoom*>(&nextRoom)) {
    if (!listElement.alreadyChecked) {
      bool roomRippable = false;
      if (ctrl.ripupAllowed) {
        ripupCosts = ripupResolver_->checkRipup(listElement, *obstacleRoom->getItem(), currentDoorIsSmall);
        roomRippable = ripupCosts >= 0;
      }
      if (ripupCosts != ALREADY_RIPPED_COSTS && nextRoomIsThick) {
        Item* obstacleItem = obstacleRoom->getItem();
        if (!currentDoorIsSmall && ctrl.maxShoveTraceRecursionDepth > 0 &&
            dynamic_cast<board::model::trace::PolylineTrace*>(obstacleItem) != nullptr) {
          bool shoved = shoveTraceRoom(listElement, *obstacleRoom);
          if (!shoved) {
            if (ripupCosts > 0) {
              MazeListElement newElement{listElement.door,
                                         listElement.sectionNoOfDoor,
                                         listElement.backtrackDoor,
                                         listElement.sectionNoOfBacktrackDoor,
                                         listElement.expansionValue + ripupCosts,
                                         listElement.sortingValue + ripupCosts,
                                         listElement.nextRoom,
                                         listElement.shapeEntry,
                                         true,
                                         listElement.adjustment,
                                         true};
              newElement.ripupCost = ripupCosts;
              addToExpansionList(std::move(newElement));
            }
            return somethingExpanded;
          }
        }
      }
      if (!roomRippable) {
        if (!ctrl.ripupAllowed) {
          obstacleRoomsBlockedByRipupDisabled++;
        } else {
          obstacleRoomsBlockedByProtectedOrFixed++;
        }
        return true;
      }
      rippableRoomsAccepted++;
    }
  }
  std::vector<ExpansionDoorPtr> roomDoorsSnapshot = nextRoom.getDoors();
  for (const ExpansionDoorPtr& toDoor : roomDoorsSnapshot) {
    if (toDoor.get() == listElement.door.get()) {
      continue;
    }
    if (expandToDoor(toDoor, listElement, ripupCosts, nextRoomIsThick, MazeSearchElement::Adjustment::NONE)) {
      somethingExpanded = true;
    }
  }
  if (ctrl.viasAllowed && dynamic_cast<drill::ExpansionDrill*>(listElement.door.get()) == nullptr) {
    if ((somethingExpanded || nextRoomIsThick) && fastCast<CompleteFreeSpaceExpansionRoom>(&nextRoom) != nullptr) {
      std::vector<drill::DrillPagePtr> overlappingDrillPages =
          autorouteEngine.drillPageArray.overlappingPages(*nextRoom.getShape());
      for (const drill::DrillPagePtr& toDrillPage : overlappingDrillPages) {
        expansionEngine_->expandToDrillPage(toDrillPage, listElement);
        somethingExpanded = true;
      }
    } else if (auto* room = dynamic_cast<ObstacleExpansionRoom*>(&nextRoom)) {
      if (auto* currentVia = dynamic_cast<board::model::items::Via*>(room->getItem())) {
        drill::ExpansionDrill* drillInfo = currentVia->getAutorouteDrillInfo(autorouteEngine.autorouteSearchTree);
        std::shared_ptr<drill::ExpansionDrill> viaDrillInfo =
            std::static_pointer_cast<drill::ExpansionDrill>(drillInfo->shared_from_this());
        expansionEngine_->expandToDrill(viaDrillInfo, listElement, ripupCosts);
      }
    }
  }
  return somethingExpanded;
}

bool MazeSearchEngine::expandToTargetDoors(const MazeListElement& listElement, bool nextRoomIsThick,
                                           bool currentDoorIsSmall, const planar::FloatPoint& shapeEntryMiddle) {
  if (currentDoorIsSmall) {
    bool enterThroughSmallDoor = false;
    if (dynamic_cast<ExpansionDoor*>(listElement.door.get()) != nullptr) {
      CompleteExpansionRoom* fromRoom = listElement.door->otherRoom(listElement.nextRoom.get());
      if (dynamic_cast<ObstacleExpansionRoom*>(fromRoom) != nullptr) {
        enterThroughSmallDoor = true;
      }
    }
    if (!enterThroughSmallDoor) {
      return false;
    }
  }
  bool result = false;
  // Copy: expanding may not change the target doors, but keep Java's iteration independent.
  std::vector<expansion::TargetItemExpansionDoorPtr> targetDoors = listElement.nextRoom->getTargetDoors();
  for (const expansion::TargetItemExpansionDoorPtr& toDoor : targetDoors) {
    if (toDoor->room != nullptr && !ctrl.layerActive[static_cast<size_t>(toDoor->room->getLayer())] &&
        autorouteEngine.board->layerStructure->layers[static_cast<size_t>(toDoor->room->getLayer())].isSignal) {
      continue;
    }
    if (toDoor.get() == listElement.door.get()) {
      continue;
    }
    planar::TileShapePtr safeTargetShape = getWidthSafeTargetShape(toDoor.get());
    if (safeTargetShape == nullptr || safeTargetShape->isEmpty()) {
      continue;
    }
    if (!ctrl.layerActive[static_cast<size_t>(listElement.nextRoom->getLayer())] &&
        !safeTargetShape->contains(shapeEntryMiddle)) {
      continue;
    }
    planar::FloatPoint connectionPoint = safeTargetShape->nearestPointApprox(shapeEntryMiddle);
    if (!nextRoomIsThick) {
      std::vector<int> currentNetNumbers{ctrl.netNumber};
      int currentLayer = listElement.nextRoom->getLayer();
      planar::IntPointPtr check0 = shapeEntryMiddle.round();
      planar::IntPointPtr check1 = connectionPoint.round();
      if (!check0->equals(*check1)) {
        auto checkPolyline = planar::Polyline::make(std::vector<planar::PointPtr>{check0, check1});
        bool checkOk = autorouteEngine.board->checkForcedTracePolyline(
            checkPolyline, ctrl.traceHalfWidth[static_cast<size_t>(currentLayer)], currentLayer, currentNetNumbers,
            ctrl.traceClearanceClassIndex, ctrl.maxShoveTraceRecursionDepth, ctrl.maxShoveViaRecursionDepth,
            ctrl.maxSpringOverRecursionDepth);
        if (!checkOk) {
          continue;
        }
      }
    }
    planar::FloatLine newShapeEntry(connectionPoint, connectionPoint);
    if (expandToDoorSection(toDoor, 0, newShapeEntry, listElement, 0, MazeSearchElement::Adjustment::NONE)) {
      result = true;
    }
  }
  return result;
}

bool MazeSearchEngine::expandToDoor(const ExpansionDoorPtr& toDoor, const MazeListElement& listElement, int addCosts,
                                    bool nextRoomIsThick, MazeSearchElement::Adjustment adjustment) {
  double halfWidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(listElement.nextRoom->getLayer())];
  bool somethingExpanded = false;
  std::vector<planar::FloatLine> lineSections = toDoor->getSectionSegments(halfWidth);
  for (size_t i = 0; i < lineSections.size(); i++) {
    if (toDoor->sectionArr[i].isOccupied) {
      continue;
    }
    std::optional<planar::FloatLine> newShapeEntry;
    if (nextRoomIsThick) {
      newShapeEntry = lineSections[i];
      if (toDoor->dimension == 1 && lineSections.size() == 1 &&
          fastCast<CompleteFreeSpaceExpansionRoom>(toDoor->firstRoom.get()) != nullptr &&
          fastCast<CompleteFreeSpaceExpansionRoom>(toDoor->secondRoom.get()) != nullptr) {
        planar::FloatPoint shapeEntryMiddle = newShapeEntry->a.middlePoint(newShapeEntry->b);
        planar::TileShapePtr roomShape = listElement.nextRoom->getShape();
        if (roomShape->minWidth() < 2 * halfWidth) {
          return false;
        }
        std::vector<planar::FloatPoint> nearestPoints = roomShape->nearestBorderPointsApprox(shapeEntryMiddle, 2);
        if (nearestPoints.size() < 2 || nearestPoints[1].distance(shapeEntryMiddle) <= halfWidth + 1) {
          return false;
        }
      }
    } else {
      if (toDoor->dimension == 1 && i == 0 && lineSections[0].b.distanceSquare(lineSections[0].a) < 1) {
        continue;
      }
      if (!listElement.shapeEntry) throwJavaNullPointer("MazeSearchEngine.expandToDoor: shapeEntry");
      newShapeEntry = segmentProjection(*listElement.shapeEntry, lineSections[i]);
      if (!newShapeEntry) {
        continue;
      }
    }
    if (expandToDoorSection(toDoor, static_cast<int>(i), newShapeEntry, listElement, addCosts, adjustment)) {
      somethingExpanded = true;
    }
  }
  return somethingExpanded;
}

bool MazeSearchEngine::doorIsSmall(const ExpansionDoor& door, double traceWidth) const {
  if (door.dimension == 1 || (fastCast<CompleteFreeSpaceExpansionRoom>(door.firstRoom.get()) != nullptr &&
                              fastCast<CompleteFreeSpaceExpansionRoom>(door.secondRoom.get()) != nullptr)) {
    planar::TileShapePtr doorShape = door.getShape();
    if (doorShape->isEmpty()) {
      if (logger::isTraceEnabled()) {
        logger::trace("MazeSearchEngine:check_door_width doorShape is empty");
      }
      return true;
    }
    double doorLength;
    auto angleRestriction = autorouteEngine.board->rules->getTraceAngleRestriction();
    using board::model::structure::AngleRestriction;
    if (angleRestriction == AngleRestriction::NINETY_DEGREE) {
      doorLength = doorShape->boundingBox()->maxWidth();
    } else if (angleRestriction == AngleRestriction::FORTYFIVE_DEGREE) {
      doorLength = doorShape->boundingOctagon()->maxWidth();
    } else {
      std::optional<planar::FloatLine> doorLineSegment = doorShape->diagonalCornerSegment();
      if (!doorLineSegment) throwJavaNullPointer("MazeSearchEngine.doorIsSmall");
      doorLength = doorLineSegment->b.distance(doorLineSegment->a);
    }
    return doorLength < traceWidth;
  }
  return false;
}

bool MazeSearchEngine::expandToDoorSection(const ExpandableObjectPtr& door, int sectionIndex,
                                           const std::optional<planar::FloatLine>& shapeEntry,
                                           const MazeListElement& fromElement, int addCosts,
                                           MazeSearchElement::Adjustment adjustment) {
  bool doorSectionOccupied = door->getMazeSearchElement(sectionIndex).isOccupied;
  if (doorSectionOccupied || !shapeEntry) {
    return false;
  }
  std::shared_ptr<CompleteExpansionRoom> nextRoom = completePtr(door->otherRoom(fromElement.nextRoom.get()));
  int layer = fromElement.nextRoom->getLayer();
  planar::FloatPoint shapeEntryMiddle = shapeEntry->a.middlePoint(shapeEntry->b);
  planar::FloatPoint fromMid = middleOf(fromElement.shapeEntry);
  double bendCostPenalty = 0.0;
  if (ctrl.bendCosts[static_cast<size_t>(layer)] > 0.0 && fromElement.backtrackDoor != nullptr) {
    planar::FloatPoint backtrackCog = fromElement.backtrackDoor->getShape()->centreOfGravity();
    double prevDx = fromMid.x - backtrackCog.x;
    double prevDy = fromMid.y - backtrackCog.y;
    double nextDx = shapeEntryMiddle.x - fromMid.x;
    double nextDy = shapeEntryMiddle.y - fromMid.y;
    double crossProduct = prevDx * nextDy - prevDy * nextDx;
    double sqLenPrev = prevDx * prevDx + prevDy * prevDy;
    double sqLenNext = nextDx * nextDx + nextDy * nextDy;
    if (sqLenPrev > 0.0 && sqLenNext > 0.0 && (crossProduct * crossProduct) > 0.01 * sqLenPrev * sqLenNext) {
      bendCostPenalty = ctrl.bendCosts[static_cast<size_t>(layer)];
    }
  }
  const ExpansionCostFactor& traceCost = ctrl.traceCosts[static_cast<size_t>(layer)];
  double expansionValue = fromElement.expansionValue + addCosts + bendCostPenalty +
                          shapeEntryMiddle.weightedDistance(fromMid, traceCost.horizontal, traceCost.vertical);
  double sortingValue = expansionValue + destinationDistance.calculate(shapeEntryMiddle, layer);
  bool roomRipped = (addCosts > 0 && adjustment == MazeSearchElement::Adjustment::NONE) ||
                    (fromElement.alreadyChecked && fromElement.roomRipped);
  MazeListElement newElement{door,           sectionIndex, fromElement.door, fromElement.sectionNoOfDoor,
                             expansionValue, sortingValue, nextRoom,         shapeEntry,
                             roomRipped,     adjustment,   false};
  if (addCosts > 0 && adjustment == MazeSearchElement::Adjustment::NONE) {
    newElement.ripupCost = addCosts;
  }
  addToExpansionList(std::move(newElement));
  return true;
}

bool MazeSearchEngine::init(const ItemSet& startItems, const ItemSet& destinationItems) {
  reduceTraceShapesAtTiePins(startItems, ctrl.netNumber, searchTree);
  reduceTraceShapesAtTiePins(destinationItems, ctrl.netNumber, searchTree);
  for (Item* currentItem : autorouteEngine.board->getConnectableItems(ctrl.netNumber)) {
    ItemAutorouteInfo& currentInfo = currentItem->getAutorouteInfo();
    currentInfo.setStartInfo(false);
    currentInfo.setDestinationInfo(false);
  }
  auto stopReason = [this]() {
    return FailureReason(FailureReason::FailureType::TIME_LIMIT_EXCEEDED,
                         "Maze initialization stopped by thread request for net #" + std::to_string(ctrl.netNumber) +
                             ".",
                         Ctx{ctrl.netNumber, std::nullopt, std::nullopt, std::nullopt, std::nullopt});
  };
  const auto& layers = autorouteEngine.board->layerStructure->layers;
  bool destinationOk = false;
  bool anyInactiveDest = false;
  int firstInactiveDestLayer = -1;
  for (Item* currentItem : destinationItems) {
    if (autorouteEngine.isStopRequested()) {
      failureReason_ = stopReason();
      return false;
    }
    ItemAutorouteInfo& currentInfo = currentItem->getAutorouteInfo();
    currentInfo.setStartInfo(false);
    currentInfo.setDestinationInfo(true);
    bool anyInactive = false;
    bool anyActive = false;
    for (int i = 0; i < currentItem->treeShapeCount(searchTree); i++) {
      planar::TileShapePtr currentTreeShape = currentItem->getTreeShape(searchTree, i);
      if (currentTreeShape != nullptr) {
        destinationDistance.join(*currentTreeShape->boundingBox(), currentItem->shapeLayer(i));
      }
      int shapeLayer = currentItem->shapeLayer(i);
      if (ctrl.layerActive[static_cast<size_t>(shapeLayer)] || !layers[static_cast<size_t>(shapeLayer)].isSignal) {
        anyActive = true;
      } else {
        anyInactive = true;
        anyInactiveDest = true;
        if (firstInactiveDestLayer < 0) {
          firstInactiveDestLayer = shapeLayer;
        }
      }
    }
    if (anyActive || !anyInactive) {
      destinationOk = true;
    }
  }
  if (!destinationOk && ctrl.isFanout) {
    const planar::IntBox& boardBoundingBox = *autorouteEngine.board->getBoundingBox();
    destinationDistance.join(boardBoundingBox, 0);
    destinationDistance.join(boardBoundingBox, ctrl.layerCount - 1);
    destinationOk = true;
  }
  if (!destinationOk) {
    if (anyInactiveDest) {
      failureReason_ = FailureReason(
          FailureReason::FailureType::LAYER_RESTRICTION_CONFLICT,
          "All destination items lie on inactive routing layers for net #" + std::to_string(ctrl.netNumber) + ".",
          Ctx{ctrl.netNumber,
              firstInactiveDestLayer >= 0 ? std::optional<int>(firstInactiveDestLayer) : std::nullopt, std::nullopt,
              std::nullopt, std::nullopt});
    } else {
      failureReason_ = FailureReason(FailureReason::FailureType::NO_VALID_DESTINATION_ITEMS,
                                     "Destination set has no usable items on active layers; the maze has nothing to"
                                     " aim at.",
                                     Ctx{ctrl.netNumber, std::nullopt, std::nullopt, std::nullopt, std::nullopt});
    }
    logger::debug("MazeSearchEngine.init: Failed - no valid destination items found (dest set size: " +
                  std::to_string(destinationItems.size()) + ", isFanout: " + (ctrl.isFanout ? "true" : "false") +
                  ")");
    return false;
  }
  std::vector<expansion::IncompleteFreeSpaceExpansionRoomPtr> startRooms;
  for (Item* currentItem : startItems) {
    if (autorouteEngine.isStopRequested()) {
      failureReason_ = stopReason();
      return false;
    }
    ItemAutorouteInfo& currentInfo = currentItem->getAutorouteInfo();
    currentInfo.setStartInfo(true);
    currentInfo.setDestinationInfo(false);
    if (currentItem->isConnectableType()) {
      for (int i = 0; i < currentItem->treeShapeCount(searchTree); i++) {
        planar::TileShapePtr containedShape = currentItem->getTraceConnectionShape(searchTree, i);
        startRooms.push_back(
            autorouteEngine.addIncompleteExpansionRoom(nullptr, currentItem->shapeLayer(i), containedShape));
      }
    }
  }
  std::vector<std::shared_ptr<CompleteFreeSpaceExpansionRoom>> completedStartRooms;
  if (autorouteEngine.maintainDatabase) {
    for (CompleteFreeSpaceExpansionRoom* room : autorouteEngine.getRoomsWithTargetItems(startItems)) {
      completedStartRooms.push_back(std::dynamic_pointer_cast<CompleteFreeSpaceExpansionRoom>(room->shared_from_this()));
    }
  }
  for (const auto& currentRoom : startRooms) {
    if (autorouteEngine.isStopRequested()) {
      failureReason_ = stopReason();
      return false;
    }
    std::vector<expansion::CompleteFreeSpaceExpansionRoomPtr> currentCompletedRooms =
        autorouteEngine.completeExpansionRoom(currentRoom);
    completedStartRooms.insert(completedStartRooms.end(), currentCompletedRooms.begin(), currentCompletedRooms.end());
  }
  bool startOk = false;
  int expansionDoorsFound = 0;
  int expansionDoorsDestination = 0;
  int startDoorsSeen = 0;
  int widthRejectedStartDoors = 0;
  for (const auto& currentRoom : completedStartRooms) {
    for (const expansion::TargetItemExpansionDoorPtr& currentDoor : currentRoom->getTargetDoors()) {
      expansionDoorsFound++;
      if (autorouteEngine.isStopRequested()) {
        failureReason_ = stopReason();
        return false;
      }
      if (currentDoor->isDestinationDoor()) {
        expansionDoorsDestination++;
        continue;
      }
      if (!currentDoor->isStartDoor()) {
        continue;
      }
      startDoorsSeen++;
      planar::TileShapePtr safeConnectionShape = getWidthSafeTargetShape(currentDoor.get());
      if (safeConnectionShape == nullptr || safeConnectionShape->isEmpty()) {
        widthRejectedStartDoors++;
        continue;
      }
      planar::FloatPoint currentCenter = safeConnectionShape->centreOfGravity();
      planar::FloatLine shapeEntry(currentCenter, currentCenter);
      double sortingValue = destinationDistance.calculate(currentCenter, currentRoom->getLayer());
      MazeListElement newListElement{currentDoor, 0,          nullptr, 0,     0,
                                     sortingValue, currentRoom, shapeEntry, false, MazeSearchElement::Adjustment::NONE,
                                     false};
      addToExpansionList(std::move(newListElement));
      startOk = true;
    }
  }
  if (!startOk) {
    if (startDoorsSeen > 0 && widthRejectedStartDoors == startDoorsSeen) {
      failureReason_ = FailureReason(FailureReason::FailureType::TRACE_WIDTH_TOO_WIDE,
                                     "Configured trace width plus clearance is too wide for all " +
                                         std::to_string(startDoorsSeen) + " start-pin escape door(s) on net #" +
                                         std::to_string(ctrl.netNumber) + ".",
                                     Ctx{ctrl.netNumber, std::nullopt, std::nullopt, widthRejectedStartDoors,
                                         std::nullopt});
    } else {
      failureReason_ = FailureReason(
          FailureReason::FailureType::START_PIN_ESCAPE_FAILED,
          std::string("Start items have no accessible expansion doors; the start pin cannot escape into free space"
                      " (ripupAllowed=") +
              (ctrl.ripupAllowed ? "true" : "false") + ").",
          Ctx{ctrl.netNumber, std::nullopt, std::nullopt,
              widthRejectedStartDoors > 0 ? std::optional<int>(widthRejectedStartDoors) : std::nullopt,
              std::nullopt});
    }
    logger::debug("MazeSearchEngine.init: Failed - no accessible expansion doors found (start items: " +
                  std::to_string(startItems.size()) + ", start rooms: " + std::to_string(startRooms.size()) +
                  ", completed start rooms: " + std::to_string(completedStartRooms.size()) +
                  ", expansion doors found: " + std::to_string(expansionDoorsFound) +
                  ", destination doors: " + std::to_string(expansionDoorsDestination) +
                  ", ripupAllowed: " + (ctrl.ripupAllowed ? "true" : "false") +
                  ", ripupCosts: " + std::to_string(ctrl.ripupCosts) + ")");
  }
  return startOk;
}

bool MazeSearchEngine::roomShapeIsThick(ObstacleExpansionRoom& obstacleRoom) {
  Item* obstacleItem = obstacleRoom.getItem();
  int layer = obstacleRoom.getLayer();
  double obstacleHalfWidth;
  if (auto* trace = dynamic_cast<board::model::items::Trace*>(obstacleItem)) {
    obstacleHalfWidth =
        trace->getHalfWidth() + searchTree.clearanceCompensationValue(obstacleItem->clearanceClassIndex(), layer);
  } else if (auto* via = dynamic_cast<board::model::items::Via*>(obstacleItem)) {
    planar::TileShapePtr viaShape = via->getTreeShapeOnLayer(searchTree, layer);
    obstacleHalfWidth = 0.5 * viaShape->maxWidth();
  } else {
    logger::warn("MazeSearchEngine. room_shape_is_thick: unexpected obstacle item");
    obstacleHalfWidth = 0;
  }
  return obstacleHalfWidth >= ctrl.compensatedTraceHalfWidth[static_cast<size_t>(layer)];
}

bool MazeSearchEngine::shoveTraceRoom(const MazeListElement& listElement, ObstacleExpansionRoom& obstacleRoom) {
  if (listElement.sectionNoOfDoor != 0 &&
      listElement.sectionNoOfDoor != listElement.door->mazeSearchElementCount() - 1) {
    return true;
  }
  bool result = false;
  if (listElement.adjustment != MazeSearchElement::Adjustment::RIGHT) {
    std::vector<MazeTraceShover::DoorSection> leftToDoorSectionList;
    if (MazeTraceShover::checkShoveTraceLine(listElement, obstacleRoom, *autorouteEngine.board, ctrl, false,
                                             leftToDoorSectionList)) {
      result = true;
    }
    for (const MazeTraceShover::DoorSection& section : leftToDoorSectionList) {
      MazeSearchElement::Adjustment currentAdjustment =
          section.door->dimension == 2 ? MazeSearchElement::Adjustment::LEFT : MazeSearchElement::Adjustment::NONE;
      expandToDoorSection(section.door, section.sectionIndex, section.sectionLine, listElement, 0, currentAdjustment);
    }
  }
  if (listElement.adjustment != MazeSearchElement::Adjustment::LEFT) {
    std::vector<MazeTraceShover::DoorSection> rightToDoorSectionList;
    if (MazeTraceShover::checkShoveTraceLine(listElement, obstacleRoom, *autorouteEngine.board, ctrl, true,
                                             rightToDoorSectionList)) {
      result = true;
    }
    for (const MazeTraceShover::DoorSection& section : rightToDoorSectionList) {
      MazeSearchElement::Adjustment currentAdjustment =
          section.door->dimension == 2 ? MazeSearchElement::Adjustment::RIGHT : MazeSearchElement::Adjustment::NONE;
      expandToDoorSection(section.door, section.sectionIndex, section.sectionLine, listElement, 0, currentAdjustment);
    }
  }
  return result;
}

planar::TileShapePtr MazeSearchEngine::getWidthSafeTargetShape(const TargetItemExpansionDoor* targetDoor) {
  if (targetDoor == nullptr || targetDoor->room == nullptr || targetDoor->item == nullptr) {
    return nullptr;
  }
  int layer = targetDoor->room->getLayer();
  if (layer < 0 || layer >= ctrl.layerCount) {
    return nullptr;
  }
  Item* item = targetDoor->item;
  if (!item->isConnectableType()) {
    return nullptr;
  }
  int treeShapeCount = item->treeShapeCount(autorouteEngine.autorouteSearchTree);
  if (targetDoor->treeEntryNo < 0 || targetDoor->treeEntryNo >= treeShapeCount) {
    return nullptr;
  }
  planar::TileShapePtr targetShape =
      item->getTraceConnectionShape(autorouteEngine.autorouteSearchTree, targetDoor->treeEntryNo);
  if (targetShape == nullptr || targetShape->isEmpty()) {
    return nullptr;
  }
  if (dynamic_cast<board::model::items::DrillItem*>(item) != nullptr) {
    planar::TileShapePtr connectionShape = targetShape->intersection(*targetDoor->room->getShape());
    return connectionShape->isEmpty() ? nullptr : connectionShape;
  }
  int shrinkOffset = dynamic_cast<ObstacleExpansionRoom*>(targetDoor->room.get()) != nullptr
                         ? ctrl.compensatedTraceHalfWidth[static_cast<size_t>(layer)]
                         : ctrl.getTraceClearanceOffset(layer);
  planar::TileShapePtr safeRoomShape = planar::as<planar::TileShape>(targetDoor->room->getShape()->offset(-shrinkOffset));
  if (safeRoomShape == nullptr) throw std::bad_cast();  // Java ClassCastException
  if (!safeRoomShape->isEmpty()) {
    planar::TileShapePtr safeShape = targetShape->intersection(*safeRoomShape);
    if (!safeShape->isEmpty()) {
      return safeShape;
    }
  }
  return nullptr;
}

double MazeSearchEngine::checkNeckDownAtDestPin(const CompleteExpansionRoom& room) const {
  for (const expansion::TargetItemExpansionDoorPtr& currentTargetDoor : room.getTargetDoors()) {
    if (auto* pin = dynamic_cast<board::model::items::Pin*>(currentTargetDoor->item)) {
      return pin->getTraceNeckdownHalfwidth(room.getLayer());
    }
  }
  return 0;
}

}  // namespace freerouting::autoroute::maze
