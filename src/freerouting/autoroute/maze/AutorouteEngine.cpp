// Port of app.freerouting.autoroute.maze.AutorouteEngine
//
// Java relies on the garbage collector to free the expansion rooms and doors of a connection.
// Here they are shared_ptr graphs with cycles; the engine registers itself as a root provider of
// the thread's ExpansionArena and clear() breaks the cycles of everything no longer reachable.
// The COMPLETE_ROOM / compare_trace debug traces of Java are dropped (logging only).

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"

#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/autoroute/drill/DrillPage.hpp"
#include "freerouting/autoroute/drill/ExpansionDrill.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/SortedRoomNeighbours.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/MazeSearchEngine.hpp"
#include "freerouting/autoroute/path/FoundConnectionInserter.hpp"
#include "freerouting/autoroute/path/FoundConnectionLocator.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/datastructures/Stoppable.hpp"
#include "freerouting/datastructures/TimeLimit.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <exception>

namespace freerouting::autoroute::maze {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::model::items::ItemSet;
using expansion::CompleteExpansionRoom;
using expansion::CompleteFreeSpaceExpansionRoom;
using expansion::CompleteFreeSpaceExpansionRoomPtr;
using expansion::ExpansionDoor;
using expansion::ExpansionDoorPtr;
using expansion::ExpansionRoomPtr;
using expansion::ExpansionRoom;
using expansion::IncompleteFreeSpaceExpansionRoom;
using expansion::IncompleteFreeSpaceExpansionRoomPtr;
using expansion::ObstacleExpansionRoom;
using logger = freerouting::logger::FRLogger;

namespace {

std::string describeConnection(const ItemSet& startSet, const ItemSet& destSet) {
  std::string result;
  bool first = true;
  for (Item* item : startSet) {
    if (!first) result += ", ";
    result += item->toString();
    first = false;
  }
  result += " and ";
  first = true;
  for (Item* item : destSet) {
    if (!first) result += ", ";
    result += item->toString();
    first = false;
  }
  return result;
}

template <class T>
void removeFirstPtr(std::vector<std::shared_ptr<T>>& list, const T* element) {
  auto it = std::find_if(list.begin(), list.end(),
                         [element](const std::shared_ptr<T>& p) { return p.get() == element; });
  if (it != list.end()) {
    list.erase(it);
  }
}

}  // namespace

AutorouteEngine::AutorouteEngine(board::facade::RoutingBoard* board, int traceClearanceClassIndex,
                                 bool maintainDatabase)
    : autorouteSearchTree(board->searchTreeManager->getAutorouteTree(traceClearanceClassIndex)),
      maintainDatabase(maintainDatabase),
      drillPageArray(*board, std::max(static_cast<int>(5 * board->rules->getDefaultViaDiameter()), 10000)),
      board(board) {
  expansion::ExpansionArena::instance().addRootProvider(
      this, [this](expansion::ExpansionArena::Marker& marker) { markRoots(marker); });
}

AutorouteEngine::~AutorouteEngine() {
  expansion::ExpansionArena& arena = expansion::ExpansionArena::instance();
  arena.removeRootProvider(this);
  incompleteExpansionRooms_.clear();
  completeExpansionRooms_.clear();
  arena.collect();
}

void AutorouteEngine::markRoots(expansion::ExpansionArena::Marker& marker) const {
  for (const auto& room : incompleteExpansionRooms_) marker.markRoom(room.get());
  for (const auto& room : completeExpansionRooms_) marker.markRoom(room.get());
  for (const auto& row : drillPageArray.pages()) {
    for (const auto& page : row) marker.markObject(page.get());
  }
  for (Item* item : board->getItems()) {
    if (ItemAutorouteInfo* info = item->getAutorouteInfoPur()) {
      for (const auto& room : info->expansionRooms()) marker.markRoom(room.get());
    }
    if (auto* via = dynamic_cast<board::model::items::Via*>(item)) {
      marker.markObject(via->getAutorouteDrillInfoPur());
    }
  }
}

void AutorouteEngine::initConnection(int netNumber, const datastructures::Stoppable* stoppableThread,
                                     const datastructures::TimeLimit* timeLimit) {
  if (maintainDatabase) {
    if (netNumber != netNumber_) {
      std::vector<CompleteFreeSpaceExpansionRoomPtr> roomsToRemove;
      for (const auto& currentRoom : completeExpansionRooms_) {
        if (currentRoom->isNetDependent()) {
          roomsToRemove.push_back(currentRoom);
        }
      }
      for (const auto& currentRoom : roomsToRemove) {
        removeCompleteExpansionRoom(currentRoom.get());
      }
      for (Item* currentItem : board->getItems()) {
        if (currentItem->containsNet(netNumber)) {
          board->additionalUpdateAfterChange(*currentItem);
        }
      }
    }
  }
  netNumber_ = netNumber;
  this->stoppableThread = stoppableThread;
  timeLimit_ = timeLimit;
}

AutorouteAttemptResult AutorouteEngine::autorouteConnection(const ItemSet& startSet, const ItemSet& destSet,
                                                            AutorouteControl& ctrl, ItemSet& rippedItemList,
                                                            RipupCosts* ripupCosts) {
  std::unique_ptr<MazeSearchEngine> mazeSearchAlgo;
  try {
    mazeSearchAlgo = MazeSearchEngine::create(startSet, destSet, *this, ctrl);
  } catch (const std::exception& e) {
    logger::error("AutorouteEngine.autoroute_connection: Exception in MazeSearchEngine.get_instance", &e);
    mazeSearchAlgo = nullptr;
  }
  if (mazeSearchAlgo == nullptr) {
    return AutorouteAttemptResult(
        AutorouteAttemptState::FAILED,
        "Failed to route connection between " + describeConnection(startSet, destSet) +
            ", because the maze search algorithm could not be created.",
        FailureReason(FailureReason::FailureType::INITIALIZATION_FAILED,
                      "MazeSearchEngine.create failed for net #" + std::to_string(ctrl.netNumber)));
  }
  if (!mazeSearchAlgo->isInitialized()) {
    std::optional<FailureReason> reason = mazeSearchAlgo->getFailureReason();
    if (!reason) {
      reason = FailureReason(FailureReason::FailureType::INITIALIZATION_FAILED,
                             "Maze search initialization failed for net #" + std::to_string(ctrl.netNumber));
    }
    return AutorouteAttemptResult(AutorouteAttemptState::FAILED,
                                  "Failed to route connection between " + describeConnection(startSet, destSet) +
                                      ", because the maze search algorithm could not be initialized.",
                                  reason);
  }
  std::optional<MazeSearchEngine::Result> searchResult;
  try {
    searchResult = mazeSearchAlgo->findConnection();
  } catch (const std::exception& e) {
    logger::error("AutorouteEngine.autoroute_connection: Exception in mazeSearchAlgo.find_connection", &e);
  }
  std::unique_ptr<path::FoundConnectionLocator> autorouteResult;
  if (searchResult) {
    try {
      autorouteResult = path::FoundConnectionLocator::getInstance(*searchResult, ctrl, autorouteSearchTree,
                                                                  board->rules->getTraceAngleRestriction(),
                                                                  rippedItemList, ripupCosts);
    } catch (const std::exception& e) {
      logger::error("AutorouteEngine.autoroute_connection: Exception in FoundConnectionLocator.get_instance", &e);
    }
  }
  if (!maintainDatabase) {
    clear();
  } else {
    resetAllDoors();
  }
  if (!searchResult) {
    std::optional<FailureReason> reason = mazeSearchAlgo->getFailureReason();
    if (!reason) {
      reason = FailureReason(FailureReason::FailureType::UNEXPECTED_EXCEPTION,
                             "Maze search returned null without a recorded reason (possible internal error).");
    }
    return AutorouteAttemptResult(AutorouteAttemptState::FAILED,
                                  "Failed to route connection between " + describeConnection(startSet, destSet) +
                                      ", because no connection was found between their nets.",
                                  reason);
  }
  if (autorouteResult == nullptr) {
    return AutorouteAttemptResult(
        AutorouteAttemptState::FAILED,
        "Failed to route connection between " + describeConnection(startSet, destSet) + ".",
        FailureReason(FailureReason::FailureType::CONNECTION_INSERTION_FAILED,
                      "The maze search found a connection, but it could not be backtracked into board items."));
  }
  if (isDisabledSignalLayer(ctrl, autorouteResult->startLayer) ||
      isDisabledSignalLayer(ctrl, autorouteResult->targetLayer)) {
    return AutorouteAttemptResult(
        AutorouteAttemptState::FAILED,
        "Failed to route connection between " + describeConnection(startSet, destSet) +
            ", because some of their layers are disabled.",
        FailureReason(FailureReason::FailureType::LAYER_RESTRICTION_CONFLICT,
                      "The connection endpoints lie on layers that are not active routing layers for this"
                      " net (net-class layer restriction or non-signal plane layer)."));
  }
  if (!autorouteResult->connectionItems) {
    logger::debug("AutorouteEngine.autoroute_connection: result_items != null expected");
    return AutorouteAttemptResult(AutorouteAttemptState::SKIPPED,
                                  "No new connections were made between " + describeConnection(startSet, destSet) +
                                      ".");
  }
  bool observersActivated = !board->observersActive();
  if (observersActivated) {
    board->startNotifyObservers();
  }
  ripConnections(*board, &rippedItemList, ctrl.removeUnconnectedVias);
  std::unique_ptr<path::FoundConnectionInserter> insertFoundConnectionAlgo =
      path::FoundConnectionInserter::getInstance(*autorouteResult, *board, ctrl);
  if (observersActivated) {
    board->endNotifyObservers();
  }
  if (insertFoundConnectionAlgo == nullptr) {
    return AutorouteAttemptResult(
        AutorouteAttemptState::FAILED,
        "Failed to route connection between " + describeConnection(startSet, destSet) +
            ", because the new connection could not be inserted.",
        FailureReason(FailureReason::FailureType::CONNECTION_INSERTION_FAILED,
                      "The found connection could not be inserted into the board."));
  }
  return AutorouteAttemptResult(AutorouteAttemptState::ROUTED);
}

std::set<int> AutorouteEngine::ripConnections(board::facade::RoutingBoard& board, const ItemSet* rippedItems,
                                              bool removeUnconnectedVias) {
  ItemSet rippedConnections;
  std::set<int> changedNets;
  Item::StopConnectionOption stopConnectionOption =
      removeUnconnectedVias ? Item::StopConnectionOption::NONE : Item::StopConnectionOption::FANOUT_VIA;
  if (rippedItems != nullptr) {
    for (Item* currentRippedItem : *rippedItems) {
      ItemSet connectionItems = currentRippedItem->getConnectionItems(stopConnectionOption);
      rippedConnections.insert(connectionItems.begin(), connectionItems.end());
      for (int i = 0; i < currentRippedItem->netCount(); i++) {
        changedNets.insert(currentRippedItem->getNetNumber(i));
      }
    }
  }
  board.removeItems(rippedConnections);
  for (int currentNetNumber : changedNets) {
    board.removeTraceTails(currentNetNumber, stopConnectionOption);
  }
  return changedNets;
}

bool AutorouteEngine::isDisabledSignalLayer(const AutorouteControl& ctrl, int layer) const {
  return !ctrl.layerActive[static_cast<size_t>(layer)] &&
         board->layerStructure->layers[static_cast<size_t>(layer)].isSignal;
}

bool AutorouteEngine::isStopRequested() const {
  if (timeLimit_ != nullptr && timeLimit_->limitExceeded()) {
    return true;
  }
  if (stoppableThread == nullptr) {
    return false;
  }
  return stoppableThread->isStopRequested();
}

void AutorouteEngine::clear() {
  for (const auto& currentRoom : completeExpansionRooms_) {
    currentRoom->removeFromTree(autorouteSearchTree);
  }
  completeExpansionRooms_.clear();
  incompleteExpansionRooms_.clear();
  completeRoomsAllocated_ = false;
  expansionRoomInstanceCount_ = 0;
  board->clearAllItemTemporaryAutorouteData();
  expansion::ExpansionArena::instance().collect();
}

void AutorouteEngine::emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) {
  if (!sink || intensity <= 0 || !completeRoomsAllocated_) {
    return;
  }
  for (const auto& currentRoom : completeExpansionRooms_) {
    currentRoom->emitDiagnostic(sink, intensity);
  }
  for (Item* currentItem : board->getItems()) {
    currentItem->getAutorouteInfo().emitDiagnostics(sink, intensity);
  }
}

IncompleteFreeSpaceExpansionRoomPtr AutorouteEngine::addIncompleteExpansionRoom(planar::TileShapePtr shape,
                                                                                int layer,
                                                                                planar::TileShapePtr containedShape) {
  auto newRoom = std::make_shared<IncompleteFreeSpaceExpansionRoom>(std::move(shape), layer, std::move(containedShape));
  incompleteExpansionRooms_.push_back(newRoom);
  return newRoom;
}

IncompleteFreeSpaceExpansionRoomPtr AutorouteEngine::getFirstIncompleteExpansionRoom() const {
  if (incompleteExpansionRooms_.empty()) {
    return nullptr;
  }
  return incompleteExpansionRooms_.front();
}

void AutorouteEngine::removeIncompleteExpansionRoom(IncompleteFreeSpaceExpansionRoom* room) {
  // Keep room alive while its doors are removed.
  ExpansionRoomPtr keepAlive = room->shared_from_this();
  removeAllDoors(*room);
  removeFirstPtr(incompleteExpansionRooms_, room);
}

void AutorouteEngine::removeCompleteExpansionRoom(CompleteFreeSpaceExpansionRoom* room) {
  ExpansionRoomPtr keepAlive = room->shared_from_this();
  planar::TileShapePtr roomShape = room->getShape();
  int roomLayer = room->getLayer();
  std::vector<ExpansionDoorPtr> roomDoors = room->getDoors();
  for (const ExpansionDoorPtr& currentDoor : roomDoors) {
    ExpansionRoom* currentNeighbour = currentDoor->otherRoom(static_cast<const ExpansionRoom*>(room));
    if (currentNeighbour == nullptr) {
      continue;
    }
    ExpansionRoomPtr neighbourPtr = currentNeighbour->shared_from_this();
    currentNeighbour->removeDoor(currentDoor.get());
    planar::TileShapePtr neighbourShape = currentNeighbour->getShape();
    planar::TileShapePtr intersection = roomShape->intersection(*neighbourShape);
    if (intersection->dimension() == 1) {
      std::vector<int> touchingSides = roomShape->touchingSides(*neighbourShape);
      std::vector<planar::LinePtr> lines{neighbourShape->borderLine(touchingSides.at(1))->opposite()};
      planar::SimplexPtr newIncompleteRoomShape = planar::Simplex::getInstance(lines);
      IncompleteFreeSpaceExpansionRoomPtr newIncompleteRoom =
          addIncompleteExpansionRoom(newIncompleteRoomShape, roomLayer, intersection);
      ExpansionDoorPtr newDoor = ExpansionDoor::create(neighbourPtr, newIncompleteRoom, 1);
      currentNeighbour->addDoor(newDoor);
      newIncompleteRoom->addDoor(newDoor);
    }
  }
  removeAllDoors(*room);
  room->removeFromTree(autorouteSearchTree);
  if (completeRoomsAllocated_) {
    removeFirstPtr(completeExpansionRooms_, room);
  } else {
    logger::warn("AutorouteEngine.remove_complete_expansion_room: this.completeExpansionRooms is null");
  }
  drillPageArray.invalidate(*roomShape);
}

std::vector<CompleteFreeSpaceExpansionRoomPtr> AutorouteEngine::completeExpansionRoom(
    const IncompleteFreeSpaceExpansionRoomPtr& room) {
  try {
    std::vector<CompleteFreeSpaceExpansionRoomPtr> result;
    planar::TileShapePtr fromDoorShape;
    const board::searchtree::SearchTreeObject* ignoreObject = nullptr;
    for (const ExpansionDoorPtr& currentDoor : room->getDoors()) {
      ExpansionRoom* otherRoom = currentDoor->otherRoom(static_cast<const ExpansionRoom*>(room.get()));
      auto* freeRoom = fastCast<CompleteFreeSpaceExpansionRoom>(otherRoom);
      if (freeRoom != nullptr && currentDoor->dimension == 2) {
        fromDoorShape = currentDoor->getShape();
        ignoreObject = freeRoom;
        break;
      }
    }
    board::searchtree::ShapeSearchTree::IncompleteRooms completedShapes =
        autorouteSearchTree.completeShape(*room, netNumber_, ignoreObject, fromDoorShape);
    removeIncompleteExpansionRoom(room.get());
    bool isFirstCompletedRoom = true;
    for (const auto& currentIncompleteRoom : completedShapes) {
      if (currentIncompleteRoom->getShape()->dimension() != 2) {
        continue;
      }
      if (isFirstCompletedRoom) {
        isFirstCompletedRoom = false;
        CompleteFreeSpaceExpansionRoomPtr completedRoom = addCompleteRoom(currentIncompleteRoom);
        if (completedRoom != nullptr) {
          result.push_back(completedRoom);
        }
      } else {
        board::searchtree::ShapeSearchTree::IncompleteRooms currentCompletedShapes =
            autorouteSearchTree.completeShape(*currentIncompleteRoom, netNumber_, ignoreObject, fromDoorShape);
        for (const auto& tmpRoom : currentCompletedShapes) {
          CompleteFreeSpaceExpansionRoomPtr completedRoom = addCompleteRoom(tmpRoom);
          if (completedRoom != nullptr) {
            result.push_back(completedRoom);
          }
        }
      }
    }
    return result;
  } catch (const std::exception& e) {
    logger::error("AutorouteEngine.complete_expansion_room: ", &e);
    return {};
  }
}

CompleteFreeSpaceExpansionRoomPtr AutorouteEngine::addCompleteRoom(const IncompleteFreeSpaceExpansionRoomPtr& room) {
  std::shared_ptr<CompleteExpansionRoom> doorsResult = calculateDoors(*room);
  CompleteFreeSpaceExpansionRoomPtr completedRoom;
  if (doorsResult != nullptr) {
    completedRoom = std::dynamic_pointer_cast<CompleteFreeSpaceExpansionRoom>(doorsResult);
    if (completedRoom == nullptr) throw std::bad_cast();  // Java ClassCastException
  }
  if (completedRoom == nullptr || completedRoom->getShape()->dimension() != 2) {
    return nullptr;
  }
  completeRoomsAllocated_ = true;
  completeExpansionRooms_.push_back(completedRoom);
  autorouteSearchTree.insert(*completedRoom);
  return completedRoom;
}

std::shared_ptr<CompleteExpansionRoom> AutorouteEngine::calculateDoors(ExpansionRoom& room) {
  return expansion::SortedRoomNeighbours::complete(room, *this);
}

void AutorouteEngine::completeNeighbourRooms(CompleteExpansionRoom& room) {
  ExpansionRoomPtr keepAlive = room.shared_from_this();
  // Java iterates room.getDoors() and restarts the iterator after completing a neighbour.
  size_t index = 0;
  while (index < room.getDoors().size()) {
    // Port only: no shared_ptr copy per scanned door; the door is kept alive below only where the
    // neighbour's doors are recalculated.
    ExpansionDoor* currentDoor = room.getDoors()[index].get();
    ++index;
    ExpansionRoom* neighbourRoom = currentDoor->otherRoom(static_cast<const ExpansionRoom*>(&room));
    if (neighbourRoom == nullptr) {
      continue;
    }
    if (auto* freeRoom = fastCast<IncompleteFreeSpaceExpansionRoom>(neighbourRoom)) {
      // Aliasing constructor: same owner as shared_from_this, no RTTI cast (virtual base).
      completeExpansionRoom(IncompleteFreeSpaceExpansionRoomPtr(freeRoom->shared_from_this(), freeRoom));
      index = 0;
    } else if (auto* obstacleNeighbourRoom = fastCast<ObstacleExpansionRoom>(neighbourRoom)) {
      if (!obstacleNeighbourRoom->allDoorsCalculated()) {
        ExpansionDoorPtr keepDoorAlive = room.getDoors()[index - 1];
        calculateDoors(*obstacleNeighbourRoom);
        obstacleNeighbourRoom->setDoorsCalculated(true);
      }
    }
  }
}

void AutorouteEngine::invalidateDrillPages(const planar::TileShape& shape) { drillPageArray.invalidate(shape); }

void AutorouteEngine::removeAllDoors(ExpansionRoom& room) {
  ExpansionRoomPtr keepAlive = room.shared_from_this();
  std::vector<ExpansionDoorPtr> doors = room.getDoors();
  for (const ExpansionDoorPtr& currentDoor : doors) {
    ExpansionRoom* otherRoom = currentDoor->otherRoom(static_cast<const ExpansionRoom*>(&room));
    if (otherRoom == nullptr) {
      continue;
    }
    otherRoom->removeDoor(currentDoor.get());
    if (auto* freeRoom = fastCast<IncompleteFreeSpaceExpansionRoom>(otherRoom)) {
      removeIncompleteExpansionRoom(freeRoom);
    }
  }
  room.clearDoors();
}

std::vector<CompleteFreeSpaceExpansionRoom*> AutorouteEngine::getRoomsWithTargetItems(const ItemSet& items) const {
  std::vector<CompleteFreeSpaceExpansionRoom*> result;
  for (const auto& currentRoom : completeExpansionRooms_) {
    for (const auto& currentTargetDoor : currentRoom->getTargetDoors()) {
      if (items.count(currentTargetDoor->item) != 0) {
        result.push_back(currentRoom.get());
      }
    }
  }
  // Java TreeSet with CompleteFreeSpaceExpansionRoom.compareTo: descending id, no duplicates.
  std::sort(result.begin(), result.end(), [](const CompleteFreeSpaceExpansionRoom* a,
                                             const CompleteFreeSpaceExpansionRoom* b) {
    return a->getId() > b->getId();
  });
  result.erase(std::unique(result.begin(), result.end(), [](const CompleteFreeSpaceExpansionRoom* a,
                                                            const CompleteFreeSpaceExpansionRoom* b) {
                 return a->getId() == b->getId();
               }),
               result.end());
  return result;
}

bool AutorouteEngine::validate() {
  bool result = true;
  for (const auto& currentRoom : completeExpansionRooms_) {
    if (!currentRoom->validate(*this)) {
      result = false;
    }
  }
  return result;
}

void AutorouteEngine::resetAllDoors() {
  for (const auto& currentRoom : completeExpansionRooms_) {
    currentRoom->resetDoors();
  }
  for (Item* currentItem : board->getItems()) {
    if (ItemAutorouteInfo* currentAutorouteInfo = currentItem->getAutorouteInfoPur()) {
      currentAutorouteInfo->resetDoors();
      currentAutorouteInfo->setPrecalculatedConnection(nullptr);
    }
  }
  drillPageArray.reset();
}

}  // namespace freerouting::autoroute::maze
