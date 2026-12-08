// Port of app.freerouting.autoroute.expansion.SortedOrthogonalRoomNeighbours
//
// The ROOM_EDGE_REMOVE debug traces of Java are dropped (logging only).

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/SortedRoomNeighbours.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/datastructures/JavaTreeSet.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>

namespace freerouting::autoroute::expansion {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::searchtree::SearchTreeObject;
using board::searchtree::ShapeSearchTree;
using datastructures::ShapeTree;
using logger = freerouting::logger::FRLogger;

namespace {

class OrthogonalNeighbours {
 public:
  struct Neighbour {
    SearchTreeObject* searchTreeObject;
    planar::IntBoxPtr shape;
    planar::IntBoxPtr intersection;
    int firstTouchingSide;
    int lastTouchingSide;

    int compareTo(const Neighbour& other) const {
      if (this->firstTouchingSide > other.firstTouchingSide) return 1;
      if (this->firstTouchingSide < other.firstTouchingSide) return -1;
      const planar::IntBox& is1 = *this->intersection;
      const planar::IntBox& is2 = *other.intersection;
      int cmpValue;
      switch (firstTouchingSide) {
        case 0: cmpValue = is1.ll->x - is2.ll->x; break;
        case 1: cmpValue = is1.ll->y - is2.ll->y; break;
        case 2: cmpValue = is2.ur->x - is1.ur->x; break;
        case 3: cmpValue = is2.ur->y - is1.ur->y; break;
        default:
          logger::warn("SortedRoomNeighbour.compareTo: firstTouchingSide out of range ");
          return 0;
      }
      if (cmpValue == 0) {
        int thisTouchingSideDiff = (this->lastTouchingSide - this->firstTouchingSide + 4) % 4;
        int otherTouchingSideDiff = (other.lastTouchingSide - other.firstTouchingSide + 4) % 4;
        if (thisTouchingSideDiff > otherTouchingSideDiff) return 1;
        if (thisTouchingSideDiff < otherTouchingSideDiff) return -1;
        switch (lastTouchingSide) {
          case 0: cmpValue = is1.ur->x - is2.ur->x; break;
          case 1: cmpValue = is1.ur->y - is2.ur->y; break;
          case 2: cmpValue = is2.ll->x - is1.ll->x; break;
          case 3: cmpValue = is2.ll->y - is1.ll->y; break;
          default:
            logger::warn("SortedRoomNeighbour.compareTo: firstTouchingSide out of range ");
            return 0;
        }
      }
      if (cmpValue == 0) {
        cmpValue = this->searchTreeObject->getId() - other.searchTreeObject->getId();
      }
      return cmpValue;
    }
  };
  using NeighbourPtr = std::shared_ptr<Neighbour>;

  OrthogonalNeighbours(ExpansionRoom& fromRoom, std::shared_ptr<CompleteExpansionRoom> completedRoom)
      : completedRoom(std::move(completedRoom)),
        sortedNeighbours([](const NeighbourPtr& a, const NeighbourPtr& b) { return a->compareTo(*b); }),
        fromRoom_(fromRoom),
        isObstacleExpansionRoom_(dynamic_cast<ObstacleExpansionRoom*>(&fromRoom) != nullptr),
        roomShape_(planar::as<planar::IntBox>(this->completedRoom->getShape())) {}

  std::shared_ptr<CompleteExpansionRoom> completedRoom;
  datastructures::JavaTreeSet<NeighbourPtr> sortedNeighbours;

  static std::unique_ptr<OrthogonalNeighbours> calculateNeighbours(ExpansionRoom& room, int netNumber,
                                                                   ShapeSearchTree& autorouteSearchTree,
                                                                   int roomIdNo);
  static void calculateIncompleteRoomsWithEmptyNeighbours(ObstacleExpansionRoom& room,
                                                          maze::AutorouteEngine& autorouteEngine);
  void calculateNewIncompleteRooms(maze::AutorouteEngine& autorouteEngine);
  bool tryRemoveEdge(int netNumber, ShapeSearchTree& autorouteSearchTree);

 private:
  void addSortedNeighbour(SearchTreeObject* searchTreeObject, planar::IntBoxPtr neighbourShape,
                          planar::IntBoxPtr intersection);
  void insertIncompleteRoom(maze::AutorouteEngine& autorouteEngine, int llX, int llY, int urX, int urY);
  static planar::IntBoxPtr removeBorderLine(const planar::IntBox& roomBox, int removeEdgeNo);

  ExpansionRoom& fromRoom_;
  const bool isObstacleExpansionRoom_;
  planar::IntBoxPtr roomShape_;
  bool edgeInteriorTouchesObstacle_[4] = {false, false, false, false};
};

bool sameObject(const SearchTreeObject* object, const ExpansionRoom* room) {
  return dynamic_cast<const void*>(object) == dynamic_cast<const void*>(room);
}

void OrthogonalNeighbours::addSortedNeighbour(SearchTreeObject* searchTreeObject,
                                              planar::IntBoxPtr neighbourShape,
                                              planar::IntBoxPtr intersection) {
  const planar::IntBox& is = *intersection;
  const planar::IntBox& rs = *roomShape_;
  if (is.ll->y == rs.ll->y && is.ur->x > rs.ll->x && is.ll->x < rs.ur->x) {
    edgeInteriorTouchesObstacle_[0] = true;
  }
  if (is.ur->x == rs.ur->x && is.ur->y > rs.ll->y && is.ll->y < rs.ur->y) {
    edgeInteriorTouchesObstacle_[1] = true;
  }
  if (is.ur->y == rs.ur->y && is.ur->x > rs.ll->x && is.ll->x < rs.ur->x) {
    edgeInteriorTouchesObstacle_[2] = true;
  }
  if (is.ll->x == rs.ll->x && is.ur->y > rs.ll->y && is.ll->y < rs.ur->y) {
    edgeInteriorTouchesObstacle_[3] = true;
  }
  int firstTouchingSide;
  if (is.ll->y == rs.ll->y && is.ll->x > rs.ll->x) {
    firstTouchingSide = 0;
  } else if (is.ur->x == rs.ur->x && is.ll->y > rs.ll->y) {
    firstTouchingSide = 1;
  } else if (is.ur->y == rs.ur->y) {
    firstTouchingSide = 2;
  } else if (is.ll->x == rs.ll->x) {
    firstTouchingSide = 3;
  } else {
    logger::warn("SortedRoomNeighbour: case not expected");
    firstTouchingSide = -1;
  }
  int lastTouchingSide;
  if (is.ll->x == rs.ll->x && is.ll->y > rs.ll->y) {
    lastTouchingSide = 3;
  } else if (is.ur->y == rs.ur->y && is.ll->x > rs.ll->x) {
    lastTouchingSide = 2;
  } else if (is.ur->x == rs.ur->x) {
    lastTouchingSide = 1;
  } else if (is.ll->y == rs.ll->y) {
    lastTouchingSide = 0;
  } else {
    logger::warn("SortedRoomNeighbour: case not expected");
    lastTouchingSide = -1;
  }
  sortedNeighbours.add(std::make_shared<Neighbour>(Neighbour{searchTreeObject, std::move(neighbourShape),
                                                             std::move(intersection), firstTouchingSide,
                                                             lastTouchingSide}));
}

std::unique_ptr<OrthogonalNeighbours> OrthogonalNeighbours::calculateNeighbours(
    ExpansionRoom& room, int netNumber, ShapeSearchTree& autorouteSearchTree, int roomIdNo) {
  planar::TileShapePtr roomShape = room.getShape();
  planar::IntBoxPtr roomBox = planar::as<planar::IntBox>(roomShape);
  if (roomBox == nullptr) {
    logger::warn("SortedOrthogonalRoomNeighbours.calculate: IntBox expected for roomShape");
    return nullptr;
  }
  std::shared_ptr<CompleteExpansionRoom> completedRoom;
  if (dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&room) != nullptr) {
    completedRoom = std::make_shared<CompleteFreeSpaceExpansionRoom>(roomShape, room.getLayer(), roomIdNo);
  } else if (dynamic_cast<ObstacleExpansionRoom*>(&room) != nullptr) {
    completedRoom = std::dynamic_pointer_cast<CompleteExpansionRoom>(room.shared_from_this());
  } else {
    logger::warn("SortedOrthogonalRoomNeighbours.calculate: unexpected expansion room type");
    return nullptr;
  }
  auto result = std::make_unique<OrthogonalNeighbours>(room, completedRoom);
  std::vector<ShapeTree::TreeEntry> overlappingObjects;
  autorouteSearchTree.overlappingTreeEntries(roomShape.get(), room.getLayer(), overlappingObjects);
  std::stable_sort(overlappingObjects.begin(), overlappingObjects.end(),
                   [](const ShapeTree::TreeEntry& e1, const ShapeTree::TreeEntry& e2) {
                     int idDiff = fastCast<SearchTreeObject>(e1.object)->getId() -
                                  fastCast<SearchTreeObject>(e2.object)->getId();
                     if (idDiff != 0) {
                       return idDiff < 0;
                     }
                     return e1.shapeIndexInObject < e2.shapeIndexInObject;
                   });
  auto* fsRoom = fastCast<CompleteFreeSpaceExpansionRoom>(completedRoom.get());
  auto* obsRoom = dynamic_cast<ObstacleExpansionRoom*>(completedRoom.get());
  for (const ShapeTree::TreeEntry& currentEntry : overlappingObjects) {
    auto* currentObject = fastCast<SearchTreeObject>(currentEntry.object);
    if (sameObject(currentObject, &room)) {
      continue;
    }
    if (fsRoom != nullptr && !currentObject->isTraceObstacle(netNumber, currentEntry.shapeIndexInObject)) {
      fsRoom->calculateTargetDoors(currentEntry, netNumber, autorouteSearchTree);
      continue;
    }
    planar::TileShapePtr currentShape =
        currentObject->getTreeShape(autorouteSearchTree, currentEntry.shapeIndexInObject);
    planar::IntBoxPtr currentBox = planar::as<planar::IntBox>(currentShape);
    if (currentBox == nullptr) {
      logger::warn("OrthogonalAutorouteEngine:calculate_sorted_neighbours: IntBox expected for currentShape");
      return nullptr;
    }
    planar::IntBoxPtr intersection = roomBox->intersection(*currentBox);
    int dimension = intersection->dimension();
    if (dimension > 1 && obsRoom != nullptr) {
      if (auto* currentItem = fastCast<Item>(currentObject)) {
        if (currentItem->isRoutable()) {
          ItemAutorouteInfo& itemInfo = currentItem->getAutorouteInfo();
          std::shared_ptr<ObstacleExpansionRoom> currentOverlapRoom =
              itemInfo.getExpansionRoom(currentEntry.shapeIndexInObject, autorouteSearchTree);
          obsRoom->createOverlapDoor(*currentOverlapRoom);
        }
      }
      continue;
    }
    if (dimension < 0) {
      logger::warn("AutorouteEngine.calculate_doors: dimension >= 0 expected");
      continue;
    }
    result->addSortedNeighbour(currentObject, currentBox, intersection);
    if (dimension > 0) {
      ExpansionRoomPtr neighbourRoom;
      if (auto* exRoom = dynamic_cast<ExpansionRoom*>(currentObject)) {
        neighbourRoom = exRoom->shared_from_this();
      } else if (auto* currentItem = fastCast<Item>(currentObject)) {
        if (currentItem->isRoutable()) {
          ItemAutorouteInfo& itemInfo = currentItem->getAutorouteInfo();
          neighbourRoom = itemInfo.getExpansionRoom(currentEntry.shapeIndexInObject, autorouteSearchTree);
        }
      }
      if (neighbourRoom != nullptr) {
        if (SortedRoomNeighbours::insertDoorOk(*completedRoom, *neighbourRoom, *intersection)) {
          ExpansionDoorPtr newDoor = ExpansionDoor::create(completedRoom, neighbourRoom);
          neighbourRoom->addDoor(newDoor);
          completedRoom->addDoor(newDoor);
        }
      }
    }
  }
  return result;
}

void OrthogonalNeighbours::calculateIncompleteRoomsWithEmptyNeighbours(ObstacleExpansionRoom& room,
                                                                       maze::AutorouteEngine& autorouteEngine) {
  planar::IntBoxPtr roomBox = planar::as<planar::IntBox>(room.getShape());
  if (roomBox == nullptr) {
    logger::warn(
        "SortedOrthoganelRoomNeighbours.calculate_incomplete_rooms_with_empty_neighbours: "
        "IntBox expected for roomShape");
    return;
  }
  const planar::IntBox& boundingBox = *autorouteEngine.board->getBoundingBox();
  for (int i = 0; i < 4; i++) {
    planar::IntBoxPtr newRoomBox;
    switch (i) {
      case 0:
        newRoomBox = planar::IntBox::make(boundingBox.ll->x, boundingBox.ll->y, boundingBox.ur->x, roomBox->ll->y);
        break;
      case 1:
        newRoomBox = planar::IntBox::make(roomBox->ur->x, boundingBox.ll->y, boundingBox.ur->x, boundingBox.ur->y);
        break;
      case 2:
        newRoomBox = planar::IntBox::make(boundingBox.ll->x, roomBox->ur->y, boundingBox.ur->x, boundingBox.ur->y);
        break;
      default:
        newRoomBox = planar::IntBox::make(boundingBox.ll->x, boundingBox.ll->y, roomBox->ll->x, boundingBox.ur->y);
        break;
    }
    planar::IntBoxPtr newContainedBox = roomBox->intersection(*newRoomBox);
    IncompleteFreeSpaceExpansionRoomPtr newRoom =
        autorouteEngine.addIncompleteExpansionRoom(newRoomBox, room.getLayer(), newContainedBox);
    ExpansionDoorPtr newDoor = ExpansionDoor::create(room.shared_from_this(), newRoom, 1);
    room.addDoor(newDoor);
    newRoom->addDoor(newDoor);
  }
}

planar::IntBoxPtr OrthogonalNeighbours::removeBorderLine(const planar::IntBox& roomBox, int removeEdgeNo) {
  constexpr int crit = planar::Limits::CRIT_INT;
  switch (removeEdgeNo) {
    case 0: return planar::IntBox::make(roomBox.ll->x, -crit, roomBox.ur->x, roomBox.ur->y);
    case 1: return planar::IntBox::make(roomBox.ll->x, roomBox.ll->y, crit, roomBox.ur->y);
    case 2: return planar::IntBox::make(roomBox.ll->x, roomBox.ll->y, roomBox.ur->x, crit);
    case 3: return planar::IntBox::make(-crit, roomBox.ll->y, roomBox.ur->x, roomBox.ur->y);
    default:
      logger::warn("SortedOrthogonalRoomNeighbours.removeBorderLine: illegal removeEdgeNo");
      return nullptr;
  }
}

void OrthogonalNeighbours::calculateNewIncompleteRooms(maze::AutorouteEngine& autorouteEngine) {
  const planar::IntBox& boardBounds = *autorouteEngine.board->getBoundingBox();
  const planar::IntBox& rs = *roomShape_;
  std::vector<NeighbourPtr> neighbours = sortedNeighbours.toVector();
  NeighbourPtr prevNeighbour = neighbours.back();
  for (const NeighbourPtr& nextNeighbour : neighbours) {
    const planar::IntBox& prevIs = *prevNeighbour->intersection;
    const planar::IntBox& nextIs = *nextNeighbour->intersection;
    if (!nextIs.intersects(prevIs)) {
      switch (nextNeighbour->firstTouchingSide) {
        case 0:
          if (prevNeighbour->lastTouchingSide == 0) {
            if (prevIs.ur->x < nextIs.ll->x) {
              insertIncompleteRoom(autorouteEngine, prevIs.ur->x, boardBounds.ll->y, nextIs.ll->x, rs.ll->y);
            }
          } else if (prevIs.ll->y > rs.ll->y || nextIs.ll->x > rs.ll->x) {
            if (isObstacleExpansionRoom_) {
              if (prevNeighbour->lastTouchingSide == 3) {
                insertIncompleteRoom(autorouteEngine, boardBounds.ll->x, rs.ll->y, rs.ll->x, prevIs.ll->y);
              }
              insertIncompleteRoom(autorouteEngine, rs.ll->x, boardBounds.ll->y, nextIs.ll->x, rs.ll->y);
            } else {
              insertIncompleteRoom(autorouteEngine, boardBounds.ll->x, boardBounds.ll->y, nextIs.ll->x,
                                   prevIs.ll->y);
            }
          }
          break;
        case 1:
          if (prevNeighbour->lastTouchingSide == 1) {
            if (prevIs.ur->y < nextIs.ll->y) {
              insertIncompleteRoom(autorouteEngine, rs.ur->x, prevIs.ur->y, boardBounds.ur->x, nextIs.ll->y);
            }
          } else if (prevIs.ur->x < rs.ur->x || nextIs.ll->y > rs.ll->y) {
            if (isObstacleExpansionRoom_) {
              if (prevNeighbour->lastTouchingSide == 0) {
                insertIncompleteRoom(autorouteEngine, prevIs.ur->x, boardBounds.ll->y, rs.ur->x, rs.ll->y);
              }
              insertIncompleteRoom(autorouteEngine, rs.ur->x, rs.ll->y, rs.ur->x, nextIs.ll->y);
            } else {
              insertIncompleteRoom(autorouteEngine, prevIs.ur->x, boardBounds.ll->y, boardBounds.ur->x,
                                   nextIs.ll->y);
            }
          }
          break;
        case 2:
          if (prevNeighbour->lastTouchingSide == 2) {
            if (prevIs.ll->x > nextIs.ur->x) {
              insertIncompleteRoom(autorouteEngine, nextIs.ur->x, rs.ur->y, prevIs.ll->x, boardBounds.ur->y);
            }
          } else if (prevIs.ur->y < rs.ur->y || nextIs.ur->x < rs.ur->x) {
            if (isObstacleExpansionRoom_) {
              if (prevNeighbour->lastTouchingSide == 1) {
                insertIncompleteRoom(autorouteEngine, rs.ur->x, prevIs.ur->y, boardBounds.ur->x, rs.ur->y);
              }
              insertIncompleteRoom(autorouteEngine, nextIs.ur->x, rs.ur->y, rs.ur->x, boardBounds.ur->y);
            } else {
              insertIncompleteRoom(autorouteEngine, nextIs.ur->x, prevIs.ur->y, boardBounds.ur->x,
                                   boardBounds.ur->y);
            }
          }
          break;
        case 3:
          if (prevNeighbour->lastTouchingSide == 3) {
            if (prevIs.ll->y > nextIs.ur->y) {
              insertIncompleteRoom(autorouteEngine, boardBounds.ll->x, nextIs.ur->y, rs.ll->x, prevIs.ll->y);
            }
          } else if (nextIs.ur->y < rs.ur->y || prevIs.ll->x > rs.ll->x) {
            if (isObstacleExpansionRoom_) {
              if (prevNeighbour->lastTouchingSide == 2) {
                insertIncompleteRoom(autorouteEngine, rs.ll->x, rs.ur->y, prevIs.ll->x, boardBounds.ur->y);
              }
              insertIncompleteRoom(autorouteEngine, boardBounds.ll->x, nextIs.ur->y, rs.ll->x, rs.ur->y);
            } else {
              insertIncompleteRoom(autorouteEngine, boardBounds.ll->x, nextIs.ur->y, prevIs.ll->x,
                                   boardBounds.ur->y);
            }
          }
          break;
        default:
          logger::warn("SortedOrthogonalRoomNeighbour.calculate_new_incomplete: illegal touching side");
          break;
      }
    }
    prevNeighbour = nextNeighbour;
  }
}

void OrthogonalNeighbours::insertIncompleteRoom(maze::AutorouteEngine& autorouteEngine, int llX, int llY,
                                                int urX, int urY) {
  planar::IntBoxPtr newIncompleteRoomShape = planar::IntBox::make(llX, llY, urX, urY);
  if (newIncompleteRoomShape->dimension() == 2) {
    planar::IntBoxPtr newContainedShape = roomShape_->intersection(*newIncompleteRoomShape);
    if (!newContainedShape->isEmpty()) {
      int doorDimension = newIncompleteRoomShape->intersection(*roomShape_)->dimension();
      if (doorDimension > 0) {
        IncompleteFreeSpaceExpansionRoomPtr newRoom = autorouteEngine.addIncompleteExpansionRoom(
            newIncompleteRoomShape, fromRoom_.getLayer(), newContainedShape);
        ExpansionDoorPtr newDoor = ExpansionDoor::create(completedRoom, newRoom, doorDimension);
        completedRoom->addDoor(newDoor);
        newRoom->addDoor(newDoor);
      }
    }
  }
}

bool OrthogonalNeighbours::tryRemoveEdge(int netNumber, ShapeSearchTree& autorouteSearchTree) {
  auto* currentIncompleteRoom = dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&fromRoom_);
  if (currentIncompleteRoom == nullptr) {
    return false;
  }
  planar::IntBoxPtr roomBox = planar::as<planar::IntBox>(currentIncompleteRoom->getShape());
  if (roomBox == nullptr) {
    logger::warn("SortedOrthogonalRoomNeighbours.try_remove_edge: IntBox expected for roomShape type");
    return false;
  }
  double roomArea = roomBox->area();
  int removeEdgeNo = -1;
  for (int i = 0; i < 4; i++) {
    if (!edgeInteriorTouchesObstacle_[i]) {
      removeEdgeNo = i;
      break;
    }
  }
  if (removeEdgeNo >= 0) {
    planar::IntBoxPtr enlargedBox = removeBorderLine(*roomBox, removeEdgeNo);
    planar::TileShapePtr ignoreShape;
    const SearchTreeObject* ignoreObject = nullptr;
    double maxDoorArea = 0;
    for (const ExpansionDoorPtr& currentDoor : completedRoom->getDoors()) {
      if (currentDoor->dimension == 2) {
        CompleteExpansionRoom* otherRoom = currentDoor->otherRoom(completedRoom.get());
        if (auto* freeSpaceRoom = fastCast<CompleteFreeSpaceExpansionRoom>(otherRoom)) {
          planar::TileShapePtr currentDoorShape = currentDoor->getShape();
          double currentDoorArea = currentDoorShape->area();
          if (currentDoorArea > maxDoorArea) {
            maxDoorArea = currentDoorArea;
            ignoreShape = currentDoorShape;
            ignoreObject = freeSpaceRoom;
          }
        }
      }
    }
    IncompleteFreeSpaceExpansionRoom enlargedRoom(enlargedBox, currentIncompleteRoom->getLayer(),
                                                  currentIncompleteRoom->getContainedShape());
    ShapeSearchTree::IncompleteRooms newRooms =
        autorouteSearchTree.completeShape(enlargedRoom, netNumber, ignoreObject, ignoreShape);
    if (newRooms.size() == 1) {
      const auto& newRoom = newRooms.front();
      if (newRoom->getShape()->area() > roomArea) {
        currentIncompleteRoom->setShape(newRoom->getShape());
        currentIncompleteRoom->setContainedShape(newRoom->getContainedShape());
        return true;
      }
    }
  }
  return false;
}

}  // namespace

std::shared_ptr<CompleteExpansionRoom> calculateOrthogonalRoomNeighbours(ExpansionRoom& room,
                                                                         maze::AutorouteEngine& autorouteEngine) {
  int netNumber = autorouteEngine.getNetNumber();
  std::unique_ptr<OrthogonalNeighbours> roomNeighbours = OrthogonalNeighbours::calculateNeighbours(
      room, netNumber, autorouteEngine.autorouteSearchTree, autorouteEngine.generateRoomIdNo());
  if (roomNeighbours == nullptr) {
    return nullptr;
  }
  bool edgeRemoved = roomNeighbours->tryRemoveEdge(netNumber, autorouteEngine.autorouteSearchTree);
  std::shared_ptr<CompleteExpansionRoom> result = roomNeighbours->completedRoom;
  if (edgeRemoved) {
    autorouteEngine.removeAllDoors(*result);
    return calculateOrthogonalRoomNeighbours(room, autorouteEngine);
  }
  if (roomNeighbours->sortedNeighbours.empty()) {
    if (auto* obstacleRoom = dynamic_cast<ObstacleExpansionRoom*>(result.get())) {
      OrthogonalNeighbours::calculateIncompleteRoomsWithEmptyNeighbours(*obstacleRoom, autorouteEngine);
    }
  } else {
    roomNeighbours->calculateNewIncompleteRooms(autorouteEngine);
  }
  return result;
}

}  // namespace freerouting::autoroute::expansion
