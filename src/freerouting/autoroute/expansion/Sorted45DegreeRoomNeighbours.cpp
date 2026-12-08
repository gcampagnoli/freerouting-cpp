// Port of app.freerouting.autoroute.expansion.Sorted45DegreeRoomNeighbours
//
// The ROOM_EDGE_REMOVE debug traces of Java are dropped (logging only).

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
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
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

/// The 8 border values of an IntOctagon, mutable (Java local ints).
struct OctValues {
  int lx, ly, rx, uy, ulx, lrx, llx, urx;

  explicit OctValues(const planar::IntOctagon& o)
      : lx(o.leftX), ly(o.bottomY), rx(o.rightX), uy(o.topY), ulx(o.upperLeftDiagonalX),
        lrx(o.lowerRightDiagonalX), llx(o.lowerLeftDiagonalX), urx(o.upperRightDiagonalX) {}
};

class Neighbours45 {
 public:
  struct Neighbour {
    SearchTreeObject* searchTreeObject;
    planar::IntOctagonPtr shape;
    planar::IntOctagonPtr intersection;
    int firstTouchingSide;
    int lastTouchingSide;

    int compareTo(const Neighbour& other) const {
      if (this->firstTouchingSide > other.firstTouchingSide) return 1;
      if (this->firstTouchingSide < other.firstTouchingSide) return -1;
      const planar::IntOctagon& is1 = *this->intersection;
      const planar::IntOctagon& is2 = *other.intersection;
      int cmpValue;
      switch (firstTouchingSide) {
        case 0: cmpValue = is1.cornerX(0) - is2.cornerX(0); break;
        case 1: cmpValue = is1.cornerX(1) - is2.cornerX(1); break;
        case 2: cmpValue = is1.cornerY(2) - is2.cornerY(2); break;
        case 3: cmpValue = is1.cornerY(3) - is2.cornerY(3); break;
        case 4: cmpValue = is2.cornerX(4) - is1.cornerX(4); break;
        case 5: cmpValue = is2.cornerX(5) - is1.cornerX(5); break;
        case 6: cmpValue = is2.cornerY(6) - is1.cornerY(6); break;
        case 7: cmpValue = is2.cornerY(7) - is1.cornerY(7); break;
        default:
          logger::warn("SortedRoomNeighbour.compareTo: firstTouchingSide out of range ");
          return 0;
      }
      if (cmpValue == 0) {
        int thisTouchingSideDiff = (this->lastTouchingSide - this->firstTouchingSide + 8) % 8;
        int otherTouchingSideDiff = (other.lastTouchingSide - other.firstTouchingSide + 8) % 8;
        if (thisTouchingSideDiff > otherTouchingSideDiff) return 1;
        if (thisTouchingSideDiff < otherTouchingSideDiff) return -1;
        switch (lastTouchingSide) {
          case 0: cmpValue = is1.cornerX(1) - is2.cornerX(1); break;
          case 1: cmpValue = is1.cornerX(2) - is2.cornerX(2); break;
          case 2: cmpValue = is1.cornerY(3) - is2.cornerY(3); break;
          case 3: cmpValue = is1.cornerY(4) - is2.cornerY(4); break;
          case 4: cmpValue = is2.cornerX(5) - is1.cornerX(5); break;
          case 5: cmpValue = is2.cornerX(6) - is1.cornerX(6); break;
          case 6: cmpValue = is2.cornerY(7) - is1.cornerY(7); break;
          case 7: cmpValue = is2.cornerY(0) - is1.cornerY(0); break;
          default: break;
        }
      }
      if (cmpValue == 0) {
        cmpValue = this->searchTreeObject->getId() - other.searchTreeObject->getId();
      }
      return cmpValue;
    }
  };
  using NeighbourPtr = std::shared_ptr<Neighbour>;

  Neighbours45(ExpansionRoom& fromRoom, std::shared_ptr<CompleteExpansionRoom> completedRoom)
      : completedRoom(std::move(completedRoom)),
        sortedNeighbours([](const NeighbourPtr& a, const NeighbourPtr& b) { return a->compareTo(*b); }),
        fromRoom_(fromRoom),
        roomShape_(this->completedRoom->getShape()->boundingOctagon()) {}

  std::shared_ptr<CompleteExpansionRoom> completedRoom;
  datastructures::JavaTreeSet<NeighbourPtr> sortedNeighbours;

  static std::unique_ptr<Neighbours45> calculateNeighbours(ExpansionRoom& room, int netNumber,
                                                           ShapeSearchTree& autorouteSearchTree, int roomIdNo);
  bool tryRemoveEdgeLine(int netNumber, ShapeSearchTree& autorouteSearchTree);
  void calculateEdgeIncompleteRoomsOfObstacleExpansionRoom(int fromSideIndex, int toSideIndex,
                                                           maze::AutorouteEngine& autorouteEngine);
  void calculateNewIncompleteRooms(maze::AutorouteEngine& autorouteEngine);

 private:
  static planar::IntOctagonPtr removeNotTouchingBorderLines(const planar::IntOctagon& roomOct,
                                                            const bool* edgeInteriorTouchesObstacle);
  void addSortedNeighbour(SearchTreeObject* searchTreeObject, planar::IntOctagonPtr neighbourShape,
                          planar::IntOctagonPtr intersection);
  void insertIncompleteRoom(maze::AutorouteEngine& autorouteEngine, const OctValues& v);
  void calculateNewIncompleteRoomsForObstacleExpansionRoom(const NeighbourPtr& prevNeighbour,
                                                           const NeighbourPtr& nextNeighbour,
                                                           maze::AutorouteEngine& autorouteEngine);

  ExpansionRoom& fromRoom_;
  planar::IntOctagonPtr roomShape_;
  bool edgeInteriorTouchesObstacle_[8] = {false, false, false, false, false, false, false, false};
};

bool sameObject(const SearchTreeObject* object, const ExpansionRoom* room) {
  return dynamic_cast<const void*>(object) == dynamic_cast<const void*>(room);
}

std::unique_ptr<Neighbours45> Neighbours45::calculateNeighbours(ExpansionRoom& room, int netNumber,
                                                                ShapeSearchTree& autorouteSearchTree,
                                                                int roomIdNo) {
  planar::TileShapePtr roomShape = room.getShape();
  std::shared_ptr<CompleteExpansionRoom> completedRoom;
  if (dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&room) != nullptr) {
    completedRoom = std::make_shared<CompleteFreeSpaceExpansionRoom>(roomShape, room.getLayer(), roomIdNo);
  } else if (dynamic_cast<ObstacleExpansionRoom*>(&room) != nullptr) {
    completedRoom = std::dynamic_pointer_cast<CompleteExpansionRoom>(room.shared_from_this());
  } else {
    logger::warn("Sorted45DegreeRoomNeighbours.calculate_neighbours: unexpected expansion room type");
    return nullptr;
  }
  planar::IntOctagonPtr roomOct = roomShape->boundingOctagon();
  auto result = std::make_unique<Neighbours45>(room, completedRoom);
  std::vector<ShapeTree::TreeEntry> overlappingObjects;
  autorouteSearchTree.overlappingTreeEntries(roomShape.get(), room.getLayer(), overlappingObjects);
  std::stable_sort(overlappingObjects.begin(), overlappingObjects.end(),
                   [](const ShapeTree::TreeEntry& e1, const ShapeTree::TreeEntry& e2) {
                     int idDiff = dynamic_cast<SearchTreeObject*>(e1.object)->getId() -
                                  dynamic_cast<SearchTreeObject*>(e2.object)->getId();
                     if (idDiff != 0) {
                       return idDiff < 0;
                     }
                     return e1.shapeIndexInObject < e2.shapeIndexInObject;
                   });
  auto* fsRoom = dynamic_cast<CompleteFreeSpaceExpansionRoom*>(completedRoom.get());
  auto* obsRoom = dynamic_cast<ObstacleExpansionRoom*>(completedRoom.get());
  for (const ShapeTree::TreeEntry& currentEntry : overlappingObjects) {
    auto* currentObject = dynamic_cast<SearchTreeObject*>(currentEntry.object);
    if (sameObject(currentObject, &room)) {
      continue;
    }
    if (fsRoom != nullptr && !currentObject->isTraceObstacle(netNumber, currentEntry.shapeIndexInObject)) {
      fsRoom->calculateTargetDoors(currentEntry, netNumber, autorouteSearchTree);
      continue;
    }
    planar::TileShapePtr currentShape =
        currentObject->getTreeShape(autorouteSearchTree, currentEntry.shapeIndexInObject);
    planar::IntOctagonPtr currentOct = currentShape->boundingOctagon();
    planar::IntOctagonPtr intersection = roomOct->intersection(*currentOct);
    int dimension = intersection->dimension();
    if (dimension > 1 && obsRoom != nullptr) {
      if (auto* currentItem = dynamic_cast<Item*>(currentObject)) {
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
      continue;
    }
    result->addSortedNeighbour(currentObject, currentOct, intersection);
    if (dimension > 0) {
      ExpansionRoomPtr neighbourRoom;
      if (auto* exRoom = dynamic_cast<ExpansionRoom*>(currentObject)) {
        neighbourRoom = exRoom->shared_from_this();
      } else if (auto* currentItem = dynamic_cast<Item*>(currentObject)) {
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

planar::IntOctagonPtr Neighbours45::removeNotTouchingBorderLines(const planar::IntOctagon& roomOct,
                                                                 const bool* touches) {
  constexpr int crit = planar::Limits::CRIT_INT;
  int leftX = touches[6] ? roomOct.leftX : -crit;
  int bottomY = touches[0] ? roomOct.bottomY : -crit;
  int rightX = touches[2] ? roomOct.rightX : crit;
  int topY = touches[4] ? roomOct.topY : crit;
  int upperLeftDiagonalX = touches[5] ? roomOct.upperLeftDiagonalX : -crit;
  int lowerRightDiagonalX = touches[1] ? roomOct.lowerRightDiagonalX : crit;
  int lowerLeftDiagonalX = touches[7] ? roomOct.lowerLeftDiagonalX : -crit;
  int upperRightDiagonalX = touches[3] ? roomOct.upperRightDiagonalX : crit;
  planar::IntOctagon result(leftX, bottomY, rightX, topY, upperLeftDiagonalX, lowerRightDiagonalX,
                            lowerLeftDiagonalX, upperRightDiagonalX);
  return result.normalize();
}

void Neighbours45::addSortedNeighbour(SearchTreeObject* searchTreeObject, planar::IntOctagonPtr neighbourShape,
                                      planar::IntOctagonPtr intersection) {
  const planar::IntOctagon& is = *intersection;
  const planar::IntOctagon& rs = *roomShape_;
  int firstTouchingSide;
  int lastTouchingSide;
  if (is.bottomY == rs.bottomY && is.lowerLeftDiagonalX > rs.lowerLeftDiagonalX) {
    firstTouchingSide = 0;
  } else if (is.lowerRightDiagonalX == rs.lowerRightDiagonalX && is.bottomY > rs.bottomY) {
    firstTouchingSide = 1;
  } else if (is.rightX == rs.rightX && is.lowerRightDiagonalX < rs.lowerRightDiagonalX) {
    firstTouchingSide = 2;
  } else if (is.upperRightDiagonalX == rs.upperRightDiagonalX && is.rightX < rs.rightX) {
    firstTouchingSide = 3;
  } else if (is.topY == rs.topY && is.upperRightDiagonalX < rs.upperRightDiagonalX) {
    firstTouchingSide = 4;
  } else if (is.upperLeftDiagonalX == rs.upperLeftDiagonalX && is.topY < rs.topY) {
    firstTouchingSide = 5;
  } else if (is.leftX == rs.leftX && is.upperLeftDiagonalX > rs.upperLeftDiagonalX) {
    firstTouchingSide = 6;
  } else if (is.lowerLeftDiagonalX == rs.lowerLeftDiagonalX && is.leftX > rs.leftX) {
    firstTouchingSide = 7;
  } else {
    return;  // lastTouchingSide -1: not added
  }
  if (is.lowerLeftDiagonalX == rs.lowerLeftDiagonalX && is.bottomY > rs.bottomY) {
    lastTouchingSide = 7;
  } else if (is.leftX == rs.leftX && is.lowerLeftDiagonalX > rs.lowerLeftDiagonalX) {
    lastTouchingSide = 6;
  } else if (is.upperLeftDiagonalX == rs.upperLeftDiagonalX && is.leftX > rs.leftX) {
    lastTouchingSide = 5;
  } else if (is.topY == rs.topY && is.upperLeftDiagonalX > rs.upperLeftDiagonalX) {
    lastTouchingSide = 4;
  } else if (is.upperRightDiagonalX == rs.upperRightDiagonalX && is.topY < rs.topY) {
    lastTouchingSide = 3;
  } else if (is.rightX == rs.rightX && is.upperRightDiagonalX < rs.upperRightDiagonalX) {
    lastTouchingSide = 2;
  } else if (is.lowerRightDiagonalX == rs.lowerRightDiagonalX && is.rightX < rs.rightX) {
    lastTouchingSide = 1;
  } else if (is.bottomY == rs.bottomY && is.lowerRightDiagonalX < rs.lowerRightDiagonalX) {
    lastTouchingSide = 0;
  } else {
    return;  // lastTouchingSide -1: not added
  }
  int nextSideNo = firstTouchingSide;
  for (;;) {
    int currentSideIndex = nextSideNo;
    nextSideNo = (nextSideNo + 1) % 8;
    if (!edgeInteriorTouchesObstacle_[currentSideIndex]) {
      bool touchOnlyAtCorner = false;
      if (currentSideIndex == firstTouchingSide) {
        if (is.cornerInt(currentSideIndex)->equals(*rs.cornerInt(nextSideNo))) {
          touchOnlyAtCorner = true;
        }
      }
      if (currentSideIndex == lastTouchingSide) {
        if (is.cornerInt(nextSideNo)->equals(*rs.cornerInt(currentSideIndex))) {
          touchOnlyAtCorner = true;
        }
      }
      if (!touchOnlyAtCorner) {
        edgeInteriorTouchesObstacle_[currentSideIndex] = true;
      }
    }
    if (currentSideIndex == lastTouchingSide) {
      break;
    }
  }
  sortedNeighbours.add(std::make_shared<Neighbour>(Neighbour{searchTreeObject, std::move(neighbourShape),
                                                             std::move(intersection), firstTouchingSide,
                                                             lastTouchingSide}));
}

void Neighbours45::calculateEdgeIncompleteRoomsOfObstacleExpansionRoom(int fromSideIndex, int toSideIndex,
                                                                       maze::AutorouteEngine& autorouteEngine) {
  if (dynamic_cast<ObstacleExpansionRoom*>(&fromRoom_) == nullptr) {
    logger::warn(
        "Sorted45DegreeRoomNeighbours.calculate_side_incomplete_rooms_of_obstacle_expansion_room:"
        " ObstacleExpansionRoom expected for this.fromRoom");
    return;
  }
  planar::IntOctagonPtr boardBoundingOct = autorouteEngine.board->getBoundingBox()->boundingOctagon();
  const planar::IntOctagon& rs = *roomShape_;
  planar::IntPointPtr currentCorner = rs.cornerInt(fromSideIndex);
  int currentSideIndex = fromSideIndex;
  for (;;) {
    int nextSideNo = (currentSideIndex + 1) % 8;
    planar::IntPointPtr nextCorner = rs.cornerInt(nextSideNo);
    // Java never advances currentCorner: it stays the corner of fromSideIndex.
    if (!currentCorner->equals(*nextCorner)) {
      OctValues v(*boardBoundingOct);
      switch (currentSideIndex) {
        case 0: v.uy = rs.bottomY; break;
        case 1: v.ulx = rs.lowerRightDiagonalX; break;
        case 2: v.lx = rs.rightX; break;
        case 3: v.llx = rs.upperRightDiagonalX; break;
        case 4: v.ly = rs.topY; break;
        case 5: v.lrx = rs.upperLeftDiagonalX; break;
        case 6: v.rx = rs.leftX; break;
        case 7: v.urx = rs.lowerLeftDiagonalX; break;
        default:
          logger::warn(
              "SortedOrthoganelRoomNeighbours.calculate_edge_incomplete_rooms_of_obstacle_"
              "expansion_room: currentSideIndex illegal");
          return;
      }
      insertIncompleteRoom(autorouteEngine, v);
    }
    if (currentSideIndex == toSideIndex) {
      break;
    }
    currentSideIndex = nextSideNo;
  }
}

bool Neighbours45::tryRemoveEdgeLine(int netNumber, ShapeSearchTree& autorouteSearchTree) {
  auto* currentIncompleteRoom = dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&fromRoom_);
  if (currentIncompleteRoom == nullptr) {
    return false;
  }
  planar::IntOctagonPtr roomOct = planar::as<planar::IntOctagon>(currentIncompleteRoom->getShape());
  if (roomOct == nullptr || dynamic_cast<const planar::IntBox*>(roomOct.get()) != nullptr) {
    // Java instanceof IntOctagon (IntBox is not an IntOctagon in Java)
    logger::warn("Sorted45DegreeRoomNeighbours.tryRemoveEdgeLine: IntOctagon expected for roomShape type");
    return false;
  }
  double roomArea = roomOct->area();
  bool tryRemoveEdgeLines = false;
  for (int i = 0; i < 8; i++) {
    if (!edgeInteriorTouchesObstacle_[i]) {
      planar::FloatPoint prevCorner = roomShape_->cornerApprox(i);
      planar::FloatPoint nextCorner = roomShape_->cornerApprox(roomShape_->nextNo(i));
      if (prevCorner.distanceSquare(nextCorner) > 1) {
        tryRemoveEdgeLines = true;
        break;
      }
    }
  }
  if (tryRemoveEdgeLines) {
    planar::IntOctagonPtr enlargedOct = removeNotTouchingBorderLines(*roomOct, edgeInteriorTouchesObstacle_);
    planar::TileShapePtr ignoreShape;
    const SearchTreeObject* ignoreObject = nullptr;
    double maxDoorArea = 0;
    for (const ExpansionDoorPtr& currentDoor : completedRoom->getDoors()) {
      if (currentDoor->dimension == 2) {
        CompleteExpansionRoom* otherRoom = currentDoor->otherRoom(completedRoom.get());
        if (auto* freeRoom = dynamic_cast<CompleteFreeSpaceExpansionRoom*>(otherRoom)) {
          planar::TileShapePtr currentDoorShape = currentDoor->getShape();
          double currentDoorArea = currentDoorShape->area();
          if (currentDoorArea > maxDoorArea) {
            maxDoorArea = currentDoorArea;
            ignoreShape = currentDoorShape;
            ignoreObject = freeRoom;
          }
        }
      }
    }
    IncompleteFreeSpaceExpansionRoom enlargedRoom(enlargedOct, currentIncompleteRoom->getLayer(),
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

void Neighbours45::insertIncompleteRoom(maze::AutorouteEngine& autorouteEngine, const OctValues& v) {
  planar::IntOctagonPtr newIncompleteRoomShape =
      planar::IntOctagon(v.lx, v.ly, v.rx, v.uy, v.ulx, v.lrx, v.llx, v.urx).normalize();
  if (newIncompleteRoomShape->dimension() == 2) {
    planar::IntOctagonPtr newContainedShape = roomShape_->intersection(*newIncompleteRoomShape);
    if (!newContainedShape->isEmpty()) {
      int doorDimension = newContainedShape->dimension();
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

void Neighbours45::calculateNewIncompleteRoomsForObstacleExpansionRoom(const NeighbourPtr& prevNeighbour,
                                                                       const NeighbourPtr& nextNeighbour,
                                                                       maze::AutorouteEngine& autorouteEngine) {
  int fromSideIndex = prevNeighbour->lastTouchingSide;
  int toSideIndex = nextNeighbour->firstTouchingSide;
  if (fromSideIndex == toSideIndex && prevNeighbour != nextNeighbour) {
    return;
  }
  planar::IntOctagonPtr boardBoundingOct = autorouteEngine.board->getBoundingBox()->boundingOctagon();
  const planar::IntOctagon& rs = *roomShape_;
  const planar::IntOctagon& pi = *prevNeighbour->intersection;
  const planar::IntOctagon& ni = *nextNeighbour->intersection;
  OctValues v(*boardBoundingOct);
  switch (fromSideIndex) {
    case 0: v.uy = rs.bottomY; v.ulx = pi.lowerRightDiagonalX; break;
    case 1: v.ulx = rs.lowerRightDiagonalX; v.lx = pi.rightX; break;
    case 2: v.lx = rs.rightX; v.llx = pi.upperRightDiagonalX; break;
    case 3: v.llx = rs.upperRightDiagonalX; v.ly = pi.topY; break;
    case 4: v.ly = rs.topY; v.lrx = pi.upperLeftDiagonalX; break;
    case 5: v.lrx = rs.upperLeftDiagonalX; v.rx = pi.leftX; break;
    case 6: v.rx = rs.leftX; v.urx = pi.lowerLeftDiagonalX; break;
    case 7: v.urx = rs.lowerLeftDiagonalX; v.uy = pi.bottomY; break;
    default: break;
  }
  insertIncompleteRoom(autorouteEngine, v);
  v = OctValues(*boardBoundingOct);
  switch (toSideIndex) {
    case 0: v.uy = rs.bottomY; v.urx = ni.lowerLeftDiagonalX; break;
    case 1: v.ulx = rs.lowerRightDiagonalX; v.uy = ni.bottomY; break;
    case 2: v.lx = rs.rightX; v.ulx = ni.lowerRightDiagonalX; break;
    case 3: v.llx = rs.upperRightDiagonalX; v.lx = ni.rightX; break;
    case 4: v.ly = rs.topY; v.llx = ni.upperRightDiagonalX; break;
    case 5: v.lrx = rs.upperLeftDiagonalX; v.ly = ni.topY; break;
    case 6: v.rx = rs.leftX; v.lrx = ni.upperLeftDiagonalX; break;
    case 7: v.urx = rs.lowerLeftDiagonalX; v.rx = ni.leftX; break;
    default: break;
  }
  insertIncompleteRoom(autorouteEngine, v);
  int currentFromSideNo = (fromSideIndex + 1) % 8;
  if (currentFromSideNo == toSideIndex) {
    return;
  }
  int currentToSideNo = (toSideIndex + 7) % 8;
  calculateEdgeIncompleteRoomsOfObstacleExpansionRoom(currentFromSideNo, currentToSideNo, autorouteEngine);
}

void Neighbours45::calculateNewIncompleteRooms(maze::AutorouteEngine& autorouteEngine) {
  planar::IntOctagonPtr boardBoundingOct = autorouteEngine.board->getBoundingBox()->boundingOctagon();
  std::vector<NeighbourPtr> neighbours = sortedNeighbours.toVector();
  NeighbourPtr prevNeighbour = neighbours.back();
  bool fromObstacleRoom = dynamic_cast<ObstacleExpansionRoom*>(&fromRoom_) != nullptr;
  if (fromObstacleRoom && neighbours.size() == 1) {
    calculateNewIncompleteRoomsForObstacleExpansionRoom(prevNeighbour, prevNeighbour, autorouteEngine);
    return;
  }
  for (const NeighbourPtr& nextNeighbour : neighbours) {
    bool insert;
    planar::IntOctagonPtr intersection = nextNeighbour->intersection->intersection(*prevNeighbour->intersection);
    if (intersection->isEmpty()) {
      insert = true;
    } else if (intersection->dimension() >= 1) {
      insert = false;
    } else if (prevNeighbour->lastTouchingSide == nextNeighbour->firstTouchingSide) {
      insert = false;
    } else {
      insert = prevNeighbour->lastTouchingSide != (nextNeighbour->firstTouchingSide + 1) % 8;
    }
    if (insert) {
      if (fromObstacleRoom && nextNeighbour->firstTouchingSide != prevNeighbour->lastTouchingSide) {
        calculateNewIncompleteRoomsForObstacleExpansionRoom(prevNeighbour, nextNeighbour, autorouteEngine);
      } else {
        const planar::IntOctagon& pi = *prevNeighbour->intersection;
        const planar::IntOctagon& ni = *nextNeighbour->intersection;
        OctValues v(*boardBoundingOct);
        switch (nextNeighbour->firstTouchingSide) {
          case 0:
            if (pi.lowerLeftDiagonalX < ni.lowerLeftDiagonalX) {
              v.urx = ni.lowerLeftDiagonalX;
              v.uy = pi.bottomY;
              if (prevNeighbour->lastTouchingSide == 0) v.ulx = pi.lowerRightDiagonalX;
            } else if (pi.lowerLeftDiagonalX > ni.lowerLeftDiagonalX) {
              v.rx = ni.leftX;
              v.urx = pi.lowerLeftDiagonalX;
            } else {
              v.urx = ni.lowerLeftDiagonalX;
            }
            break;
          case 1:
            if (pi.bottomY < ni.bottomY) {
              v.uy = ni.bottomY;
              v.ulx = pi.lowerRightDiagonalX;
              if (prevNeighbour->lastTouchingSide == 1) v.lx = pi.rightX;
            } else if (pi.bottomY > ni.bottomY) {
              v.uy = pi.bottomY;
              v.urx = ni.lowerLeftDiagonalX;
            } else {
              v.uy = ni.bottomY;
            }
            break;
          case 2:
            if (pi.lowerRightDiagonalX > ni.lowerRightDiagonalX) {
              v.ulx = ni.lowerRightDiagonalX;
              v.lx = pi.rightX;
              if (prevNeighbour->lastTouchingSide == 2) v.llx = pi.upperRightDiagonalX;
            } else if (pi.lowerRightDiagonalX < ni.lowerRightDiagonalX) {
              v.uy = ni.bottomY;
              v.ulx = pi.lowerRightDiagonalX;
            } else {
              v.ulx = ni.lowerRightDiagonalX;
            }
            break;
          case 3:
            if (pi.rightX > ni.rightX) {
              v.lx = ni.rightX;
              v.llx = pi.upperRightDiagonalX;
              if (prevNeighbour->lastTouchingSide == 3) v.ly = pi.topY;
            } else if (pi.rightX < ni.rightX) {
              v.lx = pi.rightX;
              v.ulx = ni.lowerRightDiagonalX;
            } else {
              v.lx = ni.rightX;
            }
            break;
          case 4:
            if (pi.upperRightDiagonalX > ni.upperRightDiagonalX) {
              v.llx = ni.upperRightDiagonalX;
              v.ly = pi.topY;
              if (prevNeighbour->lastTouchingSide == 4) v.lrx = pi.upperLeftDiagonalX;
            } else if (pi.upperRightDiagonalX < ni.upperRightDiagonalX) {
              v.lx = ni.rightX;
              v.llx = pi.upperRightDiagonalX;
            } else {
              v.llx = ni.upperRightDiagonalX;
            }
            break;
          case 5:
            if (pi.topY > ni.topY) {
              v.ly = ni.topY;
              v.lrx = pi.upperLeftDiagonalX;
              if (prevNeighbour->lastTouchingSide == 5) v.rx = pi.leftX;
            } else if (pi.topY < ni.topY) {
              v.ly = pi.topY;
              v.llx = ni.upperRightDiagonalX;
            } else {
              v.ly = ni.topY;
            }
            break;
          case 6:
            if (pi.upperLeftDiagonalX < ni.upperLeftDiagonalX) {
              v.lrx = ni.upperLeftDiagonalX;
              v.rx = pi.leftX;
              if (prevNeighbour->lastTouchingSide == 6) v.urx = pi.lowerLeftDiagonalX;
            } else if (pi.upperLeftDiagonalX > ni.upperLeftDiagonalX) {
              v.ly = ni.topY;
              v.lrx = pi.upperLeftDiagonalX;
            } else {
              v.lrx = ni.upperLeftDiagonalX;
            }
            break;
          case 7:
            if (pi.leftX < ni.leftX) {
              v.rx = ni.leftX;
              v.urx = pi.lowerLeftDiagonalX;
              if (prevNeighbour->lastTouchingSide == 7) v.uy = pi.bottomY;
            } else if (pi.leftX > ni.leftX) {
              v.rx = pi.leftX;
              v.lrx = ni.upperLeftDiagonalX;
            } else {
              v.rx = ni.leftX;
            }
            break;
          default:
            logger::warn("Sorted45DegreeRoomNeighbour.calculate_new_incomplete: illegal touching side");
            break;
        }
        insertIncompleteRoom(autorouteEngine, v);
      }
    }
    prevNeighbour = nextNeighbour;
  }
}

}  // namespace

std::shared_ptr<CompleteExpansionRoom> calculate45DegreeRoomNeighbours(ExpansionRoom& room,
                                                                       maze::AutorouteEngine& autorouteEngine) {
  int netNumber = autorouteEngine.getNetNumber();
  std::unique_ptr<Neighbours45> roomNeighbours = Neighbours45::calculateNeighbours(
      room, netNumber, autorouteEngine.autorouteSearchTree, autorouteEngine.generateRoomIdNo());
  if (roomNeighbours == nullptr) {
    return nullptr;
  }
  bool edgeRemoved = roomNeighbours->tryRemoveEdgeLine(netNumber, autorouteEngine.autorouteSearchTree);
  std::shared_ptr<CompleteExpansionRoom> result = roomNeighbours->completedRoom;
  if (edgeRemoved) {
    autorouteEngine.removeAllDoors(*result);
    return calculate45DegreeRoomNeighbours(room, autorouteEngine);
  }
  if (roomNeighbours->sortedNeighbours.empty()) {
    if (dynamic_cast<ObstacleExpansionRoom*>(result.get()) != nullptr) {
      roomNeighbours->calculateEdgeIncompleteRoomsOfObstacleExpansionRoom(0, 7, autorouteEngine);
    }
  } else {
    roomNeighbours->calculateNewIncompleteRooms(autorouteEngine);
  }
  return result;
}

}  // namespace freerouting::autoroute::expansion
