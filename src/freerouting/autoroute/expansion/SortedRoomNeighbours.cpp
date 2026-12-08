// Port of app.freerouting.autoroute.expansion.SortedRoomNeighbours

#include "freerouting/autoroute/expansion/SortedRoomNeighbours.hpp"

#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/datastructures/JavaTreeSet.hpp"
#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::autoroute::expansion {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::searchtree::SearchTreeObject;
using board::searchtree::ShapeSearchTree;
using datastructures::ShapeTree;
using logger = freerouting::logger::FRLogger;

namespace {

/// Java inner class SortedRoomNeighbour.
struct SortedRoomNeighbour {
  static constexpr double c_dist_tolerance = 1;

  const planar::TileShape* roomShape;  // the outer roomShape
  SearchTreeObject* searchTreeObject;
  planar::TileShapePtr neighbourShape;
  planar::TileShapePtr intersection;
  int touchingSideNoOfRoom;
  int touchingSideNoOfNeighbourRoom;
  bool roomTouchIsCorner;
  bool neighbourRoomTouchIsCorner;
  planar::PointPtr precalculatedFirstCorner;
  planar::PointPtr precalculatedLastCorner;

  planar::PointPtr firstCorner() {
    if (precalculatedFirstCorner == nullptr) {
      if (roomTouchIsCorner) {
        precalculatedFirstCorner = roomShape->corner(touchingSideNoOfRoom);
      } else if (neighbourRoomTouchIsCorner) {
        precalculatedFirstCorner = neighbourShape->corner(touchingSideNoOfNeighbourRoom);
      } else {
        planar::PointPtr currentFirstCorner =
            neighbourShape->corner(neighbourShape->nextNo(touchingSideNoOfNeighbourRoom));
        planar::LinePtr prevLine = roomShape->borderLine(roomShape->prevNo(touchingSideNoOfRoom));
        if (prevLine->sideOf(*currentFirstCorner) == planar::Side::ON_THE_RIGHT) {
          precalculatedFirstCorner = currentFirstCorner;
        } else {
          precalculatedFirstCorner = roomShape->corner(touchingSideNoOfRoom);
        }
      }
    }
    return precalculatedFirstCorner;
  }

  planar::PointPtr lastCorner() {
    if (precalculatedLastCorner == nullptr) {
      if (roomTouchIsCorner) {
        precalculatedLastCorner = roomShape->corner(touchingSideNoOfRoom);
      } else if (neighbourRoomTouchIsCorner) {
        precalculatedLastCorner = neighbourShape->corner(touchingSideNoOfNeighbourRoom);
      } else {
        planar::PointPtr currentLastCorner = neighbourShape->corner(touchingSideNoOfNeighbourRoom);
        planar::LinePtr nextLine = roomShape->borderLine(roomShape->nextNo(touchingSideNoOfRoom));
        if (nextLine->sideOf(*currentLastCorner) == planar::Side::ON_THE_RIGHT) {
          precalculatedLastCorner = currentLastCorner;
        } else {
          precalculatedLastCorner = roomShape->corner(roomShape->nextNo(touchingSideNoOfRoom));
        }
      }
    }
    return precalculatedLastCorner;
  }

  int compareTo(SortedRoomNeighbour& other) {
    int compareValue = this->touchingSideNoOfRoom - other.touchingSideNoOfRoom;
    if (compareValue != 0) {
      return compareValue;
    }
    planar::FloatPoint compareCorner = roomShape->cornerApprox(touchingSideNoOfRoom);
    double thisDistance = this->firstCorner()->toFloat().distance(compareCorner);
    double otherDistance = other.firstCorner()->toFloat().distance(compareCorner);
    double deltaDistance = thisDistance - otherDistance;
    if (std::abs(deltaDistance) <= c_dist_tolerance) {
      if (this->firstCorner()->equals(*other.firstCorner())) {
        double thisDistance2 = this->lastCorner()->toFloat().distance(compareCorner);
        double otherDistance2 = other.lastCorner()->toFloat().distance(compareCorner);
        deltaDistance = thisDistance2 - otherDistance2;
        if (std::abs(deltaDistance) <= c_dist_tolerance) {
          if (this->neighbourRoomTouchIsCorner && other.neighbourRoomTouchIsCorner) {
            int compareLineNo = touchingSideNoOfRoom;
            if (roomTouchIsCorner) {
              compareLineNo = roomShape->prevNo(compareLineNo);
            }
            planar::DirectionPtr compareDir = roomShape->borderLine(compareLineNo)->direction()->opposite();
            planar::LinePtr thisCompareLine = this->neighbourShape->borderLine(this->touchingSideNoOfNeighbourRoom);
            planar::LinePtr otherCompareLine = other.neighbourShape->borderLine(other.touchingSideNoOfNeighbourRoom);
            deltaDistance =
                compareDir->compareFrom(*thisCompareLine->direction(), *otherCompareLine->direction());
          }
        }
      }
    }
    int res = datastructures::signum::asInt(deltaDistance);
    if (res == 0) {
      res = this->searchTreeObject->getId() - other.searchTreeObject->getId();
    }
    return res;
  }
};

using NeighbourPtr = std::shared_ptr<SortedRoomNeighbour>;

/// Java instance state of SortedRoomNeighbours.
struct Neighbours {
  Neighbours(ExpansionRoom& fromRoom, std::shared_ptr<CompleteExpansionRoom> completedRoom)
      : fromRoom(fromRoom),
        completedRoom(std::move(completedRoom)),
        roomShape(this->completedRoom->getShape()),
        sortedNeighbours([](const NeighbourPtr& a, const NeighbourPtr& b) { return a->compareTo(*b); }) {}

  ExpansionRoom& fromRoom;
  std::shared_ptr<CompleteExpansionRoom> completedRoom;
  planar::TileShapePtr roomShape;
  datastructures::JavaTreeSet<NeighbourPtr> sortedNeighbours;
  std::vector<ShapeTree::TreeEntry> ownNetObjects;

  void addSortedNeighbour(SearchTreeObject* searchTreeObject, planar::TileShapePtr neighbourShape,
                          planar::TileShapePtr intersection, int touchingSideNoOfRoom,
                          int touchingSideNoOfNeighbourRoom, bool roomTouchIsCorner,
                          bool neighbourRoomTouchIsCorner) {
    auto newNeighbour = std::make_shared<SortedRoomNeighbour>(SortedRoomNeighbour{
        roomShape.get(), searchTreeObject, std::move(neighbourShape), std::move(intersection),
        touchingSideNoOfRoom, touchingSideNoOfNeighbourRoom, roomTouchIsCorner,
        neighbourRoomTouchIsCorner, nullptr, nullptr});
    sortedNeighbours.add(newNeighbour);
  }

  bool tryRemoveEdge(int netNumber, ShapeSearchTree& autorouteSearchTree);
  void calculateNewIncompleteRooms(maze::AutorouteEngine& autorouteEngine);
};

std::shared_ptr<CompleteExpansionRoom> asCompleteRoomPtr(ExpansionRoom& room) {
  return std::dynamic_pointer_cast<CompleteExpansionRoom>(room.shared_from_this());
}

bool sameObject(const SearchTreeObject* object, const ExpansionRoom* room) {
  return dynamic_cast<const void*>(object) == dynamic_cast<const void*>(room);
}

std::unique_ptr<Neighbours> calculateNeighbours(ExpansionRoom& room, int netNumber,
                                                ShapeSearchTree& autorouteSearchTree, int roomIdNo) {
  planar::TileShapePtr roomShape = room.getShape();
  std::shared_ptr<CompleteExpansionRoom> completedRoom;
  if (dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&room) != nullptr) {
    completedRoom = std::make_shared<CompleteFreeSpaceExpansionRoom>(roomShape, room.getLayer(), roomIdNo);
  } else if (dynamic_cast<ObstacleExpansionRoom*>(&room) != nullptr) {
    completedRoom = asCompleteRoomPtr(room);
  } else {
    logger::warn("SortedRoomNeighbours.calculate: unexpected expansion room type");
    return nullptr;
  }
  auto result = std::make_unique<Neighbours>(room, completedRoom);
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
  bool roomIsIncomplete = dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&room) != nullptr;
  for (const ShapeTree::TreeEntry& currentEntry : overlappingObjects) {
    auto* currentObject = dynamic_cast<SearchTreeObject*>(currentEntry.object);
    if (sameObject(currentObject, &room)) {
      continue;
    }
    if (roomIsIncomplete && !currentObject->isTraceObstacle(netNumber, currentEntry.shapeIndexInObject)) {
      result->ownNetObjects.push_back(currentEntry);
      continue;
    }
    planar::TileShapePtr currentShape =
        currentObject->getTreeShape(autorouteSearchTree, currentEntry.shapeIndexInObject);
    planar::TileShapePtr intersection = roomShape->intersection(*currentShape);
    int dimension = intersection->dimension();
    if (dimension > 1) {
      auto* obstacleRoom = dynamic_cast<ObstacleExpansionRoom*>(completedRoom.get());
      auto* currentItem = dynamic_cast<Item*>(currentObject);
      if (obstacleRoom != nullptr && currentItem != nullptr) {
        if (currentItem->isRoutable()) {
          ItemAutorouteInfo& itemInfo = currentItem->getAutorouteInfo();
          std::shared_ptr<ObstacleExpansionRoom> currentOverlapRoom =
              itemInfo.getExpansionRoom(currentEntry.shapeIndexInObject, autorouteSearchTree);
          if (currentOverlapRoom == nullptr) throwJavaNullPointer("SortedRoomNeighbours: overlap room");
          obstacleRoom->createOverlapDoor(*currentOverlapRoom);
        }
      } else {
        logger::trace("SortedRoomNeighbours.calculate: unexpected area overlap of free space expansion room");
      }
      continue;
    }
    if (dimension < 0) {
      logger::debug("SortedRoomNeighbours.calculate: dimension >= 0 expected");
      continue;
    }
    if (dimension == 1) {
      std::vector<int> touchingSides = roomShape->touchingSides(*currentShape);
      if (touchingSides.size() != 2) {
        logger::debug("SortedRoomNeighbours.calculate: touchingSides length 2 expected");
        continue;
      }
      result->addSortedNeighbour(currentObject, currentShape, intersection, touchingSides[0],
                                 touchingSides[1], false, false);
      ExpansionRoomPtr neighbourRoom;
      if (auto* targetExpansionRoom = dynamic_cast<ExpansionRoom*>(currentObject)) {
        neighbourRoom = targetExpansionRoom->shared_from_this();
      } else if (auto* currentItem = dynamic_cast<Item*>(currentObject)) {
        if (currentItem->isRoutable()) {
          ItemAutorouteInfo& itemInfo = currentItem->getAutorouteInfo();
          neighbourRoom = itemInfo.getExpansionRoom(currentEntry.shapeIndexInObject, autorouteSearchTree);
        }
      }
      if (neighbourRoom != nullptr) {
        if (SortedRoomNeighbours::insertDoorOk(*completedRoom, *neighbourRoom, *intersection)) {
          ExpansionDoorPtr newDoor = ExpansionDoor::create(completedRoom, neighbourRoom, 1);
          neighbourRoom->addDoor(newDoor);
          completedRoom->addDoor(newDoor);
        }
      }
    } else {
      planar::PointPtr touchingPoint = intersection->corner(0);
      int roomCornerNo = roomShape->equalsCorner(*touchingPoint);
      bool roomTouchIsCorner;
      int touchingSideNoOfRoom;
      if (roomCornerNo >= 0) {
        roomTouchIsCorner = true;
        touchingSideNoOfRoom = roomCornerNo;
      } else {
        roomTouchIsCorner = false;
        touchingSideNoOfRoom = roomShape->containsOnBorderLineNo(*touchingPoint);
        if (touchingSideNoOfRoom < 0) {
          logger::debug("SortedRoomNeighbours.calculate: touchingSideNoOfRoom >= 0 expected");
        }
      }
      int neighbourRoomCornerNo = currentShape->equalsCorner(*touchingPoint);
      bool neighbourRoomTouchIsCorner;
      int touchingSideNoOfNeighbourRoom;
      if (neighbourRoomCornerNo >= 0) {
        neighbourRoomTouchIsCorner = true;
        touchingSideNoOfNeighbourRoom = currentShape->prevNo(neighbourRoomCornerNo);
      } else {
        neighbourRoomTouchIsCorner = false;
        touchingSideNoOfNeighbourRoom = currentShape->containsOnBorderLineNo(*touchingPoint);
        if (touchingSideNoOfNeighbourRoom < 0) {
          logger::debug("SortedRoomNeighbours.calculate: touchingSideNoOfNeighbourRoom >= 0 expected");
        }
      }
      result->addSortedNeighbour(currentObject, currentShape, intersection, touchingSideNoOfRoom,
                                 touchingSideNoOfNeighbourRoom, roomTouchIsCorner,
                                 neighbourRoomTouchIsCorner);
    }
  }
  return result;
}

void calculateIncompleteRoomsWithEmptyNeighbours(ObstacleExpansionRoom& room,
                                                 maze::AutorouteEngine& autorouteEngine) {
  planar::TileShapePtr roomShape = room.getShape();
  for (int i = 0; i < roomShape->borderLineCount(); i++) {
    planar::LinePtr currentLine = roomShape->borderLine(i);
    if (SortedRoomNeighbours::insertDoorOk(room, currentLine)) {
      auto newRoomShape = std::make_shared<planar::Simplex>(std::vector<planar::LinePtr>{currentLine->opposite()});
      planar::TileShapePtr newContainedShape = roomShape->intersection(*newRoomShape);
      IncompleteFreeSpaceExpansionRoomPtr newRoom =
          autorouteEngine.addIncompleteExpansionRoom(newRoomShape, room.getLayer(), newContainedShape);
      ExpansionDoorPtr newDoor = ExpansionDoor::create(room.shared_from_this(), newRoom, 1);
      room.addDoor(newDoor);
      newRoom->addDoor(newDoor);
    }
  }
}

void calculateTargetDoors(CompleteFreeSpaceExpansionRoom& room,
                          const std::vector<ShapeTree::TreeEntry>& ownNetObjects,
                          maze::AutorouteEngine& autorouteEngine) {
  if (!ownNetObjects.empty()) {
    room.setNetDependent();
  }
  for (const ShapeTree::TreeEntry& currentEntry : ownNetObjects) {
    auto* currentItem = dynamic_cast<Item*>(currentEntry.object);
    if (currentItem != nullptr && currentItem->isConnectableType()) {
      if (currentItem->containsNet(autorouteEngine.getNetNumber())) {
        planar::TileShapePtr currentConnectionShape = currentItem->getTraceConnectionShape(
            autorouteEngine.autorouteSearchTree, currentEntry.shapeIndexInObject);
        if (currentConnectionShape != nullptr && room.getShape()->intersects(*currentConnectionShape)) {
          TargetItemExpansionDoorPtr newTargetDoor = TargetItemExpansionDoor::create(
              currentItem, currentEntry.shapeIndexInObject, asCompleteRoomPtr(room),
              autorouteEngine.autorouteSearchTree);
          room.addTargetDoor(newTargetDoor);
        }
      }
    }
  }
}

bool Neighbours::tryRemoveEdge(int netNumber, ShapeSearchTree& autorouteSearchTree) {
  auto* currentIncompleteRoom = dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&fromRoom);
  if (currentIncompleteRoom == nullptr) {
    return false;
  }
  int removeEdgeNo = -1;
  planar::SimplexPtr roomSimplex = currentIncompleteRoom->getShape()->toSimplex();
  double roomShapeArea = roomSimplex->area();
  int prevEdgeNo = -1;
  int currentEdgeNo = 0;
  for (const NeighbourPtr& nextNeighbour : sortedNeighbours.toVector()) {
    if (nextNeighbour->touchingSideNoOfRoom == prevEdgeNo) {
      continue;
    }
    if (nextNeighbour->touchingSideNoOfRoom == currentEdgeNo) {
      prevEdgeNo = currentEdgeNo;
      ++currentEdgeNo;
    } else {
      removeEdgeNo = currentEdgeNo;
      break;
    }
  }
  if (removeEdgeNo < 0 && currentEdgeNo < roomSimplex->borderLineCount()) {
    removeEdgeNo = currentEdgeNo;
  }
  if (removeEdgeNo >= 0) {
    planar::SimplexPtr enlargedShape = roomSimplex->removeBorderLine(removeEdgeNo);
    IncompleteFreeSpaceExpansionRoom enlargedRoom(enlargedShape, currentIncompleteRoom->getLayer(),
                                                  currentIncompleteRoom->getContainedShape());
    ShapeSearchTree::IncompleteRooms newRooms =
        autorouteSearchTree.completeShape(enlargedRoom, netNumber, nullptr, nullptr);
    if (newRooms.size() != 1) {
      logger::trace("AutorouteEngine.calculate_doors: 1 completed shape expected");
      return false;
    }
    const auto& newRoom = newRooms.front();
    if (newRoom->getShape()->area() > roomShapeArea) {
      currentIncompleteRoom->setShape(newRoom->getShape());
      currentIncompleteRoom->setContainedShape(newRoom->getContainedShape());
      return true;
    }
  }
  return false;
}

void Neighbours::calculateNewIncompleteRooms(maze::AutorouteEngine& autorouteEngine) {
  std::vector<NeighbourPtr> neighbours = sortedNeighbours.toVector();
  const NeighbourPtr lastNeighbour = neighbours.back();
  NeighbourPtr prevNeighbour = lastNeighbour;
  planar::SimplexPtr roomSimplex = fromRoom.getShape()->toSimplex();
  for (const NeighbourPtr& nextNeighbour : neighbours) {
    int firstTouchingSideNo = prevNeighbour->touchingSideNoOfRoom;
    int lastTouchingSideNo = nextNeighbour->touchingSideNoOfRoom;
    int currentNextNo = roomSimplex->nextNo(firstTouchingSideNo);
    bool intersectionWithPrevNeighbourEndsAtCorner =
        (firstTouchingSideNo != lastTouchingSideNo || prevNeighbour == lastNeighbour) &&
        prevNeighbour->lastCorner()->equals(*roomSimplex->corner(currentNextNo));
    bool intersectionWithNextNeighbourStartsAtCorner =
        (firstTouchingSideNo != lastTouchingSideNo || prevNeighbour == lastNeighbour) &&
        nextNeighbour->firstCorner()->equals(*roomSimplex->corner(lastTouchingSideNo));
    if (intersectionWithPrevNeighbourEndsAtCorner) {
      firstTouchingSideNo = currentNextNo;
    }
    if (intersectionWithNextNeighbourStartsAtCorner) {
      lastTouchingSideNo = roomSimplex->prevNo(lastTouchingSideNo);
    }
    bool neighboursTouch = false;
    if (neighbours.size() > 1) {
      neighboursTouch = prevNeighbour->lastCorner()->equals(*nextNeighbour->firstCorner());
    }
    if (!neighboursTouch) {
      int lastBoundingLineNo = prevNeighbour->touchingSideNoOfNeighbourRoom;
      if (!(intersectionWithPrevNeighbourEndsAtCorner || prevNeighbour->roomTouchIsCorner)) {
        lastBoundingLineNo = prevNeighbour->neighbourShape->prevNo(lastBoundingLineNo);
      }
      int firstBoundingLineNo = nextNeighbour->touchingSideNoOfNeighbourRoom;
      if (!(intersectionWithNextNeighbourStartsAtCorner || nextNeighbour->neighbourRoomTouchIsCorner)) {
        firstBoundingLineNo = nextNeighbour->neighbourShape->nextNo(firstBoundingLineNo);
      }
      planar::LinePtr startEdgeLine = nextNeighbour->neighbourShape->borderLine(firstBoundingLineNo)->opposite();
      planar::LinePtr middleEdgeLine;
      int currentTouchingSideNo = lastTouchingSideNo;
      bool firstTime = true;
      for (;;) {
        bool cornerCutOff = false;
        if (auto* incompleteRoom = dynamic_cast<IncompleteFreeSpaceExpansionRoom*>(&fromRoom)) {
          if (currentTouchingSideNo == lastTouchingSideNo && firstTouchingSideNo != lastTouchingSideNo) {
            planar::IntPointPtr cutLineStart = prevNeighbour->lastCorner()->toFloat().round();
            planar::IntPointPtr cutLineEnd = nextNeighbour->firstCorner()->toFloat().round();
            auto cutLine = std::make_shared<planar::Line>(*cutLineStart, *cutLineEnd);
            planar::TileShapePtr cutHalfPlane = planar::TileShape::getInstance(cutLine);
            auto* completeFreeRoom = dynamic_cast<CompleteFreeSpaceExpansionRoom*>(completedRoom.get());
            if (completeFreeRoom == nullptr) throw std::bad_cast();  // Java ClassCastException
            completeFreeRoom->setShape(completedRoom->getShape()->intersection(*cutHalfPlane));
            cornerCutOff = incompleteRoom->getContainedShape()->sideOf(*cutLine) == planar::Side::ON_THE_LEFT;
            if (cornerCutOff) {
              middleEdgeLine = cutLine->opposite();
            }
          }
        }
        const int nextTouchingSideNo = roomSimplex->prevNo(currentTouchingSideNo);
        if (!cornerCutOff) {
          middleEdgeLine = roomSimplex->borderLine(currentTouchingSideNo)->opposite();
        }
        planar::DirectionPtr middleLineDir = middleEdgeLine->direction();
        bool lastTime =
            (currentTouchingSideNo == firstTouchingSideNo && !(prevNeighbour == lastNeighbour && firstTime)) ||
            cornerCutOff;
        planar::LinePtr endEdgeLine;
        if (lastTime) {
          endEdgeLine = prevNeighbour->neighbourShape->borderLine(lastBoundingLineNo)->opposite();
          if (endEdgeLine->direction()->sideOf(*middleLineDir) != planar::Side::ON_THE_LEFT) {
            endEdgeLine = nullptr;
          }
        }
        if (startEdgeLine != nullptr &&
            middleLineDir->sideOf(*startEdgeLine->direction()) != planar::Side::ON_THE_LEFT) {
          startEdgeLine = nullptr;
        }
        std::vector<planar::LinePtr> newEdgeLines;
        if (startEdgeLine != nullptr) {
          newEdgeLines.push_back(startEdgeLine);
        }
        newEdgeLines.push_back(middleEdgeLine);
        if (endEdgeLine != nullptr) {
          newEdgeLines.push_back(endEdgeLine);
        }
        planar::SimplexPtr newRoomShape = planar::Simplex::getInstance(newEdgeLines);
        if (!newRoomShape->isEmpty()) {
          planar::TileShapePtr newContainedShape = completedRoom->getShape()->intersection(*newRoomShape);
          if (!newContainedShape->isEmpty()) {
            IncompleteFreeSpaceExpansionRoomPtr newRoom = autorouteEngine.addIncompleteExpansionRoom(
                newRoomShape, fromRoom.getLayer(), newContainedShape);
            ExpansionDoorPtr newDoor = ExpansionDoor::create(completedRoom, newRoom, 1);
            completedRoom->addDoor(newDoor);
            newRoom->addDoor(newDoor);
          }
        }
        if (lastTime) {
          break;
        }
        currentTouchingSideNo = nextTouchingSideNo;
        startEdgeLine = nullptr;
        firstTime = false;
      }
    }
    prevNeighbour = nextNeighbour;
  }
}

}  // namespace

std::shared_ptr<CompleteExpansionRoom> SortedRoomNeighbours::complete(ExpansionRoom& room,
                                                                      maze::AutorouteEngine& autorouteEngine) {
  switch (selectCalculationMode(autorouteEngine.autorouteSearchTree)) {
    case CalculationMode::ORTHOGONAL:
      return calculateOrthogonalRoomNeighbours(room, autorouteEngine);
    case CalculationMode::DEGREE_45:
      return calculate45DegreeRoomNeighbours(room, autorouteEngine);
    case CalculationMode::ANY_ANGLE:
      return calculate(room, autorouteEngine);
  }
  return nullptr;
}

SortedRoomNeighbours::CalculationMode SortedRoomNeighbours::selectCalculationMode(
    const ShapeSearchTree& searchTree) {
  if (dynamic_cast<const board::searchtree::ShapeSearchTree90Degree*>(&searchTree) != nullptr) {
    return CalculationMode::ORTHOGONAL;
  }
  if (dynamic_cast<const board::searchtree::ShapeSearchTree45Degree*>(&searchTree) != nullptr) {
    return CalculationMode::DEGREE_45;
  }
  return CalculationMode::ANY_ANGLE;
}

std::shared_ptr<CompleteExpansionRoom> SortedRoomNeighbours::calculate(ExpansionRoom& room,
                                                                       maze::AutorouteEngine& autorouteEngine) {
  int netNumber = autorouteEngine.getNetNumber();
  std::unique_ptr<Neighbours> roomNeighbours = calculateNeighbours(
      room, netNumber, autorouteEngine.autorouteSearchTree, autorouteEngine.generateRoomIdNo());
  if (roomNeighbours == nullptr) throwJavaNullPointer("SortedRoomNeighbours.calculate");
  bool edgeRemoved = roomNeighbours->tryRemoveEdge(netNumber, autorouteEngine.autorouteSearchTree);
  std::shared_ptr<CompleteExpansionRoom> result = roomNeighbours->completedRoom;
  if (edgeRemoved) {
    autorouteEngine.removeAllDoors(*result);
    return calculate(room, autorouteEngine);
  }
  if (roomNeighbours->sortedNeighbours.empty()) {
    if (dynamic_cast<ObstacleExpansionRoom*>(result.get()) != nullptr) {
      calculateIncompleteRoomsWithEmptyNeighbours(dynamic_cast<ObstacleExpansionRoom&>(room), autorouteEngine);
    }
  } else {
    roomNeighbours->calculateNewIncompleteRooms(autorouteEngine);
    if (result->getShape()->dimension() < 2) {
      logger::trace(
          "AutorouteEngine.calculate_new_incomplete_rooms_with_more_than_1_neighbour: "
          "unexpected dimension for smoothened_shape");
    }
  }
  if (auto* freeRoom = dynamic_cast<CompleteFreeSpaceExpansionRoom*>(result.get())) {
    calculateTargetDoors(*freeRoom, roomNeighbours->ownNetObjects, autorouteEngine);
  }
  return result;
}

bool SortedRoomNeighbours::insertDoorOk(ExpansionRoom& room1, ExpansionRoom& room2,
                                        const planar::TileShape& doorShape) {
  if (room1.doorExists(&room2)) {
    return false;
  }
  auto* obsRoom1 = dynamic_cast<ObstacleExpansionRoom*>(&room1);
  auto* obsRoom2 = dynamic_cast<ObstacleExpansionRoom*>(&room2);
  if (obsRoom1 != nullptr && obsRoom2 != nullptr) {
    return obsRoom1->getItem()->sharesNet(*obsRoom2->getItem());
  }
  if (obsRoom1 == nullptr && obsRoom2 == nullptr) {
    return true;
  }
  planar::LinePtr doorLine;
  planar::PointPtr prevCorner = doorShape.corner(0);
  int cornerCount = doorShape.borderLineCount();
  for (int i = 1; i < cornerCount; i++) {
    planar::PointPtr currentCorner = doorShape.corner(i);
    if (!currentCorner->equals(*prevCorner)) {
      doorLine = doorShape.borderLine(i - 1);
      break;
    }
    prevCorner = currentCorner;
  }
  if (obsRoom1 != nullptr) {
    if (!insertDoorOk(*obsRoom1, doorLine)) {
      return false;
    }
  }
  if (obsRoom2 != nullptr) {
    return insertDoorOk(*obsRoom2, doorLine);
  }
  return true;
}

bool SortedRoomNeighbours::insertDoorOk(ObstacleExpansionRoom& room, const planar::LinePtr& doorLine) {
  if (doorLine == nullptr) {
    logger::warn("SortedRoomNeighbours.insert_door_ok: doorLine is null");
    return false;
  }
  Item* currentItem = room.getItem();
  if (auto* currentTrace = dynamic_cast<board::model::trace::PolylineTrace*>(currentItem)) {
    int roomIndex = room.getIndexInItem();
    if (roomIndex == 0 || roomIndex == currentTrace->tileShapeCount() - 1) {
      const planar::LinePtr& currentTraceLine =
          currentTrace->polyline()->lines.at(static_cast<size_t>(roomIndex + 1));
      return currentTraceLine->isParallel(*doorLine);
    }
  }
  return true;
}

}  // namespace freerouting::autoroute::expansion
