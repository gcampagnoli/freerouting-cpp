// Port of app.freerouting.autoroute.maze.MazeTraceShover

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/maze/MazeTraceShover.hpp"

#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/TraceShover.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cfloat>
#include <climits>

namespace freerouting::autoroute::maze {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::model::trace::PolylineTrace;
using expansion::CompleteExpansionRoom;
using expansion::ExpansionDoor;
using expansion::ExpansionDoorPtr;
using expansion::ObstacleExpansionRoom;
using logger = freerouting::logger::FRLogger;

namespace {

bool endPointsMatching(PolylineTrace& trace, Item* fromItem) {
  if (fromItem == &trace) {
    return true;
  }
  if (!trace.sharesNet(*fromItem)) {
    return false;
  }
  if (auto* item = dynamic_cast<board::model::items::DrillItem*>(fromItem)) {
    planar::PointPtr fromCenter = item->getCenter();
    return fromCenter->equals(*trace.firstCorner()) || fromCenter->equals(*trace.lastCorner());
  }
  if (auto* fromTrace = dynamic_cast<PolylineTrace*>(fromItem)) {
    return trace.firstCorner()->equals(*fromTrace->firstCorner()) ||
           trace.firstCorner()->equals(*fromTrace->lastCorner()) ||
           trace.lastCorner()->equals(*fromTrace->firstCorner()) ||
           trace.lastCorner()->equals(*fromTrace->lastCorner());
  }
  return false;
}

template <class T>
T requireValue(const std::optional<T>& value, const char* where) {
  if (!value) throwJavaNullPointer(where);
  return *value;
}

}  // namespace

bool MazeTraceShover::checkShoveTraceLine(const MazeListElement& listElement, ObstacleExpansionRoom& obstacleRoom,
                                          board::facade::RoutingBoard& board, const AutorouteControl& ctrl,
                                          bool shoveToTheLeft, std::vector<DoorSection>& toDoorList) {
  auto* fromDoor = fastCast<ExpansionDoor>(listElement.door.get());
  if (fromDoor == nullptr) {
    return true;
  }
  auto* obstacleTrace = dynamic_cast<PolylineTrace*>(obstacleRoom.getItem());
  if (obstacleTrace == nullptr) {
    return true;
  }
  int traceLayer = obstacleRoom.getLayer();
  if (obstacleTrace->getHalfWidth() != ctrl.traceHalfWidth[static_cast<size_t>(traceLayer)] ||
      obstacleTrace->clearanceClassIndex() != ctrl.traceClearanceClassIndex) {
    return true;
  }
  double compensatedTraceHalfWidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(traceLayer)];
  planar::TileShapePtr fromDoorShape = fromDoor->getShape();
  if (fromDoorShape->maxWidth() < 2 * compensatedTraceHalfWidth) {
    return true;
  }
  int traceCornerNo = obstacleRoom.getIndexInItem();
  const planar::Polyline& tracePolyline = *obstacleTrace->polyline();
  if (traceCornerNo < 0 || traceCornerNo >= static_cast<int>(tracePolyline.lines.size()) - 2) {
    return false;
  }
  std::vector<ExpansionDoorPtr> roomDoors = obstacleRoom.getDoors();
  std::optional<planar::LineSegment> shoveLineSegment;
  if (fromDoor->dimension == 2) {
    CompleteExpansionRoom* otherRoom = fromDoor->otherRoom(static_cast<const CompleteExpansionRoom*>(&obstacleRoom));
    auto* otherObstacleRoom = fastCast<ObstacleExpansionRoom>(otherRoom);
    if (otherObstacleRoom == nullptr) {
      return false;
    }
    if (!endPointsMatching(*obstacleTrace, otherObstacleRoom->getItem())) {
      return false;
    }
    planar::FloatPoint doorCenter = fromDoorShape->centreOfGravity();
    planar::FloatPoint corner1 = tracePolyline.cornerApprox(traceCornerNo);
    planar::FloatPoint corner2 = tracePolyline.cornerApprox(traceCornerNo + 1);
    if (corner1.distanceSquare(corner2) < 1) {
      return false;
    }
    bool shoveIntoDirectionOfTraceStart = doorCenter.distanceSquare(corner2) < doorCenter.distanceSquare(corner1);
    shoveLineSegment.emplace(tracePolyline, traceCornerNo + 1);
    if (shoveIntoDirectionOfTraceStart) {
      shoveLineSegment = shoveLineSegment->opposite();
    }
  } else {
    CompleteExpansionRoom* fromRoom = fromDoor->otherRoom(static_cast<const CompleteExpansionRoom*>(&obstacleRoom));
    if (fromRoom == nullptr) throwJavaNullPointer("MazeTraceShover: fromRoom");
    planar::FloatPoint fromPoint = fromRoom->getShape()->centreOfGravity();
    const planar::LinePtr& shoveTraceLine = tracePolyline.lines[static_cast<size_t>(traceCornerNo + 1)];
    planar::FloatLine doorLineSegment = requireValue(fromDoorShape->diagonalCornerSegment(), "MazeTraceShover");
    planar::Side sideOfTraceLine = shoveTraceLine->sideOf(doorLineSegment.a, 0);
    planar::FloatLine polarLineSegment = requireValue(fromDoorShape->polarLineSegment(fromPoint), "MazeTraceShover");
    bool doorLineSwapped =
        polarLineSegment.b.distanceSquare(doorLineSegment.a) < polarLineSegment.a.distanceSquare(doorLineSegment.a);
    bool sectionOk;
    double shapeEntryCheckDistance = compensatedTraceHalfWidth + 5;
    double checkDistSquare = shapeEntryCheckDistance * shapeEntryCheckDistance;
    const planar::FloatLine& shapeEntry = requireValue(listElement.shapeEntry, "MazeTraceShover: shapeEntry");
    if ((shoveToTheLeft && !doorLineSwapped) || (!shoveToTheLeft && doorLineSwapped)) {
      sectionOk = listElement.sectionNoOfDoor == listElement.door->mazeSearchElementCount() - 1 &&
                  (shapeEntry.a.distanceSquare(doorLineSegment.b) <= checkDistSquare ||
                   shapeEntry.b.distanceSquare(doorLineSegment.b) <= checkDistSquare);
    } else {
      sectionOk = listElement.sectionNoOfDoor == 0 && (shapeEntry.a.distanceSquare(doorLineSegment.a) <= checkDistSquare ||
                                                       shapeEntry.b.distanceSquare(doorLineSegment.a) <= checkDistSquare);
    }
    if (!sectionOk) {
      return false;
    }
    planar::FloatLine shrinkedLineSegment = polarLineSegment.shrinkSegment(compensatedTraceHalfWidth);
    planar::DirectionPtr perpendicularDirection = shoveTraceLine->direction()->turn45Degree(2);
    const auto& lines = tracePolyline.lines;
    auto lineAt = [&lines](int no) { return lines[static_cast<size_t>(no)]; };
    bool useEndCorner = shoveToTheLeft;  // b for shoving to the left, a otherwise
    planar::IntPointPtr closingPoint = useEndCorner ? shrinkedLineSegment.b.round() : shrinkedLineSegment.a.round();
    auto startClosingLine = std::make_shared<planar::Line>(closingPoint, *perpendicularDirection);
    bool forward = (sideOfTraceLine == planar::Side::ON_THE_LEFT) == shoveToTheLeft;
    if (forward) {
      shoveLineSegment.emplace(startClosingLine, lineAt(traceCornerNo + 1), lineAt(traceCornerNo + 2));
    } else {
      shoveLineSegment.emplace(startClosingLine, lineAt(traceCornerNo + 1)->opposite(),
                               lineAt(traceCornerNo)->opposite());
    }
  }
  int traceHalfWidth = ctrl.traceHalfWidth[static_cast<size_t>(traceLayer)];
  std::vector<int> netNumbers{ctrl.netNumber};
  double shoveWidth = board.checkTraceSegment(*shoveLineSegment, traceLayer, netNumbers, traceHalfWidth,
                                              ctrl.traceClearanceClassIndex, true);
  bool segmentShortened = false;
  if (shoveWidth < INT_MAX) {
    shoveWidth = shoveWidth - 1;
    if (shoveWidth <= 0) {
      return true;
    }
    shoveLineSegment = shoveLineSegment->changeLengthApprox(shoveWidth);
    segmentShortened = true;
  }
  planar::FloatPoint fromCorner = shoveLineSegment->startPointApprox();
  planar::FloatPoint toCorner = shoveLineSegment->endPointApprox();
  bool segmentIstPoint = fromCorner.distanceSquare(toCorner) < 0.1;
  if (!segmentIstPoint) {
    shoveWidth = board::optimize::TraceShover::check(board, *shoveLineSegment, shoveToTheLeft, traceLayer, netNumbers,
                                                     traceHalfWidth, ctrl.traceClearanceClassIndex,
                                                     ctrl.maxShoveTraceRecursionDepth, ctrl.maxShoveViaRecursionDepth);
    if (shoveWidth <= 0) {
      return true;
    }
  }
  if (segmentShortened) {
    shoveWidth = std::min(shoveWidth, fromCorner.distance(toCorner));
  }
  const planar::Line& shoveLine = *shoveLineSegment->getLine();
  double fromDoorCompareDistance;
  if (fromDoor->dimension == 2 || segmentIstPoint) {
    fromDoorCompareDistance = DBL_MAX;
  } else {
    fromDoorCompareDistance = toCorner.distanceSquare(fromDoorShape->cornerApprox(0));
  }
  for (const ExpansionDoorPtr& currentDoor : roomDoors) {
    if (currentDoor.get() == fromDoor) {
      continue;
    }
    auto* room = fastCast<ObstacleExpansionRoom>(currentDoor->firstRoom.get());
    auto* room1 = fastCast<ObstacleExpansionRoom>(currentDoor->secondRoom.get());
    if (room != nullptr && room1 != nullptr) {
      if (room->getItem() != room1->getItem()) {
        continue;
      }
    }
    planar::TileShapePtr currentDoorShape = currentDoor->getShape();
    if (currentDoor->dimension == 2 && shoveWidth >= INT_MAX) {
      bool addLinkDoor = currentDoorShape->contains(toCorner);
      if (addLinkDoor) {
        std::vector<planar::FloatLine> lineSections = currentDoor->getSectionSegments(compensatedTraceHalfWidth);
        toDoorList.push_back(DoorSection{currentDoor, 0, lineSections.at(0)});
      }
    } else if (!segmentIstPoint) {
      std::optional<planar::FloatLine> currentDoorSegment = currentDoorShape->diagonalCornerSegment();
      if (!currentDoorSegment) {
        logger::trace("MazeTraceShover.check_shove_trace_line: door shape is empty");
        continue;
      }
      planar::Side startCornerSideOfTraceLine = shoveLine.sideOf(currentDoorSegment->a, 0);
      planar::Side endCornerSideOfTraceLine = shoveLine.sideOf(currentDoorSegment->b, 0);
      if (shoveToTheLeft) {
        if (startCornerSideOfTraceLine != planar::Side::ON_THE_LEFT ||
            endCornerSideOfTraceLine != planar::Side::ON_THE_LEFT) {
          continue;
        }
      } else {
        if (startCornerSideOfTraceLine != planar::Side::ON_THE_RIGHT ||
            endCornerSideOfTraceLine != planar::Side::ON_THE_RIGHT) {
          continue;
        }
      }
      planar::FloatLine currentDoorLine =
          requireValue(currentDoorShape->polarLineSegment(fromCorner), "MazeTraceShover: polarLineSegment");
      planar::FloatPoint currentDoorNearestCorner =
          currentDoorLine.a.distanceSquare(fromCorner) <= currentDoorLine.b.distanceSquare(fromCorner)
              ? currentDoorLine.a
              : currentDoorLine.b;
      if (toCorner.distanceSquare(currentDoorNearestCorner) >= fromDoorCompareDistance) {
        continue;
      }
      planar::FloatPoint currentDoorProjection = currentDoorNearestCorner.projectionApprox(shoveLine);
      if (currentDoorProjection.distance(fromCorner) + compensatedTraceHalfWidth <= shoveWidth) {
        std::vector<planar::FloatLine> lineSections = currentDoor->getSectionSegments(compensatedTraceHalfWidth);
        for (size_t i = 0; i < lineSections.size(); i++) {
          const planar::FloatLine& currentLineSection = lineSections[i];
          planar::FloatPoint currentSectionNearestCorner =
              currentLineSection.a.distanceSquare(fromCorner) <= currentLineSection.b.distanceSquare(fromCorner)
                  ? currentLineSection.a
                  : currentLineSection.b;
          planar::FloatPoint currentSectionProjection = currentSectionNearestCorner.projectionApprox(shoveLine);
          if (currentSectionProjection.distance(fromCorner) <= shoveWidth) {
            toDoorList.push_back(DoorSection{currentDoor, static_cast<int>(i), currentLineSection});
          }
        }
      }
    }
  }
  return true;
}

}  // namespace freerouting::autoroute::maze
