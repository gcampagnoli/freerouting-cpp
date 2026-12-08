// Port of app.freerouting.board.model.structure.ShapeEntrySide

#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"

#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cfloat>
#include <cmath>

namespace freerouting::board::model::structure {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;

ShapeEntrySide::ShapeEntrySide(const Polyline& polyline, int no, const TileShape& shape) {
  int fromsideNo = -1;
  std::optional<FloatPoint> intersection;
  bool borderIntersectionFound = false;
  for (int currentNo = no; currentNo > 0; currentNo--) {
    LineSegment currentSeg(polyline, currentNo);
    std::vector<int> intersections = currentSeg.borderIntersections(shape);
    if (!intersections.empty()) {
      fromsideNo = intersections[0];
      intersection = currentSeg.getLine()->intersectionApprox(*shape.borderLine(fromsideNo));
      borderIntersectionFound = true;
      break;
    }
  }
  if (!borderIntersectionFound) {
    FloatPoint fromPoint = polyline.cornerApprox(0);
    const Line& checkLine = *polyline.lines.at(1);
    double minDist = DBL_MAX;
    int edgeCount = shape.borderLineCount();
    for (int i = 0; i < edgeCount; i++) {
      FloatPoint currentIntersection = checkLine.intersectionApprox(*shape.borderLine(i));
      double currentDistance = std::abs(currentIntersection.distance(fromPoint));
      if (currentDistance < minDist) {
        fromsideNo = i;
        intersection = currentIntersection;
        minDist = currentDistance;
      }
    }
  }
  this->no = fromsideNo;
  this->borderIntersection = intersection;
}

ShapeEntrySide::ShapeEntrySide(const Point& fromPoint, const TileShape& shape) {
  PointPtr borderProjection = shape.nearestBorderPoint(fromPoint);
  this->no = shape.containsOnBorderLineNo(*borderProjection);
  if (this->no < 0) logger::warn("CalcFromSide: this.no >= 0 expected");
  this->borderIntersection = borderProjection->toFloat();
}

ShapeEntrySide::ShapeEntrySide(const LineSegment& lineSegment, const TileShape& shape,
                               bool shoveToTheLeft) {
  FloatPoint startCorner = lineSegment.startPointApprox();
  FloatPoint endCorner = lineSegment.endPointApprox();
  int borderLineCount = shape.borderLineCount();
  const Line& checkLine = *lineSegment.getLine();
  FloatPoint firstCorner = shape.cornerApprox(0);
  Side prevSide = checkLine.sideOf(firstCorner);
  int frontSideNo = -1;
  for (int i = 1; i <= borderLineCount; i++) {
    FloatPoint nextCorner = i == borderLineCount ? firstCorner : shape.cornerApprox(i);
    Side nextSide = checkLine.sideOf(nextCorner);
    if (prevSide != nextSide) {
      FloatPoint currentIntersection = shape.borderLine(i - 1)->intersectionApprox(checkLine);
      if (currentIntersection.distanceSquare(startCorner) <
          currentIntersection.distanceSquare(endCorner)) {
        frontSideNo = i - 1;
        break;
      }
    }
    prevSide = nextSide;
  }
  if (frontSideNo < 0) {
    startCorner = lineSegment.startPointApprox();
    double minDistance = DBL_MAX;
    int nearestSide = 0;
    for (int i = 0; i < borderLineCount; i++) {
      LinePtr border = shape.borderLine(i);
      FloatLine borderLine(border->a->toFloat(), border->b->toFloat());
      FloatPoint projection = borderLine.perpendicularProjection(startCorner);
      FloatPoint sideStart = shape.cornerApprox(i);
      FloatPoint sideEnd = shape.cornerApprox((i + 1) % borderLineCount);
      if (projection.isContainedInBox(sideStart, sideEnd, 0.01)) {
        double distance = startCorner.distance(projection);
        if (distance < minDistance) {
          minDistance = distance;
          nearestSide = i;
          this->borderIntersection = projection;
        }
      }
    }
    frontSideNo = nearestSide;
  }
  if (shoveToTheLeft) {
    this->no = (frontSideNo + 2) % borderLineCount;
  } else {
    this->no = (frontSideNo + borderLineCount - 2) % borderLineCount;
  }
  FloatPoint prevCorner = shape.cornerApprox(this->no);
  FloatPoint nextCorner = shape.cornerApprox((this->no + 1) % borderLineCount);
  this->borderIntersection = prevCorner.middlePoint(nextCorner);
}

}  // namespace freerouting::board::model::structure
