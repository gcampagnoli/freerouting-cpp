// Port of app.freerouting.geometry.planar.TileShape
#include "freerouting/geometry/planar/TileShape.hpp"

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Polygon.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace freerouting::geometry::planar {

using logger::FRLogger;

TileShapePtr TileShape::getInstance(const std::vector<LinePtr>& lines) {
  SimplexPtr result = Simplex::getInstance(lines);
  return result->simplify();
}

TileShapePtr TileShape::getInstance(const std::vector<PointPtr>& convexPolygon) {
  std::vector<LinePtr> lines(convexPolygon.size());
  for (size_t j = 0; j + 1 < lines.size(); j++) {
    lines[j] = Line::make(convexPolygon[j], convexPolygon[j + 1]);
  }
  lines[lines.size() - 1] = Line::make(convexPolygon[lines.size() - 1], convexPolygon[0]);
  return getInstance(lines);
}

TileShapePtr TileShape::getInstance(const LinePtr& line) {
  return Simplex::getInstance(std::vector<LinePtr>{line});
}

IntOctagonPtr TileShape::getInstance(int lx, int ly, int rx, int uy, int ulx, int lrx, int llx,
                                     int urx) {
  IntOctagon oct(lx, ly, rx, uy, ulx, lrx, llx, urx);
  return oct.normalize();
}

IntOctagonPtr TileShape::getInstance(int lowerLeftX, int lowerLeftY, int upperRightX,
                                     int upperRightY) {
  auto box = std::make_shared<const IntBox>(lowerLeftX, lowerLeftY, upperRightX, upperRightY);
  return box->toIntOctagon();
}

IntBoxPtr TileShape::getInstance(const Point& point) { return point.surroundingBox(); }

TileShapePtr TileShape::intersectionWithSimplify(const TileShape& other) const {
  TileShapePtr result = this->intersection(other);
  return result->simplify();
}

double TileShape::area() const {
  if (!isBounded()) {
    return std::numeric_limits<double>::max();
  }
  if (dimension() < 2) {
    return 0;
  }
  double result = 0;
  int cornerCount = borderLineCount();
  FloatPoint prevCorner = cornerApprox(cornerCount - 2);
  FloatPoint currentCorner = cornerApprox(cornerCount - 1);
  for (int i = 0; i < cornerCount; i++) {
    FloatPoint nextCorner = cornerApprox(i);
    result += currentCorner.x * (nextCorner.y - prevCorner.y);
    prevCorner = currentCorner;
    currentCorner = nextCorner;
  }
  return 0.5 * std::fabs(result);
}

bool TileShape::isOutside(const Point& point) const {
  int lineCount = borderLineCount();
  if (lineCount == 0) return true;
  for (int i = 0; i < lineCount; i++) {
    if (borderLine(i)->sideOf(point) == Side::ON_THE_LEFT) return true;
  }
  return false;
}

bool TileShape::contains(const FloatPoint& point, double tolerance) const {
  int lineCount = borderLineCount();
  if (lineCount == 0) return false;
  for (int i = 0; i < lineCount; i++) {
    if (borderLine(i)->sideOf(point, tolerance) != Side::ON_THE_RIGHT) return false;
  }
  return true;
}

bool TileShape::contains(const TileShape& other) const {
  for (int i = 0; i < other.borderLineCount(); i++) {
    if (!this->contains(*other.corner(i))) return false;
  }
  return true;
}

bool TileShape::containsInside(const Point& point) const {
  int lineCount = borderLineCount();
  if (lineCount == 0) return false;
  for (int i = 0; i < lineCount; i++) {
    if (borderLine(i)->sideOf(point) != Side::ON_THE_RIGHT) return false;
  }
  return true;
}

Side TileShape::sideOfBorder(const FloatPoint& point, double tolerance) const {
  int lineCount = borderLineCount();
  if (lineCount == 0) return Side::COLLINEAR;
  Side result = Side::ON_THE_RIGHT;  // point is inside
  for (int i = 0; i < lineCount; i++) {
    Side currentSide = borderLine(i)->sideOf(point, tolerance);
    if (currentSide == Side::ON_THE_LEFT) {
      return Side::ON_THE_LEFT;  // point is outside
    }
    if (currentSide == Side::COLLINEAR) {
      result = currentSide;
    }
  }
  return result;
}

int TileShape::containsOnBorderLineNo(const Point& point) const {
  int lineCount = borderLineCount();
  if (lineCount == 0) return -1;
  int containingLineNo = -1;
  for (int i = 0; i < lineCount; i++) {
    Side sideOf = borderLine(i)->sideOf(point);
    if (sideOf == Side::ON_THE_LEFT) return -1;
    if (sideOf == Side::COLLINEAR) containingLineNo = i;
  }
  return containingLineNo;
}

bool TileShape::containsApprox(const TileShape& other) const {
  for (const FloatPoint& currentCorner : other.cornerApproxArr()) {
    if (!this->contains(currentCorner)) return false;
  }
  return true;
}

double TileShape::distance(const FloatPoint& point) const {
  FloatPoint nearestPoint = nearestPointApprox(point);
  return nearestPoint.distance(point);
}

double TileShape::borderDistance(const FloatPoint& point) const {
  // Java dereferences a possibly null result here (NullPointerException on an empty shape).
  FloatPoint nearestPoint = nearestBorderPointApprox(point).value();
  return nearestPoint.distance(point);
}

double TileShape::smallestRadius() const { return borderDistance(centreOfGravity()); }

PointPtr TileShape::nearestPoint(const PointPtr& fromPoint) const {
  if (!isOutside(*fromPoint)) return fromPoint;
  return nearestBorderPoint(*fromPoint);
}

FloatPoint TileShape::nearestPointApprox(const FloatPoint& fromPoint) const {
  if (this->contains(fromPoint)) return fromPoint;
  return nearestBorderPointApprox(fromPoint).value();
}

PointPtr TileShape::nearestBorderPoint(const Point& fromPoint) const {
  int lineCount = borderLineCount();
  if (lineCount == 0) return nullptr;
  FloatPoint fromPointF = fromPoint.toFloat();
  if (lineCount == 1) {
    return borderLine(0)->perpendicularProjection(fromPoint);
  }
  double minDist = std::numeric_limits<double>::max();
  int minDistInd = 0;
  for (int i = 0; i < lineCount; i++) {
    FloatPoint currentCornerF = cornerApprox(i);
    double currentDistance = currentCornerF.distanceSquare(fromPointF);
    if (currentDistance < minDist) {
      minDist = currentDistance;
      minDistInd = i;
    }
  }
  PointPtr nearestPoint = corner(minDistInd);
  int prevInd = lineCount - 2;
  int currentInd = lineCount - 1;
  for (int nextInd = 0; nextInd < lineCount; nextInd++) {
    PointPtr projection = borderLine(currentInd)->perpendicularProjection(fromPoint);
    if ((!cornerIsBounded(currentInd) ||
         borderLine(prevInd)->sideOf(*projection) == Side::ON_THE_RIGHT) &&
        (!cornerIsBounded(nextInd) ||
         borderLine(nextInd)->sideOf(*projection) == Side::ON_THE_RIGHT)) {
      FloatPoint projectionF = projection->toFloat();
      double currentDistance = projectionF.distanceSquare(fromPointF);
      if (currentDistance < minDist) {
        minDist = currentDistance;
        nearestPoint = projection;
      }
    }
    prevInd = currentInd;
    currentInd = nextInd;
  }
  return nearestPoint;
}

std::optional<FloatPoint> TileShape::nearestBorderPointApprox(const FloatPoint& fromPoint) const {
  auto nearestPoints = nearestBorderPointsApprox(fromPoint, 1);
  if (nearestPoints.empty()) return std::nullopt;
  return nearestPoints[0];
}

namespace {

/// Java's insertion into the sorted "n best" arrays, including its exact shifting behaviour
/// (each later slot is overwritten with the previous slot, i.e. with the old value at j).
template <class T>
void insertSorted(std::vector<double>& minDists, std::vector<std::optional<T>>& items,
                  double currentDistance, const T& item) {
  const size_t n = minDists.size();
  for (size_t j = 0; j < n; j++) {
    if (currentDistance < minDists[j]) {
      for (size_t k = j + 1; k < n; k++) {
        minDists[k] = minDists[k - 1];
        items[k] = items[k - 1];
      }
      minDists[j] = currentDistance;
      items[j] = item;
      break;
    }
  }
}

/// Converts the Java array with trailing nulls into a plain vector.
template <class T>
std::vector<T> withoutNulls(const std::vector<std::optional<T>>& items) {
  std::vector<T> result;
  for (const auto& i : items) {
    if (!i) break;
    result.push_back(*i);
  }
  return result;
}

}  // namespace

std::vector<FloatPoint> TileShape::nearestBorderPointsApprox(const FloatPoint& fromPoint,
                                                             int count) const {
  if (count <= 0) return {};
  int lineCount = borderLineCount();
  if (lineCount == 0) return {};
  if (lineCount == 1) {
    return {fromPoint.projectionApprox(*borderLine(0))};
  }
  if (this->dimension() == 0) {
    return {cornerApprox(0)};
  }
  size_t resultCount = static_cast<size_t>(std::min(count, lineCount));
  std::vector<std::optional<FloatPoint>> nearestPoints(resultCount);
  std::vector<double> minDists(resultCount, std::numeric_limits<double>::max());
  for (int i = 0; i < lineCount; i++) {
    if (cornerIsBounded(i)) {
      FloatPoint currentCorner = cornerApprox(i);
      insertSorted(minDists, nearestPoints, currentCorner.distanceSquare(fromPoint),
                   currentCorner);
    }
  }
  int prevInd = lineCount - 2;
  int currentInd = lineCount - 1;
  for (int nextInd = 0; nextInd < lineCount; nextInd++) {
    FloatPoint projection = fromPoint.projectionApprox(*borderLine(currentInd));
    if ((!cornerIsBounded(currentInd) ||
         borderLine(prevInd)->sideOf(projection) == Side::ON_THE_RIGHT) &&
        (!cornerIsBounded(nextInd) ||
         borderLine(nextInd)->sideOf(projection) == Side::ON_THE_RIGHT)) {
      insertSorted(minDists, nearestPoints, projection.distanceSquare(fromPoint), projection);
    }
    prevInd = currentInd;
    currentInd = nextInd;
  }
  return withoutNulls(nearestPoints);
}

int TileShape::indexOfNearestCorner(const Point& fromPoint) const {
  FloatPoint fromPointF = fromPoint.toFloat();
  int result = 0;
  int cornerCount = borderLineCount();
  double minDist = std::numeric_limits<double>::max();
  for (int i = 0; i < cornerCount; i++) {
    double currentDistance = cornerApprox(i).distance(fromPointF);
    if (currentDistance < minDist) {
      minDist = currentDistance;
      result = i;
    }
  }
  return result;
}

std::optional<FloatLine> TileShape::diagonalCornerSegment() const {
  if (this->isEmpty()) return std::nullopt;
  FloatPoint firstCorner = this->cornerApprox(0);
  FloatPoint lastCorner = this->cornerApprox(this->borderLineCount() / 2);
  return FloatLine(firstCorner, lastCorner);
}

std::vector<FloatPoint> TileShape::nearestRelativeOutsideLocations(const TileShape& shape,
                                                                   int count) const {
  int lineCount = borderLineCount();
  if (count <= 0 || lineCount < 3 || !this->intersects(static_cast<const Shape&>(shape))) {
    return {};
  }
  size_t resultCount = static_cast<size_t>(std::min(count, lineCount));
  std::vector<std::optional<FloatPoint>> translateCoors(resultCount);
  std::vector<double> minDists(resultCount, std::numeric_limits<double>::max());
  int currentInd = lineCount - 1;
  int otherLineCount = shape.borderLineCount();
  for (int nextInd = 0; nextInd < lineCount; nextInd++) {
    double currentMaxDist = 0;
    FloatPoint currentTranslateCoor = FloatPoint::ZERO();
    for (int cornerIndex = 0; cornerIndex < otherLineCount; cornerIndex++) {
      FloatPoint currentCorner = shape.cornerApprox(cornerIndex);
      if (borderLine(currentInd)->sideOf(currentCorner) == Side::ON_THE_RIGHT) {
        FloatPoint projection = currentCorner.projectionApprox(*borderLine(currentInd));
        double currentDistance = projection.distanceSquare(currentCorner);
        if (currentDistance > currentMaxDist) {
          currentMaxDist = currentDistance;
          currentTranslateCoor = projection.subtract(currentCorner);
        }
      }
    }
    insertSorted(minDists, translateCoors, currentMaxDist, currentTranslateCoor);
    currentInd = nextInd;
  }
  return withoutNulls(translateCoors);
}

ConvexShapePtr TileShape::shrinkImpl(double offset) const {
  ConvexShapePtr result = this->offset(-offset);
  if (result->isEmpty()) {
    IntBoxPtr centreBox = this->centreOfGravity().boundingBox();
    result = this->intersection(*centreBox);
  }
  return result;
}

double TileShape::length() const {
  if (!this->isBounded()) return std::numeric_limits<int32_t>::max();
  int dim = this->dimension();
  if (dim <= 0) return 0;
  if (dim == 1) return this->circumference() / 2;
  double maxDistance = -1;
  double maxDistance2 = -1;
  FloatPoint gravityPoint = this->centreOfGravity();
  for (int i = 0; i < borderLineCount(); i++) {
    double currentDistance = std::fabs(borderLine(i)->signedDistance(gravityPoint));
    if (currentDistance > maxDistance) {
      maxDistance2 = maxDistance;
      maxDistance = currentDistance;
    } else if (currentDistance > maxDistance2) {
      maxDistance2 = currentDistance;
    }
  }
  return maxDistance + maxDistance2;
}

std::vector<int> TileShape::touchingSides(const TileShape& other) const {
  int sideNo2 = -1;
  DirectionPtr dir2;
  for (int i = 0; i < other.borderLineCount(); i++) {
    DirectionPtr currentDirection = other.borderLine(i)->direction();
    if (currentDirection->compareTo(*Direction::LEFT()) >= 0) {
      sideNo2 = i;
      dir2 = currentDirection->opposite();
      break;
    }
  }
  if (!dir2) {
    FRLogger::warn("touching_side : dir2 not found");
    return {};
  }
  int sideNo1 = 0;
  DirectionPtr dir1 = this->borderLine(0)->direction();
  const int maxInd = this->borderLineCount() + other.borderLineCount();
  for (int i = 0; i < maxInd; i++) {
    int compare = dir2->compareTo(*dir1);
    if (compare == 0) {
      if (this->borderLine(sideNo1)->isEqualOrOpposite(*other.borderLine(sideNo2))) {
        return {sideNo1, sideNo2};
      }
    }
    if (compare >= 0) {  // dir2 is bigger than dir1
      sideNo1 = (sideNo1 + 1) % this->borderLineCount();
      dir1 = this->borderLine(sideNo1)->direction();
    } else {  // dir1 is bigger than dir2
      sideNo2 = (sideNo2 + 1) % other.borderLineCount();
      dir2 = other.borderLine(sideNo2)->direction()->opposite();
    }
  }
  return {};
}

double TileShape::distanceToTheLeft(const Line& line) const {
  double result = std::numeric_limits<int32_t>::max();
  for (int i = 0; i < this->borderLineCount(); i++) {
    FloatPoint currentCorner = this->cornerApprox(i);
    Side lineSide = line.sideOf(currentCorner, 1);
    if (lineSide == Side::COLLINEAR) {
      lineSide = line.sideOf(*this->corner(i));
    }
    if (lineSide == Side::ON_THE_RIGHT) {
      result = -1;
      break;
    }
    result = std::min(result, line.signedDistance(currentCorner));
  }
  return result;
}

Side TileShape::sideOf(const Line& line) const {
  bool onTheLeft = false;
  bool onTheRight = false;
  for (int i = 0; i < this->borderLineCount(); i++) {
    Side currentSide = line.sideOf(*this->corner(i));
    if (currentSide == Side::ON_THE_LEFT) {
      onTheRight = true;
    } else if (currentSide == Side::ON_THE_RIGHT) {
      onTheLeft = true;
    }
    if (onTheLeft && onTheRight) return Side::COLLINEAR;
  }
  return onTheLeft ? Side::ON_THE_LEFT : Side::ON_THE_RIGHT;
}

AreaPtr TileShape::turn90DegreeImpl(int factor, const IntPoint& pole) const {
  std::vector<LinePtr> newLines(static_cast<size_t>(borderLineCount()));
  for (size_t i = 0; i < newLines.size(); i++) {
    newLines[i] = this->borderLine(static_cast<int>(i))->turn90Degree(factor, pole);
  }
  return getInstance(newLines);
}

AreaPtr TileShape::rotateApproxImpl(double angle, const FloatPoint& pole) const {
  if (angle == 0) return selfArea();
  std::vector<PointPtr> newCorners(static_cast<size_t>(borderLineCount()));
  for (size_t i = 0; i < newCorners.size(); i++) {
    newCorners[i] = this->cornerApprox(static_cast<int>(i)).rotate(angle, pole).round();
  }
  Polygon cornerPolygon(newCorners);
  std::vector<PointPtr> polygonCorners = cornerPolygon.cornerArray();
  if (polygonCorners.size() >= 3) {
    return getInstance(polygonCorners);
  }
  if (polygonCorners.size() == 2) {
    auto currentPolyline = std::make_shared<const Polyline>(polygonCorners);
    LineSegment currentSegment(*currentPolyline, 0);
    return currentSegment.toSimplex();
  }
  if (polygonCorners.size() == 1) {
    return getInstance(*polygonCorners[0]);
  }
  return Simplex::EMPTY();
}

AreaPtr TileShape::mirrorVerticalImpl(const IntPoint& pole) const {
  std::vector<LinePtr> newLines(static_cast<size_t>(borderLineCount()));
  for (size_t i = 0; i < newLines.size(); i++) {
    newLines[i] = this->borderLine(static_cast<int>(i))->mirrorVertical(pole);
  }
  return getInstance(newLines);
}

AreaPtr TileShape::mirrorHorizontalImpl(const IntPoint& pole) const {
  std::vector<LinePtr> newLines(static_cast<size_t>(borderLineCount()));
  for (size_t i = 0; i < newLines.size(); i++) {
    newLines[i] = this->borderLine(static_cast<int>(i))->mirrorHorizontal(pole);
  }
  return getInstance(newLines);
}

int TileShape::intersectingBorderLineNo(const PointPtr& point, const Direction& direction) const {
  if (!this->contains(*point)) return -1;
  FloatPoint fromPoint = point->toFloat();
  Line intersectionLine(point, direction);
  FloatPoint secondLinePoint = intersectionLine.b->toFloat();
  int result = -1;
  double minDistance = std::numeric_limits<float>::max();
  for (int i = 0; i < this->borderLineCount(); i++) {
    LinePtr currentBorderLine = this->borderLine(i);
    FloatPoint currentIntersection = currentBorderLine->intersectionApprox(intersectionLine);
    if (currentIntersection.x >= std::numeric_limits<int32_t>::max()) {
      continue;  // lines are parallel
    }
    double currentDistance = currentIntersection.distanceSquare(fromPoint);
    if (currentDistance < minDistance) {
      bool directionOk = currentBorderLine->sideOf(secondLinePoint) == Side::ON_THE_LEFT ||
                         secondLinePoint.distanceSquare(currentIntersection) < currentDistance;
      if (directionOk) {
        result = i;
        minDistance = currentDistance;
      }
    }
  }
  return result;
}

std::vector<PolylinePtr> TileShape::cutout(const Polyline& polyline) const {
  auto intersectionNo = this->entrancePoints(polyline);
  PointPtr firstCorner = polyline.firstCorner();
  bool firstCornerIsInside = this->containsInside(*firstCorner);
  if (intersectionNo.empty()) {
    if (firstCornerIsInside) return {};
    return {polyline.selfPolyline()};
  }
  std::vector<PolylinePtr> pieces;
  size_t currentIntersectionNo = 0;
  std::array<int, 2> currentIntersectionTuple = intersectionNo[currentIntersectionNo];
  PointPtr firstIntersection = polyline.lines[static_cast<size_t>(currentIntersectionTuple[0])]
                                   ->intersection(*this->borderLine(currentIntersectionTuple[1]));
  if (!firstCornerIsInside) {
    if (!firstCorner->equals(*firstIntersection)) {
      int currentPolylineIntersectionNo = currentIntersectionTuple[0];
      std::vector<LinePtr> currentLines(polyline.lines.begin(),
                                        polyline.lines.begin() + currentPolylineIntersectionNo + 1);
      currentLines.push_back(this->borderLine(currentIntersectionTuple[1]));
      auto currentPiece = std::make_shared<const Polyline>(currentLines);
      if (!currentPiece->isEmpty()) pieces.push_back(currentPiece);
    }
    ++currentIntersectionNo;
  }
  while (currentIntersectionNo + 1 < intersectionNo.size()) {
    currentIntersectionTuple = intersectionNo[currentIntersectionNo];
    std::array<int, 2> nextIntersectionTuple = intersectionNo[currentIntersectionNo + 1];
    int currentNoOfPolyline = currentIntersectionTuple[0];
    int nextNoOfPolyline = nextIntersectionTuple[0];
    bool insertPiece = false;
    for (int i = currentNoOfPolyline + 1; i < nextNoOfPolyline; i++) {
      if (this->isOutside(*polyline.corner(i))) {
        insertPiece = true;
        break;
      }
    }
    if (insertPiece) {
      std::vector<LinePtr> currentLines;
      currentLines.reserve(static_cast<size_t>(nextNoOfPolyline - currentNoOfPolyline + 3));
      currentLines.push_back(this->borderLine(currentIntersectionTuple[1]));
      // Java copies (length - 2) lines starting at currentNoOfPolyline
      for (int i = currentNoOfPolyline; i <= nextNoOfPolyline; i++) {
        currentLines.push_back(polyline.lines[static_cast<size_t>(i)]);
      }
      currentLines.push_back(this->borderLine(nextIntersectionTuple[1]));
      auto currentPiece = std::make_shared<const Polyline>(currentLines);
      if (!currentPiece->isEmpty()) pieces.push_back(currentPiece);
    }
    currentIntersectionNo += 2;
  }
  if (currentIntersectionNo < intersectionNo.size()) {
    currentIntersectionTuple = intersectionNo[currentIntersectionNo];
    int currentPolylineIntersectionNo = currentIntersectionTuple[0];
    std::vector<LinePtr> currentLines;
    currentLines.push_back(this->borderLine(currentIntersectionTuple[1]));
    currentLines.insert(currentLines.end(),
                        polyline.lines.begin() + currentPolylineIntersectionNo,
                        polyline.lines.end());
    auto currentPiece = std::make_shared<const Polyline>(currentLines);
    if (!currentPiece->isEmpty()) pieces.push_back(currentPiece);
  }
  return pieces;
}

std::vector<std::array<int, 2>> TileShape::entrancePoints(const Polyline& polyline) const {
  std::vector<std::array<int, 2>> result;
  int prevIntersectionLineNo = -1;
  int prevIntersectionEdgeNo = -1;
  for (int lineIndex = 1; lineIndex < static_cast<int>(polyline.lines.size()) - 1; lineIndex++) {
    LineSegment currentLineSeg(polyline, lineIndex);
    std::vector<int> currentIntersections = currentLineSeg.borderIntersections(*this);
    for (int edgeIndex : currentIntersections) {
      if (lineIndex != prevIntersectionLineNo || edgeIndex != prevIntersectionEdgeNo) {
        result.push_back({lineIndex, edgeIndex});
        prevIntersectionLineNo = lineIndex;
        prevIntersectionEdgeNo = edgeIndex;
      }
    }
  }
  return result;
}

std::vector<TileShapePtr> TileShape::splitToConvex() const { return {selfTile()}; }

std::vector<TileShapePtr> TileShape::splitIntoSlices(int count) const {
  size_t n = static_cast<size_t>(std::max(1, count));
  std::vector<TileShapePtr> result(n);
  if (n == 1) {
    result[0] = selfTile();
    return result;
  }
  IntBoxPtr box = this->boundingBox();
  bool alongX = box->width() >= box->height();
  int64_t low = alongX ? box->ll->x : box->ll->y;
  int64_t extent = alongX ? box->width() : box->height();
  for (size_t i = 0; i < n; i++) {
    int from = static_cast<int32_t>(low + extent * static_cast<int64_t>(i) / static_cast<int64_t>(n));
    int to =
        static_cast<int32_t>(low + extent * static_cast<int64_t>(i + 1) / static_cast<int64_t>(n));
    auto slab = alongX ? std::make_shared<const IntBox>(from, box->ll->y, to, box->ur->y)
                       : std::make_shared<const IntBox>(box->ll->x, from, box->ur->x, to);
    TileShapePtr slice = to > from ? this->intersectionWithSimplify(*slab) : nullptr;
    result[i] = (!slice || slice->isEmpty() || slice->dimension() < 2) ? selfTile() : slice;
  }
  return result;
}

std::vector<TileShapePtr> TileShape::splitToTightOctagons(
    const std::vector<TileShapePtr>& convexShapes, double tolerance) {
  std::vector<TileShapePtr> pieces;
  for (const auto& shape : convexShapes) {
    addTightOctagonPieces(shape, tolerance, 0, pieces);
  }
  return pieces;
}

void TileShape::addTightOctagonPieces(const TileShapePtr& shape, double tolerance, int depth,
                                      std::vector<TileShapePtr>& pieces) {
  if (shape->dimension() < 2 || depth >= MAX_TIGHT_OCTAGON_SPLIT_DEPTH ||
      shape->boundingOctagonExcess() <= tolerance) {
    pieces.push_back(shape);
    return;
  }
  IntBoxPtr box = shape->boundingBox();
  if (std::max(box->width(), box->height()) < 2) {
    pieces.push_back(shape);
    return;
  }
  IntBoxPtr firstHalf;
  IntBoxPtr secondHalf;
  if (box->width() >= box->height()) {
    int middle = box->ll->x + box->width() / 2;
    firstHalf = std::make_shared<const IntBox>(box->ll->x, box->ll->y, middle, box->ur->y);
    secondHalf = std::make_shared<const IntBox>(middle, box->ll->y, box->ur->x, box->ur->y);
  } else {
    int middle = box->ll->y + box->height() / 2;
    firstHalf = std::make_shared<const IntBox>(box->ll->x, box->ll->y, box->ur->x, middle);
    secondHalf = std::make_shared<const IntBox>(box->ll->x, middle, box->ur->x, box->ur->y);
  }
  for (const IntBoxPtr& half : {firstHalf, secondHalf}) {
    TileShapePtr piece = shape->intersectionWithSimplify(*half);
    if (!piece->isEmpty() && piece->dimension() == 2) {
      addTightOctagonPieces(piece, tolerance, depth + 1, pieces);
    }
  }
}

double TileShape::boundingOctagonExcess() const {
  IntOctagonPtr octagon = this->boundingOctagon();
  double result = 0;
  for (int i = 0; i < octagon->borderLineCount(); i++) {
    result = std::max(result, this->distance(octagon->cornerApprox(i)));
  }
  return result;
}

std::vector<TileShapePtr> TileShape::divideIntoSectionsImpl(double maxSectionWidth) const {
  if (this->isEmpty()) return {selfTile()};
  std::vector<IntBoxPtr> sectionBoxes = this->boundingBox()->divideIntoSections(maxSectionWidth);
  std::vector<TileShapePtr> result;
  for (const auto& sectionBox : sectionBoxes) {
    TileShapePtr currentSection = this->intersectionWithSimplify(*sectionBox);
    if (currentSection->dimension() == 2) result.push_back(currentSection);
  }
  return result;
}

bool TileShape::isIntersectedInteriorBy(const LineSegment& lineSegment) const {
  return isIntersectedInteriorBy(*lineSegment.startPoint(), *lineSegment.endPoint(),
                                 *lineSegment.getLine());
}

bool TileShape::isIntersectedInteriorBy(const Point& startPoint, const Point& endPoint,
                                        const Line& line) const {
  FloatPoint floatStartPoint = startPoint.toFloat();
  FloatPoint floatEndPoint = endPoint.toFloat();
  const size_t n = static_cast<size_t>(this->borderLineCount());
  std::vector<Side> startSides(n);
  std::vector<Side> endSides(n);
  for (size_t i = 0; i < n; i++) {
    LinePtr currentBorderLine = this->borderLine(static_cast<int>(i));
    Side sideOfStart = currentBorderLine->sideOf(floatStartPoint, 1);
    if (sideOfStart == Side::COLLINEAR) sideOfStart = currentBorderLine->sideOf(startPoint);
    Side sideOfEnd = currentBorderLine->sideOf(floatEndPoint, 1);
    if (sideOfEnd == Side::COLLINEAR) sideOfEnd = currentBorderLine->sideOf(endPoint);
    if (sideOfStart != Side::ON_THE_RIGHT && sideOfEnd != Side::ON_THE_RIGHT) {
      return false;
    }
    startSides[i] = sideOfStart;
    endSides[i] = sideOfEnd;
  }
  bool startPointIsInside = std::all_of(startSides.begin(), startSides.end(),
                                        [](Side s) { return s == Side::ON_THE_RIGHT; });
  if (startPointIsInside) return true;
  bool endPointIsInside = std::all_of(endSides.begin(), endSides.end(),
                                      [](Side s) { return s == Side::ON_THE_RIGHT; });
  if (endPointIsInside) return true;
  const Line& segmentLine = line;
  for (size_t i = 0; i < n; i++) {
    Side s = startSides[i];
    Side e = endSides[i];
    if (s != e) {
      if ((s == Side::COLLINEAR && e == Side::ON_THE_LEFT) ||
          (e == Side::COLLINEAR && s == Side::ON_THE_LEFT)) {
        continue;
      }
      Side prevCornerSide = segmentLine.sideOf(this->cornerApprox(static_cast<int>(i)), 1);
      if (prevCornerSide == Side::COLLINEAR) {
        prevCornerSide = segmentLine.sideOf(*this->corner(static_cast<int>(i)));
      }
      int nextCornerIndex = (i == n - 1) ? 0 : static_cast<int>(i) + 1;
      Side nextCornerSide = segmentLine.sideOf(this->cornerApprox(nextCornerIndex), 1);
      if (nextCornerSide == Side::COLLINEAR) {
        nextCornerSide = segmentLine.sideOf(*this->corner(nextCornerIndex));
      }
      if ((prevCornerSide == Side::ON_THE_LEFT && nextCornerSide == Side::ON_THE_RIGHT) ||
          (prevCornerSide == Side::ON_THE_RIGHT && nextCornerSide == Side::ON_THE_LEFT)) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace freerouting::geometry::planar
