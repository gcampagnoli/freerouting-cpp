// Port of app.freerouting.geometry.planar.Polyline
#include "freerouting/geometry/planar/Polyline.hpp"

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polygon.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace freerouting::geometry::planar {

using logger::FRLogger;

namespace {

LinePtr endpointCap(const Line& support, const PointPtr& point) {
  LinePtr cap = support.capAt(point);
  if (!cap) throw std::invalid_argument("The polyline endpoint has no bounded integer cap");
  return cap;
}

std::vector<LinePtr> removeConsecutiveParallelLines(const std::vector<LinePtr>& lines) {
  if (lines.size() < 3) return lines;
  std::vector<LinePtr> tmpArr;
  tmpArr.reserve(lines.size());
  tmpArr.push_back(lines[0]);
  for (size_t i = 1; i < lines.size(); i++) {
    if (!tmpArr.back()->isParallel(*lines[i])) tmpArr.push_back(lines[i]);
  }
  if (tmpArr.size() == lines.size()) return lines;
  if (tmpArr.size() < 3) return {};
  return tmpArr;
}

std::vector<LinePtr> removeOverlaps(const std::vector<LinePtr>& lines) {
  const int len = static_cast<int>(lines.size());
  if (len < 4) return lines;
  int newLength = 0;
  std::vector<LinePtr> tmpArr(lines.size());
  tmpArr[0] = lines[0];
  if (!lines[0]->isEqualOrOpposite(*lines[2])) ++newLength;
  tmpArr[static_cast<size_t>(newLength)] = lines[1];
  ++newLength;
  for (int i = 2; i < len - 2; i++) {
    if (newLength > 0 &&
        tmpArr[static_cast<size_t>(newLength - 1)]->isEqualOrOpposite(*lines[static_cast<size_t>(i + 1)])) {
      --newLength;
    } else {
      tmpArr[static_cast<size_t>(newLength)] = lines[static_cast<size_t>(i)];
      ++newLength;
    }
  }
  tmpArr[static_cast<size_t>(newLength)] = lines[static_cast<size_t>(len - 2)];
  ++newLength;
  if (newLength >= 2 &&
      !lines[static_cast<size_t>(len - 1)]->isEqualOrOpposite(*tmpArr[static_cast<size_t>(newLength - 2)])) {
    tmpArr[static_cast<size_t>(newLength)] = lines[static_cast<size_t>(len - 1)];
    ++newLength;
  }
  if (newLength == len) return lines;
  if (newLength < 3) return {};
  tmpArr.resize(static_cast<size_t>(newLength));
  return tmpArr;
}

std::string debugPoint(const PointPtr& point) {
  if (!point) return "null";
  if (auto ip = dynamic_cast<const IntPoint*>(point.get())) {
    return "(" + std::to_string(ip->x) + "," + std::to_string(ip->y) + ")";
  }
  return point->toString();
}

std::string simpleClassName(const PointPtr& point) {
  if (dynamic_cast<const IntPoint*>(point.get())) return "IntPoint";
  if (dynamic_cast<const RationalPoint*>(point.get())) return "RationalPoint";
  return "Point";
}

std::string pointList(const std::vector<PointPtr>& points) {
  std::string out;
  for (size_t i = 0; i < points.size(); i++) {
    if (i > 0) out += ", ";
    out += debugPoint(points[i]);
  }
  return out;
}

}  // namespace

// ---- construction ----

Polyline::Init Polyline::fromPolygon(const Polygon& polygon) {
  std::vector<PointPtr> points = polygon.cornerArray();
  if (points.size() < 2) {
    FRLogger::warn("Polyline: must contain at least 2 different points");
    return {};
  }
  const size_t n = points.size();
  std::vector<LinePtr> lines(n + 1);
  for (size_t i = 1; i < n; i++) lines[i] = Line::make(points[i - 1], points[i]);
  lines[0] = endpointCap(*lines[1], points[0]);
  lines[n] = endpointCap(*lines[n - 1]->opposite(), points[n - 1]);
  return {std::move(lines), {}};
}

Polyline::Init Polyline::fromPoints(const PointPtr& fromCorner, const PointPtr& toCorner) {
  if (fromCorner->equals(*toCorner)) return {};
  std::vector<LinePtr> lines(3);
  lines[1] = Line::make(fromCorner, toCorner);
  lines[0] = endpointCap(*lines[1], fromCorner);
  lines[2] = endpointCap(*lines[1], toCorner);
  return {std::move(lines), {}};
}

Polyline::Init Polyline::fromLines(const std::vector<LinePtr>& inputLines) {
  std::vector<LinePtr> filteredLines = removeConsecutiveParallelLines(inputLines);
  filteredLines = removeOverlaps(filteredLines);
  if (filteredLines.size() < 3) return {};
  std::vector<std::optional<FloatPoint>> floatCorners(filteredLines.size() - 1);
  for (size_t i = 1; i + 1 < filteredLines.size(); i++) {
    FloatPoint corner = filteredLines[i]->intersectionApprox(*filteredLines[i + 1]);
    floatCorners[i] = corner;
    Side sideOfLine = filteredLines[i - 1]->sideOf(corner);
    if (sideOfLine != Side::COLLINEAR) {
      DirectionPtr d0 = filteredLines[i - 1]->direction();
      DirectionPtr d1 = filteredLines[i]->direction();
      Side side1 = d0->sideOf(*d1);
      if (side1 != sideOfLine) filteredLines[i] = filteredLines[i]->opposite();
    }
  }
  return {std::move(filteredLines), std::move(floatCorners)};
}

Polyline::Polyline(Init init)
    : lines(std::move(init.lines)), initialFloatCorners_(std::move(init.floatCorners)) {}

Polyline::Polyline(const Polygon& polygon) : Polyline(fromPolygon(polygon)) {}

Polyline::Polyline(const std::vector<PointPtr>& points) : Polyline(Polygon(points)) {}

Polyline::Polyline(const PointPtr& fromCorner, const PointPtr& toCorner)
    : Polyline(fromPoints(fromCorner, toCorner)) {}

Polyline::Polyline(const std::vector<LinePtr>& inputLines) : Polyline(fromLines(inputLines)) {}

PolylinePtr Polyline::selfPolyline() const {
  // Java returns `this`; a stack instance has no shared owner, so hand out a copy.
  if (weak_from_this().expired()) return Polyline::make(lines);
  return shared_from_this();
}

// ---- simple queries ----

bool Polyline::isPoint() const {
  if (lines.size() < 3) return true;
  PointPtr firstCorner = this->corner(0);
  for (int i = 1; i < static_cast<int>(lines.size()) - 1; i++) {
    if (!this->corner(i)->equals(*firstCorner)) return false;
  }
  return true;
}

bool Polyline::isOrthogonal() const {
  return std::all_of(lines.begin(), lines.end(), [](const LinePtr& l) { return l->isOrthogonal(); });
}

bool Polyline::isMultipleOf45Degree() const {
  return std::all_of(lines.begin(), lines.end(),
                     [](const LinePtr& l) { return l->isMultipleOf45Degree(); });
}

const std::vector<PointPtr>& Polyline::corners() const {
  datastructures::callOnce(cornersOnce_, [this] {
    if (lines.size() < 2) return;
    precalculatedCorners_.reserve(lines.size() - 1);
    for (size_t i = 0; i + 1 < lines.size(); i++) {
      precalculatedCorners_.push_back(lines[i]->intersection(*lines[i + 1]));
    }
  });
  return precalculatedCorners_;
}

const std::vector<FloatPoint>& Polyline::cornerApproxArr() const {
  datastructures::callOnce(floatCornersOnce_, [this] {
    if (lines.size() < 2) return;
    precalculatedFloatCorners_.reserve(lines.size() - 1);
    for (size_t i = 0; i + 1 < lines.size(); i++) {
      if (i < initialFloatCorners_.size() && initialFloatCorners_[i]) {
        precalculatedFloatCorners_.push_back(*initialFloatCorners_[i]);
      } else {
        precalculatedFloatCorners_.push_back(lines[i]->intersectionApprox(*lines[i + 1]));
      }
    }
  });
  return precalculatedFloatCorners_;
}

FloatPoint Polyline::cornerApprox(int cornerIndex) const {
  int no;
  if (cornerIndex < 0) {
    FRLogger::warn("Polyline.corner_approx: no is < 0");
    no = 0;
  } else if (cornerIndex >= static_cast<int>(lines.size()) - 1) {
    FRLogger::warn("Polyline.corner_approx: no must be less than lines.length - 1");
    no = static_cast<int>(lines.size()) - 2;
  } else {
    no = cornerIndex;
  }
  return cornerApproxArr().at(static_cast<size_t>(no));
}

PointPtr Polyline::corner(int cornerIndex) const {
  if (lines.size() < 2) {
    if (FRLogger::isTraceEnabled()) FRLogger::trace("Polyline.corner: lines.length is < 2");
    return nullptr;
  }
  int no;
  if (cornerIndex < 0) {
    FRLogger::warn("Polyline.corner: no is < 0");
    no = 0;
  } else if (cornerIndex >= static_cast<int>(lines.size()) - 1) {
    FRLogger::warn("Polyline.corner: no must be less than lines.length - 1");
    no = static_cast<int>(lines.size()) - 2;
  } else {
    no = cornerIndex;
  }
  return corners()[static_cast<size_t>(no)];
}

PolylinePtr Polyline::reverse() const {
  std::vector<LinePtr> reversedLines;
  reversedLines.reserve(lines.size());
  for (auto it = lines.rbegin(); it != lines.rend(); ++it) reversedLines.push_back((*it)->opposite());
  return Polyline::make(reversedLines);
}

double Polyline::lengthApprox(int requestedFromCorner, int requestedToCorner) const {
  int fromCorner = std::max(requestedFromCorner, 0);
  int toCorner = std::min(requestedToCorner, static_cast<int>(lines.size()) - 2);
  double result = 0;
  for (int i = fromCorner; i < toCorner; i++) {
    result += this->cornerApprox(i + 1).distance(this->cornerApprox(i));
  }
  return result;
}

// ---- offset shapes ----

std::vector<TileShapePtr> Polyline::offsetShapes(int halfWidth, int requestedFromNo,
                                                 int requestedToNo) const {
  const int lineCount = static_cast<int>(this->lines.size());
  int fromNo = std::max(requestedFromNo, 0);
  int toNo = std::min(requestedToNo, lineCount - 1);
  int shapeCount = std::max(toNo - fromNo - 1, 0);
  std::vector<TileShapePtr> shapes(static_cast<size_t>(shapeCount));
  if (shapeCount == 0) return shapes;
  auto L = [this](int i) -> const Line& { return *this->lines[static_cast<size_t>(i)]; };
  VectorPtr prevDir = L(fromNo).direction()->getVector();
  VectorPtr currentDirection = L(fromNo + 1).direction()->getVector();
  for (int i = fromNo + 1; i < toNo; i++) {
    VectorPtr nextDir = L(i + 1).direction()->getVector();
    std::vector<LinePtr> offsetLines(4);
    offsetLines[0] = L(i).translate(-halfWidth);
    Side nextDirFromCurrDir = nextDir->sideOf(*currentDirection);
    if (nextDirFromCurrDir == Side::ON_THE_LEFT) {
      offsetLines[1] = L(i + 1).translate(-halfWidth);
    } else {
      offsetLines[1] = L(i + 1).opposite()->translate(-halfWidth);
    }
    offsetLines[2] = L(i).opposite()->translate(-halfWidth);
    Side currentDirFromPrevDir = currentDirection->sideOf(*prevDir);
    if (currentDirFromPrevDir == Side::ON_THE_LEFT) {
      offsetLines[3] = L(i - 1).translate(-halfWidth);
    } else {
      offsetLines[3] = L(i - 1).opposite()->translate(-halfWidth);
    }
    std::optional<FloatPoint> cornerToCheck;
    LinePtr currentLine = offsetLines[1];
    LinePtr checkLine =
        (nextDirFromCurrDir == Side::ON_THE_LEFT) ? offsetLines[2] : offsetLines[0];
    FloatPoint checkDistanceCorner = cornerApprox(i);
    const double checkDistSquare = 2.0 * halfWidth * halfWidth;
    std::vector<LinePtr> cutDogEarLines;
    VectorPtr tmpCurrDir = nextDir;
    bool directionChanged = false;
    for (int j = i + 2; j < lineCount - 1; j++) {
      if (cornerApprox(j - 1).distanceSquare(checkDistanceCorner) > checkDistSquare) break;
      if (!directionChanged) cornerToCheck = currentLine->intersectionApprox(*checkLine);
      VectorPtr tmpNextDir = L(j).direction()->getVector();
      Side tmpNextDirFromTmpCurrDir = tmpNextDir->sideOf(*tmpCurrDir);
      directionChanged = tmpNextDirFromTmpCurrDir != nextDirFromCurrDir;
      if (!directionChanged) {
        LinePtr nextBorderLine = (tmpNextDirFromTmpCurrDir == Side::ON_THE_LEFT)
                                     ? L(j).translate(-halfWidth)
                                     : L(j).opposite()->translate(-halfWidth);
        if (nextBorderLine->sideOf(cornerToCheck.value()) == Side::ON_THE_LEFT &&
            nextBorderLine->sideOf(*this->corner(i)) == Side::ON_THE_RIGHT &&
            nextBorderLine->sideOf(*this->corner(i - 1)) == Side::ON_THE_RIGHT) {
          cutDogEarLines.push_back(nextBorderLine);
        }
        tmpCurrDir = tmpNextDir;
        currentLine = nextBorderLine;
      }
    }
    checkDistanceCorner = cornerApprox(i - 1);
    checkLine = (currentDirFromPrevDir == Side::ON_THE_LEFT) ? offsetLines[2] : offsetLines[0];
    currentLine = offsetLines[3];
    tmpCurrDir = prevDir;
    directionChanged = false;
    for (int j = i - 2; j >= 1; j--) {
      if (cornerApprox(j).distanceSquare(checkDistanceCorner) > checkDistSquare) break;
      if (!directionChanged) cornerToCheck = currentLine->intersectionApprox(*checkLine);
      VectorPtr tmpPrevDir = L(j).direction()->getVector();
      Side tmpCurrDirFromTmpPrevDir = tmpCurrDir->sideOf(*tmpPrevDir);
      directionChanged = tmpCurrDirFromTmpPrevDir != currentDirFromPrevDir;
      if (!directionChanged) {
        LinePtr prevBorderLine = (tmpCurrDir->sideOf(*tmpPrevDir) == Side::ON_THE_LEFT)
                                     ? L(j).translate(-halfWidth)
                                     : L(j).opposite()->translate(-halfWidth);
        if (prevBorderLine->sideOf(cornerToCheck.value()) == Side::ON_THE_LEFT &&
            prevBorderLine->sideOf(*this->corner(i)) == Side::ON_THE_RIGHT &&
            prevBorderLine->sideOf(*this->corner(i - 1)) == Side::ON_THE_RIGHT) {
          cutDogEarLines.push_back(prevBorderLine);
        }
        tmpCurrDir = tmpPrevDir;
        currentLine = prevBorderLine;
      }
    }
    TileShapePtr s1 = TileShape::getInstance(offsetLines);
    if (!cutDogEarLines.empty()) {
      s1 = s1->intersection(*TileShape::getInstance(cutDogEarLines));
    }
    int currentShapeNo = i - fromNo - 1;
    TileShapePtr boundingShape;
    if constexpr (USE_BOUNDING_OCTAGON_FOR_OFFSET_SHAPES) {
      IntOctagonPtr surrOct = boundingOctagon(i - 1, i);
      boundingShape = surrOct->offset(halfWidth);
    } else {
      IntBoxPtr surrBox = boundingBox(i - 1, i);
      IntBoxPtr offsetBox = surrBox->offset(halfWidth);
      boundingShape = offsetBox->toSimplex();
    }
    TileShapePtr& shape = shapes[static_cast<size_t>(currentShapeNo)];
    shape = boundingShape->intersectionWithSimplify(*s1);
    if (shape->isEmpty()) FRLogger::warn("offset_shapes: shape is empty");
    prevDir = currentDirection;
    currentDirection = nextDir;
  }
  return shapes;
}

TileShapePtr Polyline::offsetShape(int halfWidth, int no) const {
  if (no < 0 || no > static_cast<int>(lines.size()) - 3) {
    FRLogger::warn("Polyline.offsetShape: no out of range");
    return nullptr;
  }
  std::vector<TileShapePtr> result = offsetShapes(halfWidth, no, no + 2);
  return result.at(0);
}

IntBoxPtr Polyline::offsetBox(int halfWidth, int no) const {
  LineSegment currentLineSegment(*this, no + 1);
  return currentLineSegment.boundingBox()->offset(halfWidth);
}

// ---- transformations ----

PolylinePtr Polyline::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) return selfPolyline();
  std::vector<LinePtr> newArray;
  newArray.reserve(lines.size());
  for (const auto& l : lines) newArray.push_back(l->translateBy(vector));
  return Polyline::make(newArray);
}

PolylinePtr Polyline::turn90Degree(int factor, const IntPoint& pole) const {
  std::vector<LinePtr> newArray;
  newArray.reserve(lines.size());
  for (const auto& l : lines) newArray.push_back(l->turn90Degree(factor, pole));
  return Polyline::make(newArray);
}

PolylinePtr Polyline::rotateApprox(double angle, const FloatPoint& pole) const {
  if (angle == 0) return selfPolyline();
  std::vector<PointPtr> newCorners;
  newCorners.reserve(static_cast<size_t>(std::max(this->cornerCount(), 0)));
  for (int i = 0; i < this->cornerCount(); i++) {
    newCorners.push_back(this->cornerApprox(i).rotate(angle, pole).round());
  }
  return Polyline::make(newCorners);
}

PolylinePtr Polyline::mirrorVertical(const IntPoint& pole) const {
  std::vector<LinePtr> newArray;
  newArray.reserve(lines.size());
  for (const auto& l : lines) newArray.push_back(l->mirrorVertical(pole));
  return Polyline::make(newArray);
}

PolylinePtr Polyline::mirrorHorizontal(const IntPoint& pole) const {
  std::vector<LinePtr> newArray;
  newArray.reserve(lines.size());
  for (const auto& l : lines) newArray.push_back(l->mirrorHorizontal(pole));
  return Polyline::make(newArray);
}

// ---- bounding shapes ----

IntBoxPtr Polyline::boundingBox(int requestedFromCornerNo, int requestedToCornerNo) const {
  int fromCornerNo = std::max(requestedFromCornerNo, 0);
  int toCornerNo = std::min(requestedToCornerNo, static_cast<int>(lines.size()) - 2);
  double llx = INT_MAX;
  double lly = llx;
  double urx = INT_MIN;
  double ury = urx;
  for (int i = fromCornerNo; i <= toCornerNo; i++) {
    FloatPoint currentCorner = cornerApprox(i);
    llx = std::min(llx, currentCorner.x);
    lly = std::min(lly, currentCorner.y);
    urx = std::max(urx, currentCorner.x);
    ury = std::max(ury, currentCorner.y);
  }
  return IntBox::make(javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::floor(lly)),
                      javaDoubleToInt(std::ceil(urx)), javaDoubleToInt(std::ceil(ury)));
}

IntBoxPtr Polyline::boundingBox() const {
  datastructures::callOnce(boxOnce_,
                 [this] { precalculatedBoundingBox_ = boundingBox(0, cornerCount() - 1); });
  return precalculatedBoundingBox_;
}

IntOctagonPtr Polyline::boundingOctagon(int requestedFromCornerNo, int requestedToCornerNo) const {
  int fromCornerNo = std::max(requestedFromCornerNo, 0);
  int toCornerNo = std::min(requestedToCornerNo, static_cast<int>(lines.size()) - 2);
  double lx = INT_MAX;
  double ly = INT_MAX;
  double rx = INT_MIN;
  double uy = INT_MIN;
  double ulx = INT_MAX;
  double lrx = INT_MIN;
  double llx = INT_MAX;
  double urx = INT_MIN;
  for (int i = fromCornerNo; i <= toCornerNo; i++) {
    FloatPoint current = cornerApprox(i);
    lx = std::min(lx, current.x);
    ly = std::min(ly, current.y);
    rx = std::max(rx, current.x);
    uy = std::max(uy, current.y);
    double tmp = current.x - current.y;
    ulx = std::min(ulx, tmp);
    lrx = std::max(lrx, tmp);
    tmp = current.x + current.y;
    llx = std::min(llx, tmp);
    urx = std::max(urx, tmp);
  }
  return IntOctagon::make(javaDoubleToInt(std::floor(lx)), javaDoubleToInt(std::floor(ly)),
                          javaDoubleToInt(std::ceil(rx)), javaDoubleToInt(std::ceil(uy)),
                          javaDoubleToInt(std::floor(ulx)), javaDoubleToInt(std::ceil(lrx)),
                          javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::ceil(urx)));
}

// ---- distance ----

std::optional<FloatPoint> Polyline::nearestPointApprox(const FloatPoint& fromPoint) const {
  double minDistance = std::numeric_limits<double>::max();
  std::optional<FloatPoint> nearestPoint;
  const std::vector<FloatPoint>& corners = cornerApproxArr();
  for (const FloatPoint& c : corners) {
    double currentDistance = c.distance(fromPoint);
    if (currentDistance < minDistance) {
      minDistance = currentDistance;
      nearestPoint = c;
    }
  }
  constexpr double ctolerance = 1;
  for (size_t i = 1; i + 1 < lines.size(); i++) {
    FloatPoint projection = fromPoint.projectionApprox(*lines[i]);
    double currentDistance = projection.distance(fromPoint);
    if (currentDistance < minDistance) {
      double segmentLength = corners[i].distance(corners[i - 1]);
      if (projection.distance(corners[i]) + projection.distance(corners[i - 1]) <
          segmentLength + ctolerance) {
        minDistance = currentDistance;
        nearestPoint = projection;
      }
    }
  }
  return nearestPoint;
}

double Polyline::distance(const FloatPoint& fromPoint) const {
  return fromPoint.distance(nearestPointApprox(fromPoint).value());
}

// ---- combine / split ----

PolylinePtr Polyline::combine(const PolylinePtr& other) const {
  if (!other || lines.size() < 3 || other->lines.size() < 3) return selfPolyline();
  bool combineAtStart;
  bool combineOtherAtStart;
  if (firstCorner()->equals(*other->firstCorner())) {
    combineAtStart = true;
    combineOtherAtStart = true;
  } else if (firstCorner()->equals(*other->lastCorner())) {
    combineAtStart = true;
    combineOtherAtStart = false;
  } else if (lastCorner()->equals(*other->firstCorner())) {
    combineAtStart = false;
    combineOtherAtStart = true;
  } else if (lastCorner()->equals(*other->lastCorner())) {
    combineAtStart = false;
    combineOtherAtStart = false;
  } else {
    return selfPolyline();
  }
  const auto& o = other->lines;
  std::vector<LinePtr> newLines;
  newLines.reserve(lines.size() + o.size() - 2);
  if (combineAtStart) {
    if (combineOtherAtStart) {
      for (size_t i = 0; i + 1 < o.size(); i++) newLines.push_back(o[o.size() - i - 1]->opposite());
    } else {
      newLines.insert(newLines.end(), o.begin(), o.end() - 1);
    }
    newLines.insert(newLines.end(), lines.begin() + 1, lines.end());
  } else {
    newLines.insert(newLines.end(), lines.begin(), lines.end() - 1);
    if (combineOtherAtStart) {
      newLines.insert(newLines.end(), o.begin() + 1, o.end());
    } else {
      for (size_t i = 1; i < o.size(); i++) newLines.push_back(o[o.size() - i - 1]->opposite());
    }
  }
  return Polyline::make(newLines);
}

std::vector<PolylinePtr> Polyline::split(int lineIndex, const LinePtr& endLine) const {
  return split(lineIndex, *endLine);
}

std::vector<PolylinePtr> Polyline::split(int lineIndex, const Line& endLineRef) const {
  const int len = static_cast<int>(lines.size());
  if (lineIndex < 1 || lineIndex > len - 2) {
    FRLogger::warn("Polyline.split: lineIndex out of range");
    return {};
  }
  if (this->lines[static_cast<size_t>(lineIndex)]->isParallel(endLineRef)) return {};
  LinePtr endLine = endLineRef.self();
  PointPtr newEndCorner = this->lines[static_cast<size_t>(lineIndex)]->intersection(endLineRef);
  if (FRLogger::isGranularTraceActive()) {
    PointPtr last = this->lastCorner();
    FRLogger::trace("Polyline.split", "compare_trace_split_called",
                    "lineIndex=" + std::to_string(lineIndex) +
                        ", lines.length=" + std::to_string(len) +
                        ", lines.length-2=" + std::to_string(len - 2) +
                        ", newEndCorner=" + debugPoint(newEndCorner) +
                        " (type=" + simpleClassName(newEndCorner) + ")" +
                        ", lastCorner=" + debugPoint(last) + " (type=" + simpleClassName(last) +
                        ")" + ", equals=" + (newEndCorner->equals(*last) ? "true" : "false"),
                    "Polyline split lineIndex=" + std::to_string(lineIndex) + " " +
                        pointList({this->firstCorner(), newEndCorner, last}));
  }
  if (FRLogger::isGranularTraceActive()) {
    std::string sb = "    CORNERS:";
    for (int i = 0; i < this->cornerCount(); i++) sb += " " + this->cornerApprox(i).toString();
    FRLogger::trace("Polyline.split", "compare_trace_split_corners", sb,
                    "Polyline split lineIndex=" + std::to_string(lineIndex) + " " +
                        pointList({this->firstCorner(), newEndCorner, this->lastCorner()}));
  }
  if ((lineIndex == 1 && newEndCorner->equals(*this->firstCorner())) ||
      (lineIndex >= len - 2 && newEndCorner->equals(*this->lastCorner()))) {
    return {};
  }
  std::vector<LinePtr> firstPiece(lines.begin(), lines.begin() + lineIndex + 1);
  if (!this->corner(lineIndex - 1)->equals(*newEndCorner)) firstPiece.push_back(endLine);
  std::vector<LinePtr> secondPiece;
  if (!this->corner(lineIndex)->equals(*newEndCorner)) secondPiece.push_back(endLine);
  secondPiece.insert(secondPiece.end(), lines.begin() + lineIndex, lines.end());
  PolylinePtr first = Polyline::make(firstPiece);
  PolylinePtr second = Polyline::make(secondPiece);
  if (first->isPoint() || second->isPoint()) return {};
  return {first, second};
}

PolylinePtr Polyline::skipLines(int fromNo, int toNo) const {
  if (fromNo < 0 || toNo > static_cast<int>(lines.size()) - 1 || fromNo > toNo) {
    return selfPolyline();
  }
  std::vector<LinePtr> newLines(lines.begin(), lines.begin() + fromNo);
  newLines.insert(newLines.end(), lines.begin() + toNo + 1, lines.end());
  return Polyline::make(newLines);
}

bool Polyline::contains(const Point& point) const {
  for (int i = 1; i < static_cast<int>(lines.size()) - 1; i++) {
    LineSegment currentSegment(*this, i);
    if (currentSegment.contains(point)) return true;
  }
  return false;
}

std::optional<LineSegment> Polyline::projectionLine(const PointPtr& point) const {
  if (!point) {
    FRLogger::warn(
        "Polyline.projectionLine: fromPoint is null; returning null. "
        "This indicates a degenerate routing connection was attempted with an "
        "uninitialized endpoint.");
    return std::nullopt;
  }
  FloatPoint fromPoint = point->toFloat();
  double minDistance = std::numeric_limits<double>::max();
  LinePtr resultLine;
  LinePtr nearestLine;
  for (size_t i = 1; i + 1 < lines.size(); i++) {
    FloatPoint projection = fromPoint.projectionApprox(*lines[i]);
    double currentDistance = projection.distance(fromPoint);
    if (currentDistance < minDistance) {
      DirectionPtr directionTowardsLine = this->lines[i]->perpendicularDirection(*point);
      if (!directionTowardsLine) continue;
      LinePtr currentResultLine;
      try {
        currentResultLine = Line::make(point, *directionTowardsLine);
      } catch (const std::invalid_argument&) {
        continue;
      }
      PointPtr prevCorner = this->corner(static_cast<int>(i) - 1);
      PointPtr nextCorner = this->corner(static_cast<int>(i));
      Side prevCornerSide = currentResultLine->sideOf(*prevCorner);
      Side nextCornerSide = currentResultLine->sideOf(*nextCorner);
      if (prevCornerSide == nextCornerSide && prevCornerSide != Side::COLLINEAR) continue;
      nearestLine = this->lines[i];
      minDistance = currentDistance;
      resultLine = currentResultLine;
    }
  }
  if (!nearestLine) return std::nullopt;
  LinePtr startLine = dynamic_cast<const IntPoint*>(point.get())
                          ? Line::make(point, *nearestLine->direction())
                          : resultLine->capAt(point);
  if (!startLine) return std::nullopt;
  return LineSegment(startLine, resultLine, nearestLine);
}

PolylinePtr Polyline::shorten(int newLineCount, double lastSegmentLength) const {
  FloatPoint lastCorner = this->cornerApprox(newLineCount - 2);
  FloatPoint prevLastCorner = this->cornerApprox(newLineCount - 3);
  IntPointPtr newLastCorner = prevLastCorner.changeLength(lastCorner, lastSegmentLength).round();
  if (newLastCorner->equals(*this->corner(this->cornerCount() - 2))) {
    return skipLines(newLineCount - 1, newLineCount - 1);
  }
  std::vector<LinePtr> newLines(lines.begin(), lines.begin() + (newLineCount - 2));
  const Line& base = *lines[static_cast<size_t>(newLineCount - 2)];
  PointPtr firstLinePoint = base.a;
  if (firstLinePoint->equals(*newLastCorner)) firstLinePoint = base.b;
  LinePtr newPrevLastLine = Line::make(firstLinePoint, newLastCorner);
  newLines.push_back(newPrevLastLine);
  newLines.push_back(
      Line::getInstance(newLastCorner, *newPrevLastLine->direction()->turn45Degree(6)));
  return Polyline::make(newLines);
}

}  // namespace freerouting::geometry::planar
