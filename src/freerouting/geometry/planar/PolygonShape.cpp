// Port of app.freerouting.geometry.planar.PolygonShape
#include "freerouting/geometry/planar/PolygonShape.hpp"

#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polygon.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <sstream>

namespace freerouting::geometry::planar {

using logger::FRLogger;

namespace {

constexpr int kSeed = 99;

// Java: ThreadLocal<Random> seeded with 99 and reseeded at every top-level split.
JavaRandom& randomGenerator() {
  thread_local JavaRandom generator(kSeed);
  return generator;
}

const IntDirection& intDir(const Line& line) {
  return static_cast<const IntDirection&>(*line.direction());
}

// Java Double.toString is not reproduced exactly; this is only used in a warning message.
std::string doubleToString(double d) {
  std::ostringstream os;
  os << d;
  return os.str();
}

}  // namespace

// ---- construction ----

std::vector<PointPtr> PolygonShape::normalizeCorners(const Polygon& polygon) {
  std::optional<Polygon> reverted;
  const Polygon* currentPolygon = &polygon;
  if (polygon.windingNumberAfterClosing() < 0) {
    reverted = polygon.revertCorners();
    currentPolygon = &*reverted;
  }
  std::vector<PointPtr> currentCorners = currentPolygon->cornerArray();
  int lastCornerNo = static_cast<int>(currentCorners.size()) - 1;
  auto C = [&currentCorners](int i) -> const Point& { return *currentCorners[static_cast<size_t>(i)]; };
  if (lastCornerNo > 0 && C(0).equals(C(lastCornerNo))) --lastCornerNo;
  bool lastPointCollinear = false;
  if (lastCornerNo >= 2) {
    lastPointCollinear = C(lastCornerNo).sideOf(C(lastCornerNo - 1), C(0)) == Side::COLLINEAR;
  }
  if (lastPointCollinear) --lastCornerNo;
  int firstCornerNo = 0;
  bool firstPointCollinear = false;
  if (lastCornerNo - firstCornerNo >= 2) {
    firstPointCollinear = C(0).sideOf(C(1), C(lastCornerNo)) == Side::COLLINEAR;
  }
  if (firstPointCollinear) ++firstCornerNo;
  int startCornerNo = firstCornerNo;
  std::vector<PointPtr> result;
  if (lastCornerNo < firstCornerNo) return result;  // Java would index out of range here
  FloatPoint startCorner = C(startCornerNo).toFloat();
  for (int i = startCornerNo + 1; i <= lastCornerNo; i++) {
    FloatPoint currentCorner = C(i).toFloat();
    if (currentCorner.y < startCorner.y ||
        (currentCorner.y == startCorner.y && currentCorner.x < startCorner.x)) {
      startCornerNo = i;
      startCorner = currentCorner;
    }
  }
  result.reserve(static_cast<size_t>(lastCornerNo - firstCornerNo + 1));
  for (int i = startCornerNo; i <= lastCornerNo; i++) {
    result.push_back(currentCorners[static_cast<size_t>(i)]);
  }
  for (int i = firstCornerNo; i < startCornerNo; i++) {
    result.push_back(currentCorners[static_cast<size_t>(i)]);
  }
  return result;
}

PolygonShape::PolygonShape(const Polygon& polygon) : corners(normalizeCorners(polygon)) {}

PolygonShape::PolygonShape(const std::vector<PointPtr>& corners)
    : PolygonShape(Polygon(corners)) {}

PolygonShapePtr PolygonShape::selfPolygonShape() const {
  if (weak_from_this().expired()) return PolygonShape::make(corners);
  return as<PolygonShape>(selfArea());
}

PointPtr PolygonShape::corner(int no) const {
  if (no < 0 || no >= static_cast<int>(corners.size())) {
    FRLogger::warn("PolygonShape.corner: no out of range");
    return nullptr;
  }
  return corners[static_cast<size_t>(no)];
}

// ---- intersection tests ----

bool PolygonShape::intersects(const Shape& shape) const {
  if (auto other = dynamic_cast<const PolygonShape*>(&shape)) {
    std::vector<TileShapePtr> convexPieces = splitToConvex();
    std::vector<TileShapePtr> otherPieces = other->splitToConvex();
    for (const auto& piece : convexPieces) {
      for (const auto& otherPiece : otherPieces) {
        if (piece->intersects(static_cast<const Shape&>(*otherPiece))) return true;
      }
    }
    return false;
  }
  return shape.intersects(*this);
}

bool PolygonShape::intersects(const Circle& circle) const {
  for (const auto& piece : splitToConvex()) {
    if (piece->intersects(circle)) return true;
  }
  return false;
}

bool PolygonShape::intersects(const Simplex& simplex) const {
  for (const auto& piece : splitToConvex()) {
    if (piece->intersects(simplex)) return true;
  }
  return false;
}

bool PolygonShape::intersects(const IntOctagon& oct) const {
  for (const auto& piece : splitToConvex()) {
    if (piece->intersects(oct)) return true;
  }
  return false;
}

bool PolygonShape::intersects(const IntBox& box) const {
  for (const auto& piece : splitToConvex()) {
    if (piece->intersects(box)) return true;
  }
  return false;
}

std::vector<PolylinePtr> PolygonShape::cutout(const Polyline& polyline) const {
  FRLogger::warn("PolygonShape.cutout not yet implemented");
  return {};
}

PolygonShapePtr PolygonShape::enlarge(double offset) const {
  if (offset == 0) return selfPolygonShape();
  FRLogger::warn("PolygonShape.enlarge not yet implemented");
  return nullptr;
}

double PolygonShape::borderDistance(const FloatPoint& point) const {
  if (corners.empty()) return 0;
  FloatPoint prevCorner = corners.back()->toFloat();
  double result = prevCorner.distance(point);
  for (const auto& c : corners) {
    FloatPoint currentCorner = c->toFloat();
    result = std::min(result, FloatLine(prevCorner, currentCorner).segmentDistance(point));
    prevCorner = currentCorner;
  }
  return result;
}

double PolygonShape::smallestRadius() const { return borderDistance(centreOfGravity()); }

bool PolygonShape::contains(const FloatPoint& point) const {
  for (const auto& piece : splitToConvex()) {
    if (piece->contains(point)) return true;
  }
  return false;
}

bool PolygonShape::containsInside(const Point& point) const {
  if (containsOnBorder(point)) return false;
  return !isOutside(point);
}

bool PolygonShape::isOutside(const Point& point) const {
  for (const auto& piece : splitToConvex()) {
    if (!piece->isOutside(point)) return false;
  }
  return true;
}

bool PolygonShape::containsOnBorder(const Point& point) const {
  const size_t n = corners.size();
  for (size_t i = 0; i < n; i++) {
    const Point& a = *corners[i];
    const Point& b = *corners[(i + 1) % n];
    if (point.equals(a)) return true;
    if (point.sideOf(a, b) != Side::COLLINEAR) continue;
    if (point.compareX(a) * point.compareX(b) <= 0 && point.compareY(a) * point.compareY(b) <= 0) {
      return true;
    }
  }
  return false;
}

double PolygonShape::distance(const FloatPoint& point) const {
  FRLogger::warn("PolygonShape.distance not yet implemented");
  return 0;
}

// ---- transformations ----

PolygonShapePtr PolygonShape::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) return selfPolygonShape();
  std::vector<PointPtr> newCorners;
  newCorners.reserve(corners.size());
  for (const auto& c : corners) newCorners.push_back(c->translateBy(vector));
  return PolygonShape::make(newCorners);
}

PolygonShapePtr PolygonShape::turn90Degree(int factor, const IntPoint& pole) const {
  std::vector<PointPtr> newCorners;
  newCorners.reserve(corners.size());
  for (const auto& c : corners) newCorners.push_back(c->turn90Degree(factor, pole));
  return PolygonShape::make(newCorners);
}

PolygonShapePtr PolygonShape::rotateApprox(double angle, const FloatPoint& pole) const {
  if (angle == 0) return selfPolygonShape();
  std::vector<PointPtr> newCorners;
  newCorners.reserve(corners.size());
  for (const auto& c : corners) newCorners.push_back(c->toFloat().rotate(angle, pole).round());
  return PolygonShape::make(newCorners);
}

PolygonShapePtr PolygonShape::mirrorVertical(const IntPoint& pole) const {
  std::vector<PointPtr> newCorners;
  newCorners.reserve(corners.size());
  for (const auto& c : corners) newCorners.push_back(c->mirrorVertical(pole));
  return PolygonShape::make(newCorners);
}

PolygonShapePtr PolygonShape::mirrorHorizontal(const IntPoint& pole) const {
  std::vector<PointPtr> newCorners;
  newCorners.reserve(corners.size());
  for (const auto& c : corners) newCorners.push_back(c->mirrorHorizontal(pole));
  return PolygonShape::make(newCorners);
}

// ---- bounding shapes ----

RegularTileShapePtr PolygonShape::boundingShapeImpl(const ShapeBoundingDirections& dirs) const {
  return dirs.bounds(*this);
}

IntBoxPtr PolygonShape::boundingBox() const {
  datastructures::callOnce(boxOnce_, [this] {
    double llx = INT_MAX;
    double lly = INT_MAX;
    double urx = INT_MIN;
    double ury = INT_MIN;
    for (const auto& c : corners) {
      FloatPoint current = c->toFloat();
      llx = std::min(llx, current.x);
      lly = std::min(lly, current.y);
      urx = std::max(urx, current.x);
      ury = std::max(ury, current.y);
    }
    precalculatedBoundingBox_ =
        IntBox::make(javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::floor(lly)),
                     javaDoubleToInt(std::ceil(urx)), javaDoubleToInt(std::ceil(ury)));
  });
  return precalculatedBoundingBox_;
}

IntOctagonPtr PolygonShape::boundingOctagon() const {
  datastructures::callOnce(octOnce_, [this] {
    double lx = INT_MAX;
    double ly = INT_MAX;
    double rx = INT_MIN;
    double uy = INT_MIN;
    double ulx = INT_MAX;
    double lrx = INT_MIN;
    double llx = INT_MAX;
    double urx = INT_MIN;
    for (const auto& c : corners) {
      FloatPoint current = c->toFloat();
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
    precalculatedBoundingOctagon_ = IntOctagon::make(
        javaDoubleToInt(std::floor(lx)), javaDoubleToInt(std::floor(ly)),
        javaDoubleToInt(std::ceil(rx)), javaDoubleToInt(std::ceil(uy)),
        javaDoubleToInt(std::floor(ulx)), javaDoubleToInt(std::ceil(lrx)),
        javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::ceil(urx)));
  });
  return precalculatedBoundingOctagon_;
}

bool PolygonShape::isConvex() const {
  const size_t n = corners.size();
  if (n <= 2) return true;
  PointPtr prevPoint = corners[n - 1];
  PointPtr currentPoint = corners[0];
  PointPtr nextPoint = corners[1];
  for (size_t ind = 0; ind < n; ind++) {
    if (nextPoint->sideOf(*prevPoint, *currentPoint) == Side::ON_THE_RIGHT) return false;
    prevPoint = currentPoint;
    currentPoint = nextPoint;
    if (ind == n - 2) {
      nextPoint = corners[0];
    } else if (ind == n - 1) {
      nextPoint = corners[1];
    } else {
      nextPoint = corners[ind + 2];
    }
  }
  LinePtr firstLine = Line::make(corners[n - 1], corners[0]);
  LinePtr currentLine = Line::make(corners[0], corners[1]);
  const IntDirection& firstDirection = intDir(*firstLine);
  double lastDet = firstDirection.determinant(intDir(*currentLine));
  for (size_t ind2 = 2; ind2 < n; ind2++) {
    currentLine = Line::make(currentLine->b, corners[ind2]);
    double currentDet = firstDirection.determinant(intDir(*currentLine));
    if (lastDet <= 0 && currentDet > 0) return false;
    lastDet = currentDet;
  }
  return true;
}

PolygonShapePtr PolygonShape::convexHull() const {
  const size_t n = corners.size();
  if (n <= 2) return selfPolygonShape();
  PointPtr prevPoint = corners[n - 1];
  PointPtr currentPoint = corners[0];
  for (size_t ind = 0; ind < n; ind++) {
    PointPtr nextPoint = (ind == n - 1) ? corners[0] : corners[ind + 1];
    if (nextPoint->sideOf(*prevPoint, *currentPoint) != Side::ON_THE_LEFT) {
      std::vector<PointPtr> newCorners = corners;
      newCorners.erase(newCorners.begin() + static_cast<std::ptrdiff_t>(ind));
      PolygonShapePtr result = PolygonShape::make(newCorners);
      return result->convexHull();
    }
    prevPoint = currentPoint;
    currentPoint = nextPoint;
  }
  return selfPolygonShape();
}

TileShapePtr PolygonShape::boundingTile() const {
  PolygonShapePtr hull = convexHull();
  const auto& hc = hull->corners;
  std::vector<LinePtr> boundingLines(hc.size());
  for (size_t i = 0; i + 1 < boundingLines.size(); i++) {
    boundingLines[i] = Line::make(hc[i], hc[i + 1]);
  }
  boundingLines.back() = Line::make(hc.back(), hc.front());
  return TileShape::getInstance(boundingLines);
}

double PolygonShape::area() const {
  if (dimension() < 2) return 0;
  double result = 0;
  const size_t n = corners.size();
  FloatPoint prevCorner = corners[n - 2]->toFloat();
  FloatPoint currentCorner = corners[n - 1]->toFloat();
  for (size_t i = 0; i < n; i++) {
    FloatPoint nextCorner = corners[i]->toFloat();
    result += currentCorner.x * (nextCorner.y - prevCorner.y);
    prevCorner = currentCorner;
    currentCorner = nextCorner;
  }
  return 0.5 * std::fabs(result);
}

int PolygonShape::dimension() const {
  if (corners.empty()) return -1;
  if (corners.size() == 1) return 0;
  if (corners.size() == 2) return 1;
  return 2;
}

LinePtr PolygonShape::borderLine(int no) const {
  if (no < 0 || no >= static_cast<int>(corners.size())) {
    FRLogger::warn("PolygonShape.borderLine: no out of range");
    return nullptr;
  }
  const PointPtr& nextCorner =
      (no == static_cast<int>(corners.size()) - 1) ? corners[0] : corners[static_cast<size_t>(no + 1)];
  return Line::make(corners[static_cast<size_t>(no)], nextCorner);
}

FloatPoint PolygonShape::nearestPointApprox(const FloatPoint& fromPoint) const {
  double minDist = std::numeric_limits<double>::max();
  std::optional<FloatPoint> result;
  for (const auto& piece : splitToConvex()) {
    FloatPoint currentNearestPoint = piece->nearestPointApprox(fromPoint);
    double currentDistance = currentNearestPoint.distanceSquare(fromPoint);
    if (currentDistance < minDist) {
      minDist = currentDistance;
      result = currentNearestPoint;
    }
  }
  return result.value();  // Java returns null when there are no pieces
}

// ---- convex split ----

void PolygonShape::reuseConvexPiecesOf(const PolygonShape& source) const {
  if (&source == this) return;
  std::optional<std::vector<TileShapePtr>> sourcePieces;
  {
    std::lock_guard<std::mutex> lock(source.convexMutex_);
    sourcePieces = source.precalculatedConvexPieces_;
  }
  if (!sourcePieces) return;
  if (this->corners.size() != source.corners.size()) return;
  for (size_t i = 0; i < corners.size(); i++) {
    if (!corners[i]->equals(*source.corners[i])) return;
  }
  std::lock_guard<std::mutex> lock(convexMutex_);
  if (!precalculatedConvexPieces_) precalculatedConvexPieces_ = std::move(sourcePieces);
}

std::vector<TileShapePtr> PolygonShape::splitToConvex() const {
  std::lock_guard<std::mutex> lock(convexMutex_);
  if (!precalculatedConvexPieces_) {
    randomGenerator().setSeed(kSeed);
    std::optional<std::vector<PolygonShapePtr>> convexPieces = splitToConvexRecu();
    if (!convexPieces) return {};
    std::vector<TileShapePtr> pieces;
    pieces.reserve(convexPieces->size());
    for (const auto& currentPiece : *convexPieces) {
      pieces.push_back(TileShape::getInstance(currentPiece->corners));
    }
    precalculatedConvexPieces_ = std::move(pieces);
  }
  return *precalculatedConvexPieces_;
}

std::optional<std::vector<PolygonShapePtr>> PolygonShape::splitToConvexRecu() const {
  const int n = static_cast<int>(corners.size());
  auto C = [this](int i) -> const PointPtr& { return corners[static_cast<size_t>(i)]; };
  int startCornerNo = randomGenerator().nextInt(n);
  PointPtr currentCorner = C(startCornerNo);
  PointPtr prevCorner = (startCornerNo != 0) ? C(startCornerNo - 1) : C(n - 1);
  int concaveCornerNo = -1;
  for (int i = 0; i < n; i++) {
    PointPtr nextCorner = (startCornerNo < n - 1) ? C(startCornerNo + 1) : C(0);
    if (nextCorner->sideOf(*prevCorner, *currentCorner) == Side::ON_THE_RIGHT) {
      concaveCornerNo = startCornerNo;
      break;
    }
    prevCorner = currentCorner;
    currentCorner = nextCorner;
    startCornerNo = (startCornerNo + 1) % n;
  }
  std::vector<PolygonShapePtr> result;
  if (concaveCornerNo < 0) {
    result.push_back(selfPolygonShape());
    return result;
  }
  DivisionPoint d = divisionPoint(concaveCornerNo);
  if (!d.projection) return std::nullopt;
  int cornerCount = d.cornerNoAfterProjection - concaveCornerNo;
  if (cornerCount < 0) cornerCount += n;
  ++cornerCount;
  std::vector<PointPtr> firstArr(static_cast<size_t>(cornerCount));
  int cornerInd = concaveCornerNo;
  for (int i = 0; i < cornerCount - 1; i++) {
    firstArr[static_cast<size_t>(i)] = C(cornerInd);
    cornerInd = (cornerInd + 1) % n;
  }
  firstArr[static_cast<size_t>(cornerCount - 1)] = d.projection->round();
  cornerCount = concaveCornerNo - d.cornerNoAfterProjection;
  if (cornerCount < 0) cornerCount += n;
  cornerCount += 2;
  std::vector<PointPtr> lastArr(static_cast<size_t>(cornerCount));
  lastArr[0] = d.projection->round();
  cornerInd = d.cornerNoAfterProjection;
  for (int i = 1; i < cornerCount; i++) {
    lastArr[static_cast<size_t>(i)] = C(cornerInd);
    cornerInd = (cornerInd + 1) % n;
  }
  PolygonShapePtr lastPiece = PolygonShape::make(lastArr);
  PolygonShapePtr firstPiece = PolygonShape::make(firstArr);
  auto c1 = firstPiece->splitToConvexRecu();
  if (!c1) return std::nullopt;
  auto c2 = lastPiece->splitToConvexRecu();
  if (!c2) return std::nullopt;
  result.insert(result.end(), c1->begin(), c1->end());
  result.insert(result.end(), c2->begin(), c2->end());
  return result;
}

PolygonShape::DivisionPoint PolygonShape::divisionPoint(int concaveCornerNo) const {
  const int n = static_cast<int>(corners.size());
  auto C = [this](int i) -> const PointPtr& { return corners[static_cast<size_t>(i)]; };
  FloatPoint concaveCorner = C(concaveCornerNo)->toFloat();
  FloatPoint beforeConcaveCorner =
      (concaveCornerNo != 0) ? C(concaveCornerNo - 1)->toFloat() : C(n - 1)->toFloat();
  FloatPoint afterConcaveCorner =
      (concaveCornerNo == n - 1) ? C(0)->toFloat() : C(concaveCornerNo + 1)->toFloat();
  bool searchRight =
      beforeConcaveCorner.y > concaveCorner.y || concaveCorner.y > afterConcaveCorner.y;
  bool searchLeft =
      beforeConcaveCorner.y < concaveCorner.y || concaveCorner.y < afterConcaveCorner.y;
  bool searchUp = beforeConcaveCorner.x < concaveCorner.x || concaveCorner.x < afterConcaveCorner.x;
  bool searchDown =
      beforeConcaveCorner.x > concaveCorner.x || concaveCorner.x > afterConcaveCorner.x;
  double minProjectionDist = INT_MAX;
  std::optional<FloatPoint> minProjection;
  int cornerNoAfterMinProjection = 0;
  int cornerNoAfterCurrProjection = (concaveCornerNo + 2) % n;
  PointPtr cornerBeforeCurrProjection =
      (cornerNoAfterCurrProjection != 0) ? C(cornerNoAfterCurrProjection - 1) : C(n - 1);
  FloatPoint cornerBeforeProjectionApprox = cornerBeforeCurrProjection->toFloat();
  double currentDistance;
  int loopEnd = n - 2;
  for (int i = 0; i < loopEnd; i++) {
    PointPtr cornerAfterCurrProjection = C(cornerNoAfterCurrProjection);
    FloatPoint cornerAfterProjectionApprox = cornerAfterCurrProjection->toFloat();
    if (cornerBeforeProjectionApprox.y != cornerAfterProjectionApprox.y) {
      double minY = std::min(cornerBeforeProjectionApprox.y, cornerAfterProjectionApprox.y);
      double maxY = std::max(cornerBeforeProjectionApprox.y, cornerAfterProjectionApprox.y);
      if (concaveCorner.y >= minY && concaveCorner.y <= maxY) {
        Line currentLine(cornerBeforeCurrProjection, cornerAfterCurrProjection);
        double xintersection = currentLine.functionInYValueApprox(concaveCorner.y);
        currentDistance = std::fabs(xintersection - concaveCorner.x);
        bool projectionOk =
            currentDistance < minProjectionDist &&
            ((searchRight && xintersection > concaveCorner.x &&
              concaveCorner.y <= cornerAfterProjectionApprox.y) ||
             (searchLeft && xintersection < concaveCorner.x &&
              concaveCorner.y >= cornerAfterProjectionApprox.y));
        if (projectionOk) {
          minProjectionDist = currentDistance;
          cornerNoAfterMinProjection = cornerNoAfterCurrProjection;
          minProjection = FloatPoint(xintersection, concaveCorner.y);
        }
      }
    }
    if (cornerBeforeProjectionApprox.x != cornerAfterProjectionApprox.x) {
      double minX = std::min(cornerBeforeProjectionApprox.x, cornerAfterProjectionApprox.x);
      double maxX = std::max(cornerBeforeProjectionApprox.x, cornerAfterProjectionApprox.x);
      if (concaveCorner.x >= minX && concaveCorner.x <= maxX) {
        Line currentLine(cornerBeforeCurrProjection, cornerAfterCurrProjection);
        double yintersection = currentLine.functionValueApprox(concaveCorner.x);
        currentDistance = std::fabs(yintersection - concaveCorner.y);
        bool projectionOk =
            currentDistance < minProjectionDist &&
            ((searchUp && yintersection > concaveCorner.y &&
              concaveCorner.x >= cornerAfterProjectionApprox.x) ||
             (searchDown && yintersection < concaveCorner.y &&
              concaveCorner.x <= cornerAfterProjectionApprox.x));
        if (projectionOk) {
          minProjectionDist = currentDistance;
          cornerNoAfterMinProjection = cornerNoAfterCurrProjection;
          minProjection = FloatPoint(concaveCorner.x, yintersection);
        }
      }
    }
    cornerBeforeCurrProjection = cornerAfterCurrProjection;
    cornerBeforeProjectionApprox = cornerAfterProjectionApprox;
    cornerNoAfterCurrProjection =
        (cornerNoAfterCurrProjection == n - 1) ? 0 : cornerNoAfterCurrProjection + 1;
  }
  if (minProjectionDist == INT_MAX) {
    std::string cornerList = "[";
    for (size_t k = 0; k < corners.size(); k++) {
      if (k > 0) cornerList += ", ";
      cornerList += corners[k]->toString();
    }
    cornerList += "]";
    FRLogger::warn("PolygonShape.DivisionPoint: projection not found for concave corner #" +
                   std::to_string(concaveCornerNo) + " at (" + doubleToString(concaveCorner.x) +
                   ", " + doubleToString(concaveCorner.y) + ") in polygon with " +
                   std::to_string(n) + " corners: " + cornerList);
  }
  return {cornerNoAfterMinProjection, minProjection};
}

}  // namespace freerouting::geometry::planar
