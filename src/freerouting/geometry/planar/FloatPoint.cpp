// Port of app.freerouting.geometry.planar.FloatPoint
#include "freerouting/geometry/planar/FloatPoint.hpp"

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cstdio>
#include <limits>

namespace freerouting::geometry::planar {

FloatPoint::FloatPoint(const IntPoint& pt) : x(pt.x), y(pt.y) {}

IntOctagonPtr FloatPoint::boundingOctagon(const std::vector<FloatPoint>& points) {
  double minX = std::numeric_limits<int32_t>::max();
  double minY = std::numeric_limits<int32_t>::max();
  double maxX = std::numeric_limits<int32_t>::min();
  double maxY = std::numeric_limits<int32_t>::min();
  double minUpperLeftDiagonalX = std::numeric_limits<int32_t>::max();
  double maxLowerRightDiagonalX = std::numeric_limits<int32_t>::min();
  double minLowerLeftDiagonalX = std::numeric_limits<int32_t>::max();
  double maxUpperRightDiagonalX = std::numeric_limits<int32_t>::min();
  for (const FloatPoint& current : points) {
    minX = std::min(minX, current.x);
    minY = std::min(minY, current.y);
    maxX = std::max(maxX, current.x);
    maxY = std::max(maxY, current.y);
    double tmp = current.x - current.y;
    minUpperLeftDiagonalX = std::min(minUpperLeftDiagonalX, tmp);
    maxLowerRightDiagonalX = std::max(maxLowerRightDiagonalX, tmp);
    tmp = current.x + current.y;
    minLowerLeftDiagonalX = std::min(minLowerLeftDiagonalX, tmp);
    maxUpperRightDiagonalX = std::max(maxUpperRightDiagonalX, tmp);
  }
  return std::make_shared<const IntOctagon>(
      javaDoubleToInt(std::floor(minX)), javaDoubleToInt(std::floor(minY)),
      javaDoubleToInt(std::ceil(maxX)), javaDoubleToInt(std::ceil(maxY)),
      javaDoubleToInt(std::floor(minUpperLeftDiagonalX)),
      javaDoubleToInt(std::ceil(maxLowerRightDiagonalX)),
      javaDoubleToInt(std::floor(minLowerLeftDiagonalX)),
      javaDoubleToInt(std::ceil(maxUpperRightDiagonalX)));
}

double FloatPoint::weightedDistance(const FloatPoint& other, double horizontalWeight,
                                   double verticalWeight) const {
  double deltaX = (this->x - other.x) * horizontalWeight;
  double deltaY = (this->y - other.y) * verticalWeight;
  return std::sqrt(deltaX * deltaX + deltaY * deltaY);
}

namespace {
// Java: (int) Math.round(double)
int roundToInt(double d) { return static_cast<int32_t>(javaRound(d)); }
}  // namespace

IntPointPtr FloatPoint::round() const { return IntPoint::make(roundToInt(x), roundToInt(y)); }

IntPointPtr FloatPoint::roundToTheRight(const Direction& dir) const {
  FloatPoint directionVector = dir.getVector()->toFloat();
  int roundedX;
  if (directionVector.y > 0) {
    roundedX = javaDoubleToInt(std::ceil(x));
  } else if (directionVector.y < 0) {
    roundedX = javaDoubleToInt(std::floor(x));
  } else {
    roundedX = roundToInt(x);
  }
  int roundedY;
  if (directionVector.x > 0) {
    roundedY = javaDoubleToInt(std::floor(y));
  } else if (directionVector.x < 0) {
    roundedY = javaDoubleToInt(std::ceil(y));
  } else {
    roundedY = roundToInt(y);
  }
  return IntPoint::make(roundedX, roundedY);
}

IntPointPtr FloatPoint::roundToGrid(int horizontalGrid, int verticalGrid) const {
  double roundedX =
      horizontalGrid > 0 ? javaRint(this->x / horizontalGrid) * horizontalGrid : this->x;
  double roundedY = verticalGrid > 0 ? javaRint(this->y / verticalGrid) * verticalGrid : this->y;
  return IntPoint::make(javaDoubleToInt(roundedX), javaDoubleToInt(roundedY));
}

IntPointPtr FloatPoint::roundToTheLeft(const Direction& dir) const {
  FloatPoint directionVector = dir.getVector()->toFloat();
  int roundedX;
  if (directionVector.y > 0) {
    roundedX = javaDoubleToInt(std::floor(x));
  } else if (directionVector.y < 0) {
    roundedX = javaDoubleToInt(std::ceil(x));
  } else {
    roundedX = roundToInt(x);
  }
  int roundedY;
  if (directionVector.x > 0) {
    roundedY = javaDoubleToInt(std::ceil(y));
  } else if (directionVector.x < 0) {
    roundedY = javaDoubleToInt(std::floor(y));
  } else {
    roundedY = roundToInt(y);
  }
  return IntPoint::make(roundedX, roundedY);
}

FloatPoint FloatPoint::projectionApprox(const Line& line) const {
  FloatLine floatLine(line.a->toFloat(), line.b->toFloat());
  return floatLine.perpendicularProjection(*this);
}

double FloatPoint::scalarProduct(const FloatPoint& p1, const FloatPoint& p2) const {
  double dx1 = p1.x - this->x;
  double dx2 = p2.x - this->x;
  double dy1 = p1.y - this->y;
  double dy2 = p2.y - this->y;
  return dx1 * dx2 + dy1 * dy2;
}

FloatPoint FloatPoint::changeSize(double newSize) const {
  if (x == 0 && y == 0) {
    // the size of the zero point cannot be changed
    return *this;
  }
  double length = std::sqrt(x * x + y * y);
  return FloatPoint((x * newSize) / length, (y * newSize) / length);
}

FloatPoint FloatPoint::changeLength(const FloatPoint& toPoint, double newLength) const {
  double dx = toPoint.x - this->x;
  double dy = toPoint.y - this->y;
  if (dx == 0 && dy == 0) {
    logger::FRLogger::warn("IntPoint.change_length: Points are equal");
    return toPoint;
  }
  double length = std::sqrt(dx * dx + dy * dy);
  return FloatPoint(this->x + (dx * newLength) / length, this->y + (dy * newLength) / length);
}

FloatPoint FloatPoint::middlePoint(const FloatPoint& toPoint) const {
  return FloatPoint(0.5 * (this->x + toPoint.x), 0.5 * (this->y + toPoint.y));
}

Side FloatPoint::sideOf(const FloatPoint& p1, const FloatPoint& p2) const {
  double d21X = p2.x - p1.x;
  double d21Y = p2.y - p1.y;
  double d01X = this->x - p1.x;
  double d01Y = this->y - p1.y;
  double determinant = d21X * d01Y - d21Y * d01X;
  return side::of(determinant);
}

FloatPoint FloatPoint::rotate(double angle, const FloatPoint& pole) const {
  if (angle == 0) return *this;
  double dx = x - pole.x;
  double dy = y - pole.y;
  double sinAngle = std::sin(angle);
  double cosAngle = std::cos(angle);
  double newDx = dx * cosAngle - dy * sinAngle;
  double newDy = dx * sinAngle + dy * cosAngle;
  return FloatPoint(pole.x + newDx, pole.y + newDy);
}

FloatPoint FloatPoint::turn90Degree(int factor) const {
  int n = factor;
  while (n < 0) n += 4;
  while (n >= 4) n -= 4;
  switch (n) {
    case 0: return FloatPoint(x, y);
    case 1: return FloatPoint(-y, x);
    case 2: return FloatPoint(-x, -y);
    case 3: return FloatPoint(y, -x);
    default: return ZERO();
  }
}

FloatPoint FloatPoint::turn90Degree(int factor, const FloatPoint& pole) const {
  FloatPoint v = this->subtract(pole);
  v = v.turn90Degree(factor);
  return pole.add(v);
}

bool FloatPoint::isContainedInBox(const FloatPoint& p1, const FloatPoint& p2,
                                  double tolerance) const {
  double minX, maxX;
  if (p1.x < p2.x) {
    minX = p1.x;
    maxX = p2.x;
  } else {
    minX = p2.x;
    maxX = p1.x;
  }
  if (this->x < minX - tolerance || this->x > maxX + tolerance) return false;
  double minY, maxY;
  if (p1.y < p2.y) {
    minY = p1.y;
    maxY = p2.y;
  } else {
    minY = p2.y;
    maxY = p1.y;
  }
  return this->y >= minY - tolerance && this->y <= maxY + tolerance;
}

IntBoxPtr FloatPoint::boundingBox() const {
  auto lowerLeft =
      IntPoint::make(javaDoubleToInt(std::floor(this->x)), javaDoubleToInt(std::floor(this->y)));
  auto upperRight =
      IntPoint::make(javaDoubleToInt(std::ceil(this->x)), javaDoubleToInt(std::ceil(this->y)));
  return std::make_shared<const IntBox>(lowerLeft, upperRight);
}

std::vector<FloatPoint> FloatPoint::tangentialPoints(const FloatPoint& toPoint,
                                                     double distance) const {
  // turn the situation 90 degree if the x difference is smaller than the y difference
  // for better numerical stability
  double dx = std::fabs(this->x - toPoint.x);
  double dy = std::fabs(this->y - toPoint.y);
  bool situationTurned = dy > dx;
  FloatPoint pole;
  FloatPoint circleCenter;
  if (situationTurned) {
    pole = FloatPoint(-this->y, this->x);
    circleCenter = FloatPoint(-toPoint.y, toPoint.x);
  } else {
    pole = *this;
    circleCenter = toPoint;
  }
  dx = pole.x - circleCenter.x;
  dy = pole.y - circleCenter.y;
  double dxSquare = dx * dx;
  double dySquare = dy * dy;
  double distSquare = dxSquare + dySquare;
  double radiusSquare = distance * distance;
  double discriminant = radiusSquare * dySquare - (radiusSquare - dxSquare) * distSquare;
  if (discriminant <= 0) {
    // pole is inside the circle.
    return {};
  }
  double squareRoot = std::sqrt(discriminant);
  double a1 = radiusSquare * dy;
  double dy1 = (a1 + distance * squareRoot) / distSquare;
  double dy2 = (a1 - distance * squareRoot) / distSquare;
  double firstPointY = dy1 + circleCenter.y;
  double firstPointX = (radiusSquare - dy * dy1) / dx + circleCenter.x;
  double secondPointY = dy2 + circleCenter.y;
  double secondPointX = (radiusSquare - dy * dy2) / dx + circleCenter.x;
  if (situationTurned) {
    // turn the result by 270 degree
    return {FloatPoint(firstPointY, -firstPointX), FloatPoint(secondPointY, -secondPointX)};
  }
  return {FloatPoint(firstPointX, firstPointY), FloatPoint(secondPointX, secondPointY)};
}

std::optional<FloatPoint> FloatPoint::leftTangentialPoint(const FloatPoint& toPoint,
                                                          double distance) const {
  auto tangentPoints = tangentialPoints(toPoint, distance);
  if (tangentPoints.size() < 2) return std::nullopt;
  if (toPoint.sideOf(*this, tangentPoints[0]) == Side::ON_THE_RIGHT) return tangentPoints[0];
  return tangentPoints[1];
}

std::optional<FloatPoint> FloatPoint::rightTangentialPoint(const FloatPoint& toPoint,
                                                           double distance) const {
  auto tangentPoints = tangentialPoints(toPoint, distance);
  if (tangentPoints.size() < 2) return std::nullopt;
  if (toPoint.sideOf(*this, tangentPoints[0]) == Side::ON_THE_LEFT) return tangentPoints[0];
  return tangentPoints[1];
}

FloatPoint FloatPoint::circleCenter(const FloatPoint& p1, const FloatPoint& p2) const {
  double slope1 = (p1.y - this->y) / (p1.x - this->x);
  double slope2 = (p2.y - p1.y) / (p2.x - p1.x);
  double centerX =
      (slope1 * slope2 * (this->y - p2.y) + slope2 * (this->x + p1.x) - slope1 * (p1.x + p2.x)) /
      (2 * (slope2 - slope1));
  double centerY = (0.5 * (this->x + p1.x) - centerX) / slope1 + 0.5 * (this->y + p1.y);
  return FloatPoint(centerX, centerY);
}

bool FloatPoint::insideCircle(const FloatPoint& p1, const FloatPoint& p2,
                              const FloatPoint& p3) const {
  FloatPoint center = p1.circleCenter(p2, p3);
  double radiusSquare = center.distanceSquare(p1);
  // - 1 is a tolerance for numerical stability.
  return this->distanceSquare(center) < radiusSquare - 1;
}

namespace {
// Java NumberFormat (Locale.ENGLISH) with grouping and max/min fraction digits.
std::string formatNumber(double v, int minFraction, int maxFraction) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.*f", maxFraction, v);
  std::string s(buf);
  // strip trailing zeros beyond minFraction
  auto dot = s.find('.');
  if (dot != std::string::npos) {
    size_t minEnd = dot + 1 + static_cast<size_t>(minFraction);
    while (s.size() > minEnd && s.back() == '0') s.pop_back();
    if (s.back() == '.') s.pop_back();
  }
  if (s == "-0") s = "0";
  // thousands grouping
  bool neg = !s.empty() && s[0] == '-';
  std::string intPart = s.substr(neg ? 1 : 0, (dot = s.find('.')) == std::string::npos
                                                  ? std::string::npos
                                                  : dot - (neg ? 1 : 0));
  std::string rest = dot == std::string::npos ? "" : s.substr(dot);
  std::string grouped;
  int count = 0;
  for (auto it = intPart.rbegin(); it != intPart.rend(); ++it) {
    if (count > 0 && count % 3 == 0) grouped.insert(grouped.begin(), ',');
    grouped.insert(grouped.begin(), *it);
    ++count;
  }
  return (neg ? "-" : "") + grouped + rest;
}
}  // namespace

std::string FloatPoint::toString() const {
  return "(" + formatNumber(x, 0, 4) + " , " + formatNumber(y, 0, 4) + ")";
}

std::string FloatPoint::toString(int fractionDigits, int padding) const {
  char bx[96], by[96];
  std::snprintf(bx, sizeof bx, "%*s", padding, formatNumber(x, fractionDigits, fractionDigits).c_str());
  std::snprintf(by, sizeof by, "%*s", padding, formatNumber(-y, fractionDigits, fractionDigits).c_str());
  return std::string("X ") + bx + "   Y " + by;
}

}  // namespace freerouting::geometry::planar
