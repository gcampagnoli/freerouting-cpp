// Port of app.freerouting.geometry.planar.Circle
#include "freerouting/geometry/planar/Circle.hpp"

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace freerouting::geometry::planar {

using logger::FRLogger;

namespace {

int checkedRadius(int radius) {
  if (radius < 0) {
    FRLogger::warn("Circle: unexpected negative radius");
    return -radius;
  }
  return radius;
}

// Java NumberFormat.getInstance(Locale.ENGLISH).format(int): digits grouped by ','.
std::string formatGrouped(int value) {
  std::string digits = std::to_string(static_cast<long long>(value) < 0
                                          ? -static_cast<long long>(value)
                                          : static_cast<long long>(value));
  std::string out;
  int count = 0;
  for (auto it = digits.rbegin(); it != digits.rend(); ++it) {
    if (count > 0 && count % 3 == 0) out.insert(out.begin(), ',');
    out.insert(out.begin(), *it);
    ++count;
  }
  if (value < 0) out.insert(out.begin(), '-');
  return out;
}

}  // namespace

Circle::Circle(IntPointPtr center, int radius)
    : center(std::move(center)), radius(checkedRadius(radius)) {}

double Circle::circumference() const { return 2.0 * std::numbers::pi * radius; }

double Circle::area() const { return (std::numbers::pi * radius) * radius; }

bool Circle::isOutside(const Point& point) const {
  FloatPoint fp = point.toFloat();
  return fp.distanceSquare(center->toFloat()) > static_cast<double>(radius) * radius;
}

bool Circle::contains(const FloatPoint& point) const {
  return point.distanceSquare(center->toFloat()) <= static_cast<double>(radius) * radius;
}

bool Circle::containsInside(const Point& point) const {
  FloatPoint fp = point.toFloat();
  return fp.distanceSquare(center->toFloat()) < static_cast<double>(radius) * radius;
}

bool Circle::containsOnBorder(const Point& point) const {
  FloatPoint fp = point.toFloat();
  return fp.distanceSquare(center->toFloat()) == static_cast<double>(radius) * radius;
}

double Circle::distance(const FloatPoint& point) const {
  double d = point.distance(center->toFloat()) - radius;
  return std::max(d, 0.0);
}

IntBoxPtr Circle::boundingBox() const {
  return IntBox::make(center->x - radius, center->y - radius, center->x + radius,
                      center->y + radius);
}

IntOctagonPtr Circle::boundingOctagon() const {
  int leftX = center->x - radius;
  int rightX = center->x + radius;
  int bottomY = center->y - radius;
  int topY = center->y + radius;
  const double sqrt2Minus1 = std::sqrt(2.0) - 1;
  const int ceilCornerValue = javaDoubleToInt(std::ceil(sqrt2Minus1 * radius));
  const int floorCornerValue = javaDoubleToInt(std::floor(sqrt2Minus1 * radius));
  int upperLeftDiagonalX = leftX - (center->y + floorCornerValue);
  int lowerRightDiagonalX = rightX - (center->y - ceilCornerValue);
  int lowerLeftDiagonalX = leftX + (center->y - floorCornerValue);
  int upperRightDiagonalX = rightX + (center->y + ceilCornerValue);
  return IntOctagon::make(leftX, bottomY, rightX, topY, upperLeftDiagonalX, lowerRightDiagonalX,
                          lowerLeftDiagonalX, upperRightDiagonalX);
}

TileShapePtr Circle::boundingTile() const { return boundingOctagon(); }

TileShapePtr Circle::boundingTile(int maxSegmentLength) const {
  if (maxSegmentLength <= 0) return this->boundingOctagon();
  int quadrantDivisionCount = this->radius / maxSegmentLength + 1;
  return boundingTileWithDivisions(quadrantDivisionCount);
}

TileShapePtr Circle::boundingTileWithDivisions(int quadrantDivisionCount) const {
  if (this->radius <= 0 || quadrantDivisionCount <= 2) return this->boundingOctagon();
  const int divisions = quadrantDivisionCount;
  std::vector<LinePtr> tangentLineArr(static_cast<size_t>(divisions) * 4);
  for (int i = 0; i < divisions; i++) {
    VectorPtr borderDelta;
    if (i == 0) {
      borderDelta = IntVector::make(this->radius, 0);
    } else {
      double currentAngle = i * std::numbers::pi / (2.0 * divisions);
      int currentX = javaDoubleToInt(std::ceil(std::cos(currentAngle) * this->radius));
      int currentY = javaDoubleToInt(std::ceil(std::sin(currentAngle) * this->radius));
      borderDelta = IntVector::make(currentX, currentY);
    }
    PointPtr currentA = this->center->translateBy(*borderDelta);
    DirectionPtr currentDirection;
    if (i == 0) {
      currentDirection = Direction::UP();
    } else {
      double currentAngle = i * std::numbers::pi / (2.0 * divisions);
      currentDirection = Direction::getInstanceApprox(currentAngle + std::numbers::pi / 2.0);
    }
    LinePtr currentTangent = Line::make(currentA, *currentDirection);
    tangentLineArr[static_cast<size_t>(divisions + i)] = currentTangent;
    tangentLineArr[static_cast<size_t>(2 * divisions + i)] =
        currentTangent->turn90Degree(1, *this->center);
    tangentLineArr[static_cast<size_t>(3 * divisions + i)] =
        currentTangent->turn90Degree(2, *this->center);
    tangentLineArr[static_cast<size_t>(i)] = currentTangent->turn90Degree(3, *this->center);
  }
  return TileShape::getInstance(tangentLineArr);
}

bool Circle::isContainedIn(const IntBox& box) const {
  if (box.ll->x > center->x - radius) return false;
  if (box.ll->y > center->y - radius) return false;
  if (box.ur->x < center->x + radius) return false;
  return box.ur->y >= center->y + radius;
}

CirclePtr Circle::turn90Degree(int factor, const IntPoint& pole) const {
  IntPointPtr newCenter = as<IntPoint>(center->turn90Degree(factor, pole));
  return Circle::make(newCenter, radius);
}

CirclePtr Circle::rotateApprox(double angle, const FloatPoint& pole) const {
  IntPointPtr newCenter = center->toFloat().rotate(angle, pole).round();
  return Circle::make(newCenter, radius);
}

CirclePtr Circle::mirrorVertical(const IntPoint& pole) const {
  IntPointPtr newCenter = as<IntPoint>(center->mirrorVertical(pole));
  return Circle::make(newCenter, radius);
}

CirclePtr Circle::mirrorHorizontal(const IntPoint& pole) const {
  IntPointPtr newCenter = as<IntPoint>(center->mirrorHorizontal(pole));
  return Circle::make(newCenter, radius);
}

RegularTileShapePtr Circle::boundingShapeImpl(const ShapeBoundingDirections& dirs) const {
  return dirs.bounds(*this);
}

CirclePtr Circle::offset(double offset) const {
  double newRadius = this->radius + offset;
  int r = static_cast<int32_t>(javaRound(newRadius));
  return Circle::make(this->center, r);
}

CirclePtr Circle::shrink(double offset) const {
  double newRadius = this->radius - offset;
  int r = std::max(static_cast<int32_t>(javaRound(newRadius)), 1);
  return Circle::make(this->center, r);
}

CirclePtr Circle::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) return selfCircle();
  IntPointPtr newCenter = center->translateBy(*vector.toIntegerExact())->toIntegerExact();
  return Circle::make(newCenter, radius);
}

FloatPoint Circle::nearestPointApprox(const FloatPoint& point) const {
  FRLogger::warn("Circle.nearest_point_approx not yet implemented");
  throw std::logic_error("Circle.nearestPointApprox not implemented");
}

double Circle::borderDistance(const FloatPoint& point) const {
  double d = point.distance(center->toFloat()) - radius;
  return std::fabs(d);
}

CirclePtr Circle::enlarge(double offset) const {
  if (offset == 0) return selfCircle();
  int newRadius = radius + static_cast<int32_t>(javaRound(offset));
  return Circle::make(center, newRadius);
}

bool Circle::intersects(const Shape& other) const { return other.intersects(*this); }

bool Circle::intersects(const Circle& other) const {
  double radiusSumSquare = radius + other.radius;
  radiusSumSquare *= radiusSumSquare;
  return center->distanceSquare(*other.center) <= radiusSumSquare;
}

bool Circle::intersects(const IntBox& box) const {
  return box.distance(center->toFloat()) <= radius;
}

bool Circle::intersects(const IntOctagon& oct) const {
  return oct.distance(center->toFloat()) <= radius;
}

bool Circle::intersects(const Simplex& simplex) const {
  return simplex.distance(center->toFloat()) <= radius;
}

std::vector<PolylinePtr> Circle::cutout(const Polyline& polyline) const {
  FRLogger::warn("Circle.cutout not yet implemented");
  return {};
}

std::vector<TileShapePtr> Circle::splitToConvex() const {
  if (this->radius >= 16) return {this->boundingTileWithDivisions(16)};
  return {this->boundingOctagon()};
}

std::string Circle::toString() const {
  std::string result = "Circle: ";
  if (!center->equals(*Point::ZERO())) {
    result += "center " + center->toString();
  }
  result += "radius " + formatGrouped(radius);
  return result;
}

}  // namespace freerouting::geometry::planar
