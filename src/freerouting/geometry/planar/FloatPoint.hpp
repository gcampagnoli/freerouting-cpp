#pragma once
// Port of app.freerouting.geometry.planar.FloatPoint
// Value type (two doubles): passed and stored by value. Java `null` returns become std::optional.

#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/geometry/planar/Side.hpp"

#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::geometry::planar {

/// Implementation of points in the plane as a tuple of floating point numbers.
struct FloatPoint {
  double x = 0;
  double y = 0;

  constexpr FloatPoint() = default;
  constexpr FloatPoint(double x, double y) : x(x), y(y) {}
  explicit FloatPoint(const IntPoint& pt);

  static constexpr FloatPoint ZERO() { return FloatPoint(0, 0); }

  /// Smallest IntOctagon containing all points.
  static IntOctagonPtr boundingOctagon(const std::vector<FloatPoint>& points);

  double sizeSquare() const { return x * x + y * y; }
  double size() const { return std::sqrt(sizeSquare()); }

  double distanceSquare(const FloatPoint& other) const {
    double dx = other.x - x;
    double dy = other.y - y;
    return dx * dx + dy * dy;
  }
  double distance(const FloatPoint& other) const { return std::sqrt(distanceSquare(other)); }

  double weightedDistance(const FloatPoint& other, double horizontalWeight,
                          double verticalWeight) const;

  /// Rounds to the nearest IntPoint.
  IntPointPtr round() const;
  IntPointPtr roundToTheRight(const Direction& dir) const;
  IntPointPtr roundToGrid(int horizontalGrid, int verticalGrid) const;
  IntPointPtr roundToTheLeft(const Direction& dir) const;

  FloatPoint add(const FloatPoint& other) const { return {x + other.x, y + other.y}; }
  FloatPoint subtract(const FloatPoint& other) const { return {x - other.x, y - other.y}; }

  /// Approximate perpendicular projection of this point onto line.
  FloatPoint projectionApprox(const Line& line) const;

  /// Scalar product of p1 - this and p2 - this.
  double scalarProduct(const FloatPoint& p1, const FloatPoint& p2) const;

  /// Vector with the same direction and size newSize.
  FloatPoint changeSize(double newSize) const;

  /// Point on the line from this to toPoint at distance newLength from this.
  FloatPoint changeLength(const FloatPoint& toPoint, double newLength) const;

  FloatPoint middlePoint(const FloatPoint& toPoint) const;

  Side sideOf(const FloatPoint& p1, const FloatPoint& p2) const;

  FloatPoint rotate(double angle, const FloatPoint& pole) const;
  FloatPoint turn90Degree(int factor) const;
  FloatPoint turn90Degree(int factor, const FloatPoint& pole) const;

  bool isContainedInBox(const FloatPoint& p1, const FloatPoint& p2, double tolerance) const;

  IntBoxPtr boundingBox() const;

  /// The two tangential points from this point to the circle around toPoint; empty if inside.
  std::vector<FloatPoint> tangentialPoints(const FloatPoint& toPoint, double distance) const;
  std::optional<FloatPoint> leftTangentialPoint(const FloatPoint& toPoint, double distance) const;
  std::optional<FloatPoint> rightTangentialPoint(const FloatPoint& toPoint, double distance) const;

  FloatPoint circleCenter(const FloatPoint& p1, const FloatPoint& p2) const;
  bool insideCircle(const FloatPoint& p1, const FloatPoint& p2, const FloatPoint& p3) const;

  /// Java toString(Locale.ENGLISH): "(x , y)" with at most 4 fraction digits.
  std::string toString() const;
  /// Java toString(locale, fractionDigits, padding) with '.' as decimal separator.
  std::string toString(int fractionDigits, int padding) const;

  bool operator==(const FloatPoint& o) const { return x == o.x && y == o.y; }
};

}  // namespace freerouting::geometry::planar
