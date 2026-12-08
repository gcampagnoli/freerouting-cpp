#pragma once
// Port of app.freerouting.geometry.planar.Line

#include "freerouting/datastructures/OnceFlag.hpp"
#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/geometry/planar/Side.hpp"

#include <memory>
#include <mutex>

namespace freerouting::geometry::planar {

/// An infinite directed line defined by two integer points. A shape is on the left side of a
/// line if it lies on the left looking from a to b.
///
/// The Java constructor always converts the defining points to integer points
/// (integerSupport), so a and b are IntPointPtr here; Java casts `(IntPoint) line.a` become
/// plain member accesses.
class Line : public std::enable_shared_from_this<Line> {
 public:
  const IntPointPtr a;
  const IntPointPtr b;

  /// Throws std::invalid_argument if the points are infinite, equal or have no integer support.
  Line(const Point& a, const Point& b);
  Line(const PointPtr& a, const PointPtr& b);
  Line(int ax, int ay, int bx, int by);
  /// Line through a in direction dir.
  Line(const PointPtr& a, const Direction& dir);

  static LinePtr make(const PointPtr& a, const PointPtr& b) {
    return std::make_shared<const Line>(a, b);
  }
  static LinePtr make(int ax, int ay, int bx, int by) {
    return std::make_shared<const Line>(ax, ay, bx, by);
  }
  static LinePtr make(const PointPtr& a, const Direction& dir) {
    return std::make_shared<const Line>(a, dir);
  }

  /// Line perpendicular to this line through point; nullptr if no integer cap exists.
  LinePtr capAt(const PointPtr& point) const;

  static LinePtr getInstance(const PointPtr& a, const Direction& dir);

  int getId() const;

  /// Java equals(Object): same line with the same orientation.
  bool equals(const Line& other) const;

  /// Faster equals for lines known to consist of IntPoints.
  bool fastEquals(const Line& other) const;

  /// Direction of this line (cached).
  DirectionPtr direction() const;

  /// Side of point relative to this line.
  Side sideOf(const Point& point) const;
  Side sideOf(const FloatPoint& point, double tolerance) const;
  Side sideOf(const FloatPoint& point) const { return sideOf(point, 0); }

  /// Side of the intersection of p1 and p2 relative to this line.
  Side sideOfIntersection(const Line& p1, const Line& p2) const;

  bool isOnTheLeft(const TileShape& tile) const;
  bool isOnTheRight(const TileShape& tile) const;

  double signedDistance(const FloatPoint& point) const;

  bool overlaps(const Line& other) const;

  LinePtr opposite() const;

  /// Exact intersection with other. Lines must not be parallel.
  PointPtr intersection(const Line& other) const;

  /// Approximate intersection; (INT_MAX, INT_MAX) if parallel.
  FloatPoint intersectionApprox(const Line& other) const;

  PointPtr perpendicularProjection(const Point& point) const;

  /// Parallel line at distance dist (positive: to the right).
  LinePtr translate(double dist) const;

  LinePtr translateBy(const Vector& vector) const;

  bool isOrthogonal() const;
  bool isDiagonal() const;
  bool isMultipleOf45Degree() const;
  bool isParallel(const Line& other) const;
  bool isPerpendicular(const Line& other) const;
  bool isEqualOrOpposite(const Line& other) const;
  double cosAngle(const Line& other) const;

  /// Comparable<Line>: compares the directions.
  int compareTo(const Line& other) const;

  double functionValueApprox(double x) const;
  double functionInYValueApprox(double y) const;

  /// Perpendicular direction from fromPoint to this line; nullptr if fromPoint is on the line.
  DirectionPtr perpendicularDirection(const Point& fromPoint) const;

  LinePtr turn90Degree(int factor, const IntPoint& pole) const;
  LinePtr mirrorVertical(const IntPoint& pole) const;
  LinePtr mirrorHorizontal(const IntPoint& pole) const;

  float length() const;

  LinePtr self() const { return shared_from_this(); }

 private:
  struct Support {
    IntPointPtr a;
    IntPointPtr b;
    DirectionPtr dir;
  };
  explicit Line(Support s);
  // Direction cache: preset by some constructors, otherwise filled once (thread-safely) by
  // direction().
  mutable datastructures::OnceFlag dirOnce_;
  mutable DirectionPtr dir_;
};

inline bool equals(const LinePtr& a, const LinePtr& b) {
  if (a == b) return true;
  if (!a || !b) return false;
  return a->equals(*b);
}

}  // namespace freerouting::geometry::planar
