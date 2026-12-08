#pragma once
// Port of app.freerouting.geometry.planar.Point

#include "freerouting/datastructures/BigIntAux.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/java_compat.hpp"

#include <memory>
#include <string>

namespace freerouting::geometry::planar {

/// Abstract class describing functionality for Points in the plane.
/// Instances must be created with std::make_shared (methods may return shared_from_this()).
class Point : public std::enable_shared_from_this<Point> {
 public:
  virtual ~Point() = default;

  /// Immutable exact coordinates; affine coordinates are x/z and y/z.
  datastructures::BigIntAux::RationalCoordinates exactCoordinates() const;

  /// Returns the identical integer coordinate, or throws for a fractional/infinite/out-of-range point.
  IntPointPtr toIntegerExact() const;

  /// Standard implementation of the zero point.
  static const IntPointPtr& ZERO();

  /// Creates an IntPoint from x and y; a RationalPoint if x or y is too big.
  static PointPtr getInstance(int x, int y);

  /// Factory method for creating a Point from 3 BigIntegers.
  static PointPtr getInstance(BigInt x, BigInt y, BigInt z);

  /// Returns the translation of this point by vector.
  virtual PointPtr translateBy(const Vector& vector) const = 0;
  virtual PointPtr translateBy(const IntVector& vector) const = 0;
  virtual PointPtr translateBy(const RationalVector& vector) const = 0;

  /// Returns the difference vector of this point and other.
  virtual VectorPtr differenceBy(const Point& other) const = 0;
  virtual VectorPtr differenceBy(const IntPoint& other) const = 0;
  virtual VectorPtr differenceBy(const RationalPoint& other) const = 0;

  /// Approximates the coordinates of this point by float coordinates.
  virtual FloatPoint toFloat() const = 0;

  /// Returns a unique ID for this point for deterministic tie-breaking.
  virtual int getId() const = 0;

  /// Returns true, if this Point is a RationalPoint with denominator z = 0.
  virtual bool isInfinite() const = 0;

  /// Creates the smallest Box with integer coordinates containing this point.
  virtual IntBoxPtr surroundingBox() const = 0;

  /// Creates the smallest Octagon with integer coordinates containing this point.
  virtual IntOctagonPtr surroundingOctagon() const = 0;

  /// Returns true, if this point lies in the interior or on the border of box.
  virtual bool isContainedIn(const IntBox& box) const = 0;

  /// Returns the side of a line on which this point lies.
  virtual Side sideOf(const Line& line) const = 0;

  /// ON_THE_LEFT if this point is left of the line from p1 to p2, etc.
  virtual Side sideOf(const Point& p1, const Point& p2) const;

  /// Returns the nearest point to this point on line.
  virtual PointPtr perpendicularProjection(const Line& line) const = 0;

  /// Perpendicular direction from this point to line; Direction::NULL_DIR() if on the line.
  DirectionPtr perpendicularDirection(const Line& line) const;

  /// 1 if this x is strictly bigger than other's, 0 if equal, -1 otherwise.
  virtual int compareX(const Point& other) const = 0;
  virtual int compareX(const IntPoint& other) const = 0;
  virtual int compareX(const RationalPoint& other) const = 0;

  virtual int compareY(const Point& other) const = 0;
  virtual int compareY(const IntPoint& other) const = 0;
  virtual int compareY(const RationalPoint& other) const = 0;

  /// compareX(other) if not 0, otherwise compareY(other).
  int compareXY(const Point& other) const;

  /// Turns this point by factor times 90 degree around pole.
  PointPtr turn90Degree(int factor, const Point& pole) const;

  /// Mirrors this point at the vertical line through pole.
  PointPtr mirrorVertical(const Point& pole) const;

  /// Mirrors this point at the horizontal line through pole.
  PointPtr mirrorHorizontal(const Point& pole) const;

  /// Java equals(Object)
  virtual bool equals(const Point& other) const = 0;

  /// Java hashCode()
  virtual int hashCode() const = 0;

  virtual std::string toString() const = 0;

  PointPtr self() const { return shared_from_this(); }
};

/// Null-safe equality on pointers (Java: a.equals(b) with a != null).
inline bool equals(const PointPtr& a, const PointPtr& b) {
  if (a == b) return true;
  if (!a || !b) return false;
  return a->equals(*b);
}

}  // namespace freerouting::geometry::planar
