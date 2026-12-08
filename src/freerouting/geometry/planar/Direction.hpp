#pragma once
// Port of app.freerouting.geometry.planar.Direction

#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/geometry/planar/Side.hpp"

#include <memory>
#include <string>

namespace freerouting::geometry::planar {

using datastructures::Signum;

/// A Direction is an equivalence class of vectors pointing into the same direction.
/// Used instead of angles because the arithmetic stays exact.
/// Instances must be created with std::make_shared.
class Direction : public std::enable_shared_from_this<Direction> {
 public:
  virtual ~Direction() = default;

  // Java static constants. NULL is a C macro, so Direction.NULL is NULL_DIR().
  static const IntDirectionPtr& NULL_DIR();
  static const IntDirectionPtr& RIGHT();
  static const IntDirectionPtr& RIGHT45();
  static const IntDirectionPtr& UP();
  static const IntDirectionPtr& UP45();
  static const IntDirectionPtr& LEFT();
  static const IntDirectionPtr& LEFT45();
  static const IntDirectionPtr& DOWN();
  static const IntDirectionPtr& DOWN45();

  /// Creates a Direction from the input Vector.
  static DirectionPtr getInstance(const Vector& vector);

  /// Direction from `from` to `to`; nullptr if they are equal.
  static DirectionPtr getInstance(const Point& from, const Point& to);

  /// Direction whose angle with the x-axis is nearly equal to angle.
  static DirectionPtr getInstanceApprox(double angle);

  virtual VectorPtr getVector() const = 0;
  virtual bool isOrthogonal() const = 0;
  virtual bool isDiagonal() const = 0;
  bool isMultipleOf45Degree() const { return isOrthogonal() || isDiagonal(); }

  /// Turns the direction by factor times 45 degree.
  virtual DirectionPtr turn45Degree(int factor) const = 0;

  /// Returns the opposite direction.
  virtual DirectionPtr opposite() const = 0;

  /// True if this Direction and other point into the same direction (same concrete class).
  bool equals(const Direction& other) const;

  /// Side of this direction's vector relative to the line from zero to other's vector.
  Side sideOf(const Direction& other) const;

  /// Sign of the scalar product of vectors representing this direction and other.
  Signum projection(const Direction& other) const;

  /// Approximation of the direction in the middle of this direction and other.
  DirectionPtr middleApprox(const Direction& other) const;

  /// 1 if the angle between p1 and this is bigger than between p2 and this, 0 if equal, else -1.
  int compareFrom(const Direction& p1, const Direction& p2) const;

  /// Approximation of the signed angle of this direction.
  double angleApprox() const;

  /// Comparable: 1 if this has a strictly bigger angle with the positive x-axis, 0 if equal, else -1.
  virtual int compareTo(const Direction& other) const = 0;
  virtual int compareTo(const IntDirection& other) const = 0;
  virtual int compareTo(const BigIntDirection& other) const = 0;

  std::string toString() const;

  DirectionPtr self() const { return shared_from_this(); }
};

/// Comparator for ordered containers (Java TreeSet<Direction>).
struct DirectionLess {
  bool operator()(const DirectionPtr& a, const DirectionPtr& b) const {
    return a->compareTo(*b) < 0;
  }
};

}  // namespace freerouting::geometry::planar
