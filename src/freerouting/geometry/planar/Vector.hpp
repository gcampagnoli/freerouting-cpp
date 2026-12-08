#pragma once
// Port of app.freerouting.geometry.planar.Vector

#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/java_compat.hpp"

#include <memory>
#include <string>

namespace freerouting::geometry::planar {

using datastructures::Signum;

/// Abstract class describing functionality of Vectors (used to translate Points).
/// Instances must be created with std::make_shared.
class Vector : public std::enable_shared_from_this<Vector> {
 public:
  virtual ~Vector() = default;

  /// Returns the identical bounded integer displacement without rounding fractional vectors.
  IntVectorPtr toIntegerExact() const;

  /// Standard implementation of the zero vector.
  static const IntVectorPtr& ZERO();

  /// Creates a Vector (x, y); a RationalVector if a coordinate is too big.
  static VectorPtr getInstance(int x, int y);

  /// Creates the Vector (x / z, y / z).
  static VectorPtr getInstance(BigInt x, BigInt y, BigInt z);

  virtual bool isZero() const = 0;
  virtual VectorPtr negate() const = 0;

  virtual VectorPtr add(const Vector& other) const = 0;
  virtual VectorPtr add(const IntVector& other) const = 0;
  virtual VectorPtr add(const RationalVector& other) const = 0;

  /// Side of this vector relative to the line from zero to other.
  virtual Side sideOf(const Vector& other) const = 0;
  virtual Side sideOf(const IntVector& other) const = 0;
  virtual Side sideOf(const RationalVector& other) const = 0;

  virtual bool isOrthogonal() const = 0;
  virtual bool isDiagonal() const = 0;
  bool isMultipleOf45Degree() const { return isOrthogonal() || isDiagonal(); }

  /// Sign of the scalar product of this vector and other.
  virtual Signum projection(const Vector& other) const = 0;
  virtual Signum projection(const IntVector& other) const = 0;
  virtual Signum projection(const RationalVector& other) const = 0;

  /// Approximation of the scalar product by a double.
  virtual double scalarProduct(const Vector& other) const = 0;
  virtual double scalarProduct(const IntVector& other) const = 0;
  virtual double scalarProduct(const RationalVector& other) const = 0;

  virtual FloatPoint toFloat() const = 0;
  virtual VectorPtr turn90Degree(int factor) const = 0;
  virtual VectorPtr mirrorAtXAxis() const = 0;
  virtual VectorPtr mirrorAtYAxis() const = 0;

  double lengthApprox() const;
  double cosAngle(const Vector& other) const;
  double angleApprox(const Vector& other) const;
  double angleApprox() const;

  virtual VectorPtr changeLengthApprox(double length) const = 0;
  virtual DirectionPtr toNormalizedDirection() const = 0;
  virtual PointPtr addTo(const IntPoint& point) const = 0;
  virtual PointPtr addTo(const RationalPoint& point) const = 0;

  /// Java equals(Object)
  virtual bool equals(const Vector& other) const = 0;
  virtual std::string toString() const = 0;

  VectorPtr self() const { return shared_from_this(); }
};

}  // namespace freerouting::geometry::planar
