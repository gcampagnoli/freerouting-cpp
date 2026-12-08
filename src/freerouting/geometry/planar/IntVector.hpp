#pragma once
// Port of app.freerouting.geometry.planar.IntVector

#include "freerouting/geometry/planar/Vector.hpp"

#include <cstdint>

namespace freerouting::geometry::planar {

/// Implementation of Vector via a tuple of integers.
class IntVector final : public Vector {
 public:
  const int x;
  const int y;

  /// Range check omitted for performance reasons (as in Java).
  IntVector(int x, int y) : x(x), y(y) {}

  static IntVectorPtr make(int x, int y) { return std::make_shared<const IntVector>(x, y); }

  bool equals(const Vector& other) const override;
  bool isZero() const override { return x == 0 && y == 0; }
  VectorPtr negate() const override;
  bool isOrthogonal() const override { return x == 0 || y == 0; }
  bool isDiagonal() const override { return javaAbs(x) == javaAbs(y); }

  /// Determinant of the matrix consisting of this Vector and other.
  int64_t determinant(const IntVector& other) const {
    return static_cast<int64_t>(x) * other.y - static_cast<int64_t>(y) * other.x;
  }

  VectorPtr turn90Degree(int factor) const override;
  VectorPtr mirrorAtYAxis() const override;
  VectorPtr mirrorAtXAxis() const override;

  VectorPtr add(const Vector& other) const override;
  VectorPtr add(const IntVector& other) const override;
  VectorPtr add(const RationalVector& other) const override;

  PointPtr addTo(const IntPoint& point) const override;
  PointPtr addTo(const RationalPoint& point) const override;

  Side sideOf(const Vector& other) const override;
  Side sideOf(const IntVector& other) const override;
  Side sideOf(const RationalVector& other) const override;

  Signum projection(const Vector& other) const override;
  Signum projection(const IntVector& other) const override;
  Signum projection(const RationalVector& other) const override;

  double scalarProduct(const Vector& other) const override;
  double scalarProduct(const IntVector& other) const override;
  double scalarProduct(const RationalVector& other) const override;

  FloatPoint toFloat() const override;
  VectorPtr changeLengthApprox(double length) const override;
  DirectionPtr toNormalizedDirection() const override;

  std::string toString() const override;
};

}  // namespace freerouting::geometry::planar
