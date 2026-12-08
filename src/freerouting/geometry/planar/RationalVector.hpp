#pragma once
// Port of app.freerouting.geometry.planar.RationalVector

#include "freerouting/geometry/planar/Vector.hpp"

namespace freerouting::geometry::planar {

/// Analog of RationalPoint, implementing the functionality of a Vector.
class RationalVector final : public Vector {
 public:
  const BigInt x;
  const BigInt y;
  const BigInt z;

  /// The vector (x / z, y / z); the sign is normalised so that z >= 0.
  RationalVector(const BigInt& x, const BigInt& y, const BigInt& z);

  /// Creates a RationalVector from an IntVector.
  explicit RationalVector(const IntVector& vector);

  bool isZero() const override { return x.sign() == 0 && y.sign() == 0; }
  bool equals(const Vector& other) const override;
  VectorPtr negate() const override;

  VectorPtr add(const Vector& other) const override;
  VectorPtr add(const IntVector& other) const override;
  VectorPtr add(const RationalVector& other) const override;

  Side sideOf(const Vector& other) const override;
  Side sideOf(const IntVector& other) const override;
  Side sideOf(const RationalVector& other) const override;

  bool isOrthogonal() const override { return x.sign() == 0 || y.sign() == 0; }
  bool isDiagonal() const override { return abs(x) == abs(y); }

  Signum projection(const Vector& other) const override;
  Signum projection(const IntVector& other) const override;
  Signum projection(const RationalVector& other) const override;

  double scalarProduct(const Vector& other) const override;
  double scalarProduct(const IntVector& other) const override;
  double scalarProduct(const RationalVector& other) const override;

  FloatPoint toFloat() const override;
  VectorPtr changeLengthApprox(double length) const override;
  VectorPtr turn90Degree(int factor) const override;
  VectorPtr mirrorAtYAxis() const override;
  VectorPtr mirrorAtXAxis() const override;
  DirectionPtr toNormalizedDirection() const override;
  PointPtr addTo(const IntPoint& point) const override;
  PointPtr addTo(const RationalPoint& point) const override;

  std::string toString() const override;
};

}  // namespace freerouting::geometry::planar
