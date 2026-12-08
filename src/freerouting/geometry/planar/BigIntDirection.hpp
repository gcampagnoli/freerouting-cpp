#pragma once
// Port of app.freerouting.geometry.planar.BigIntDirection

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/java_compat.hpp"

namespace freerouting::geometry::planar {

/// Implements Direction as a tuple of infinite precision integers.
class BigIntDirection final : public Direction {
 public:
  const BigInt x;
  const BigInt y;

  BigIntDirection(const BigInt& x, const BigInt& y) : x(x), y(y) {}
  explicit BigIntDirection(const IntDirection& dir);

  bool isOrthogonal() const override { return x.sign() == 0 || y.sign() == 0; }
  bool isDiagonal() const override { return abs(x) == abs(y); }
  VectorPtr getVector() const override;
  DirectionPtr turn45Degree(int factor) const override;
  DirectionPtr opposite() const override;

  int compareTo(const Direction& other) const override;
  int compareTo(const IntDirection& other) const override;
  int compareTo(const BigIntDirection& other) const override;
};

}  // namespace freerouting::geometry::planar
