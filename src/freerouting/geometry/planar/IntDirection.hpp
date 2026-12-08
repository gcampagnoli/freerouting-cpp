#pragma once
// Port of app.freerouting.geometry.planar.IntDirection

#include "freerouting/geometry/planar/Direction.hpp"

namespace freerouting::geometry::planar {

/// Implements Direction as an equivalence class of IntVectors.
class IntDirection final : public Direction {
 public:
  const int x;
  const int y;

  IntDirection(int x, int y) : x(x), y(y) {}
  explicit IntDirection(const IntVector& vector);

  static IntDirectionPtr make(int x, int y) { return std::make_shared<const IntDirection>(x, y); }

  bool isOrthogonal() const override { return x == 0 || y == 0; }
  bool isDiagonal() const override;
  VectorPtr getVector() const override;

  int compareTo(const Direction& other) const override;
  int compareTo(const IntDirection& other) const override;
  int compareTo(const BigIntDirection& other) const override;

  DirectionPtr opposite() const override;
  DirectionPtr turn45Degree(int factor) const override;

  double determinant(const IntDirection& other) const {
    return static_cast<double>(x) * other.y - static_cast<double>(y) * other.x;
  }
};

}  // namespace freerouting::geometry::planar
