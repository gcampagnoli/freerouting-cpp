#pragma once
// Port of app.freerouting.geometry.planar.RationalPoint

#include "freerouting/geometry/planar/Point.hpp"

namespace freerouting::geometry::planar {

/// Point in the projective plane (x, y, z) with infinite precision integers; the affine point is
/// (x/z, y/z). Points with z = 0 lie on the line at infinity.
class RationalPoint final : public Point {
 public:
  const BigInt x;
  const BigInt y;
  const BigInt z;

  /// Throws std::invalid_argument if z < 0.
  RationalPoint(BigInt x, BigInt y, BigInt z);

  /// Creates a RationalPoint from an IntPoint.
  explicit RationalPoint(const IntPoint& point);

  FloatPoint toFloat() const override;
  int getId() const override;
  bool equals(const Point& other) const override;
  int hashCode() const override;
  bool isInfinite() const override { return z.sign() == 0; }
  IntBoxPtr surroundingBox() const override;
  IntOctagonPtr surroundingOctagon() const override;
  bool isContainedIn(const IntBox& box) const override;

  PointPtr translateBy(const Vector& vector) const override;
  PointPtr translateBy(const IntVector& vector) const override;
  PointPtr translateBy(const RationalVector& vector) const override;

  VectorPtr differenceBy(const Point& other) const override;
  VectorPtr differenceBy(const IntPoint& other) const override;
  VectorPtr differenceBy(const RationalPoint& other) const override;

  Side sideOf(const Point& p1, const Point& p2) const override;
  Side sideOf(const Line& line) const override;

  PointPtr perpendicularProjection(const Line& line) const override;

  int compareX(const Point& other) const override;
  int compareX(const RationalPoint& other) const override;
  int compareX(const IntPoint& other) const override;
  int compareY(const Point& other) const override;
  int compareY(const RationalPoint& other) const override;
  int compareY(const IntPoint& other) const override;

  std::string toString() const override;

 private:
  int floorCoordinate(const BigInt& numerator) const;
  int ceilCoordinate(const BigInt& numerator) const;
  static int boundedInteger(const BigInt& value);
};

}  // namespace freerouting::geometry::planar
