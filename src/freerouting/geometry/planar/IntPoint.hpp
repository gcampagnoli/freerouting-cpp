#pragma once
// Port of app.freerouting.geometry.planar.IntPoint

#include "freerouting/geometry/planar/Point.hpp"

#include <cstdint>

namespace freerouting::geometry::planar {

/// Implementation of the abstract class Point as a tuple of integers.
class IntPoint final : public Point {
 public:
  /// The x coordinate of this point.
  const int x;
  /// The y coordinate of this point.
  const int y;

  /// Creates an IntPoint from two integer coordinates.
  IntPoint(int x, int y);

  static IntPointPtr make(int x, int y) { return std::make_shared<const IntPoint>(x, y); }

  IntPointPtr selfInt() const { return std::static_pointer_cast<const IntPoint>(shared_from_this()); }

  bool equals(const Point& other) const override;
  int hashCode() const override { return 31 * x + y; }

  bool isInfinite() const override { return false; }
  IntBoxPtr surroundingBox() const override;
  IntOctagonPtr surroundingOctagon() const override;
  bool isContainedIn(const IntBox& box) const override;

  PointPtr translateBy(const Vector& vector) const override;
  PointPtr translateBy(const IntVector& vector) const override;
  PointPtr translateBy(const RationalVector& vector) const override;

  VectorPtr differenceBy(const Point& other) const override;
  VectorPtr differenceBy(const RationalPoint& other) const override;
  VectorPtr differenceBy(const IntPoint& other) const override;
  /// Typed variant of differenceBy(IntPoint) (Java returns IntVector).
  IntVectorPtr differenceByInt(const IntPoint& other) const;

  using Point::sideOf;
  Side sideOf(const Line& line) const override;

  FloatPoint toFloat() const override;
  int getId() const override { return 31 * x + y; }

  /// Returns the determinant of the vectors (x, y) and (other.x, other.y).
  int64_t determinant(const IntPoint& other) const {
    return static_cast<int64_t>(x) * other.y - static_cast<int64_t>(y) * other.x;
  }

  PointPtr perpendicularProjection(const Line& line) const override;

  /// Signed area of the parallelogram spanned by p2 - p1 and this - p1.
  double signedArea(const IntPoint& p1, const IntPoint& p2) const;

  /// Square of the distance between this point and toPoint.
  double distanceSquare(const IntPoint& toPoint) const {
    double dx = static_cast<double>(toPoint.x) - x;
    double dy = static_cast<double>(toPoint.y) - y;
    return dx * dx + dy * dy;
  }

  double distance(const IntPoint& toPoint) const;

  /// Nearest point on the horizontal or vertical line through other.
  IntPointPtr orthogonalProjection(const IntPoint& other) const;

  /// Nearest point on an orthogonal or diagonal line through other.
  IntPointPtr fortyfiveDegreeProjection(const IntPoint& other) const;

  /// Corner point p with 45-degree segments; nullptr if already a multiple of 45 degree.
  IntPointPtr fortyfiveDegreeCorner(const IntPoint& toPoint, bool leftTurn) const;

  /// Corner point p with orthogonal segments; nullptr if already orthogonal.
  IntPointPtr ninetyDegreeCorner(const IntPoint& toPoint, bool leftTurn) const;

  int compareX(const Point& other) const override;
  int compareX(const IntPoint& other) const override;
  int compareX(const RationalPoint& other) const override;
  int compareY(const Point& other) const override;
  int compareY(const IntPoint& other) const override;
  int compareY(const RationalPoint& other) const override;

  std::string toString() const override;
};

}  // namespace freerouting::geometry::planar
