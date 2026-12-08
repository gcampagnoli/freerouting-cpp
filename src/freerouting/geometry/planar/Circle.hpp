#pragma once
// Port of app.freerouting.geometry.planar.Circle

#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"

#include <string>
#include <vector>

namespace freerouting::geometry::planar {

/// Circle with integer center and radius.
class Circle final : public virtual ConvexShape {
 public:
  const IntPointPtr center;
  const int radius;

  Circle(IntPointPtr center, int radius);
  static CirclePtr make(IntPointPtr center, int radius) {
    return std::make_shared<const Circle>(std::move(center), radius);
  }

  CirclePtr selfCircle() const { return as<Circle>(selfArea()); }

  bool isEmpty() const override { return false; }
  bool isBounded() const override { return true; }
  int dimension() const override { return radius == 0 ? 0 : 2; }
  double circumference() const override;
  double area() const override;
  FloatPoint centreOfGravity() const override { return center->toFloat(); }

  bool isOutside(const Point& point) const override;
  bool contains(const Point& point) const override { return !isOutside(point); }
  bool contains(const FloatPoint& point) const override;
  bool containsInside(const Point& point) const override;
  bool containsOnBorder(const Point& point) const override;

  double distance(const FloatPoint& point) const override;
  double smallestRadius() const override { return radius; }

  IntBoxPtr boundingBox() const override;
  IntOctagonPtr boundingOctagon() const override;
  TileShapePtr boundingTile() const override;
  /// Bounding tile whose border segments are at most maxSegmentLength long.
  TileShapePtr boundingTile(int maxSegmentLength) const;
  TileShapePtr boundingTileWithDivisions(int quadrantDivisionCount) const;

  bool isContainedIn(const IntBox& box) const override;

  CirclePtr turn90Degree(int factor, const IntPoint& pole) const;
  AreaPtr turn90DegreeImpl(int factor, const IntPoint& pole) const override {
    return turn90Degree(factor, pole);
  }
  CirclePtr rotateApprox(double angle, const FloatPoint& pole) const;
  AreaPtr rotateApproxImpl(double angle, const FloatPoint& pole) const override {
    return rotateApprox(angle, pole);
  }
  CirclePtr mirrorVertical(const IntPoint& pole) const;
  AreaPtr mirrorVerticalImpl(const IntPoint& pole) const override { return mirrorVertical(pole); }
  CirclePtr mirrorHorizontal(const IntPoint& pole) const;
  AreaPtr mirrorHorizontalImpl(const IntPoint& pole) const override {
    return mirrorHorizontal(pole);
  }

  double maxWidth() const override { return 2.0 * radius; }
  double minWidth() const override { return 2.0 * radius; }

  RegularTileShapePtr boundingShapeImpl(const ShapeBoundingDirections& dirs) const override;

  CirclePtr offset(double offset) const;
  ConvexShapePtr offsetImpl(double offset) const override { return this->offset(offset); }
  CirclePtr shrink(double offset) const;
  ConvexShapePtr shrinkImpl(double offset) const override { return shrink(offset); }

  CirclePtr translateBy(const Vector& vector) const;
  AreaPtr translateByImpl(const Vector& vector) const override { return translateBy(vector); }

  /// Not implemented in Java (returns null); throws std::logic_error here.
  FloatPoint nearestPointApprox(const FloatPoint& point) const override;
  double borderDistance(const FloatPoint& point) const override;

  CirclePtr enlarge(double offset) const;
  ShapePtr enlargeImpl(double offset) const override { return enlarge(offset); }

  bool intersects(const Shape& other) const override;
  bool intersects(const Circle& other) const override;
  bool intersects(const IntBox& box) const override;
  bool intersects(const IntOctagon& oct) const override;
  bool intersects(const Simplex& simplex) const override;

  /// Not implemented in Java (returns null); returns an empty vector here.
  std::vector<PolylinePtr> cutout(const Polyline& polyline) const override;
  std::vector<TileShapePtr> splitToConvex() const override;

  ShapePtr getBorderImpl() const override { return selfShape(); }
  std::vector<ShapePtr> getHoles() const override { return {}; }
  std::vector<FloatPoint> cornerApproxArr() const override { return {}; }

  std::string toString() const;
};

}  // namespace freerouting::geometry::planar
