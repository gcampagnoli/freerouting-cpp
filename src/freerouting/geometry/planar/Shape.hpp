#pragma once
// Port of app.freerouting.geometry.planar.Shape (Java interface)

#include "freerouting/geometry/planar/Area.hpp"

#include <vector>

namespace freerouting::geometry::planar {

/// A simply connected area (no holes).
class Shape : public virtual Area {
 public:
  virtual double circumference() const = 0;
  virtual double area() const = 0;
  virtual FloatPoint centreOfGravity() const = 0;

  /// True if point is not contained in the interior or the border.
  virtual bool isOutside(const Point& point) const = 0;
  /// True if point is contained in the interior.
  virtual bool containsInside(const Point& point) const = 0;
  virtual bool containsOnBorder(const Point& point) const = 0;

  /// Distance between point and its nearest point in the shape (0 if inside).
  virtual double distance(const FloatPoint& point) const = 0;

  /// Smallest surrounding convex tile shape.
  virtual TileShapePtr boundingTile() const = 0;

  RegularTileShapePtr boundingShape(const ShapeBoundingDirections& dirs) const {
    return boundingShapeImpl(dirs);
  }
  virtual RegularTileShapePtr boundingShapeImpl(const ShapeBoundingDirections& dirs) const = 0;

  /// Distance between point and the border of the shape.
  virtual double borderDistance(const FloatPoint& point) const = 0;

  /// Radius of the biggest circle contained in the shape (approximately).
  virtual double smallestRadius() const = 0;

  ShapePtr enlarge(double offset) const { return enlargeImpl(offset); }
  virtual ShapePtr enlargeImpl(double offset) const = 0;

  virtual bool intersects(const Shape& other) const = 0;
  virtual bool intersects(const IntBox& other) const = 0;
  virtual bool intersects(const IntOctagon& other) const = 0;
  virtual bool intersects(const Simplex& other) const = 0;
  virtual bool intersects(const Circle& other) const = 0;

  /// Cuts out the parts of polyline inside this shape; returns the remaining pieces.
  virtual std::vector<PolylinePtr> cutout(const Polyline& polyline) const = 0;

  ShapePtr selfShape() const { return std::dynamic_pointer_cast<const Shape>(shared_from_this()); }
};

}  // namespace freerouting::geometry::planar
