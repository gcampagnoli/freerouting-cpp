#pragma once
// Port of app.freerouting.geometry.planar.ConvexShape (Java interface)

#include "freerouting/geometry/planar/Shape.hpp"

namespace freerouting::geometry::planar {

/// A convex Shape.
class ConvexShape : public virtual Shape {
 public:
  /// Shape enlarged by distance (shrunk if distance < 0).
  ConvexShapePtr offset(double distance) const { return offsetImpl(distance); }
  virtual ConvexShapePtr offsetImpl(double distance) const = 0;

  /// Shape shrunk by offset; never empty if the original shape was not empty.
  ConvexShapePtr shrink(double offset) const { return shrinkImpl(offset); }
  virtual ConvexShapePtr shrinkImpl(double offset) const = 0;

  /// Maximum diameter of the shape.
  virtual double maxWidth() const = 0;

  /// Minimum diameter of the shape.
  virtual double minWidth() const = 0;
};

}  // namespace freerouting::geometry::planar
