#pragma once
// Port of app.freerouting.geometry.planar.RegularTileShape
// Note: Java `union` is a C++ keyword, so it is named `unionWith` here.

#include "freerouting/geometry/planar/TileShape.hpp"

namespace freerouting::geometry::planar {

/// TileShapes whose border lines have fixed directions (IntBox, IntOctagon).
class RegularTileShape : public TileShape {
 public:
  /// Compares the edge edgeIndex of this shape with the same edge of other.
  virtual Side compare(const RegularTileShape& other, int edgeIndex) const = 0;
  virtual Side compare(const IntBox& other, int edgeIndex) const = 0;
  virtual Side compare(const IntOctagon& other, int edgeIndex) const = 0;

  /// Smallest RegularTileShape containing this shape and other.
  RegularTileShapePtr unionWith(const RegularTileShape& other) const { return unionImpl(other); }
  RegularTileShapePtr unionWith(const IntBox& other) const { return unionImpl(other); }
  RegularTileShapePtr unionWith(const IntOctagon& other) const { return unionImpl(other); }
  virtual RegularTileShapePtr unionImpl(const RegularTileShape& other) const = 0;
  virtual RegularTileShapePtr unionImpl(const IntBox& other) const = 0;
  virtual RegularTileShapePtr unionImpl(const IntOctagon& other) const = 0;

  using TileShape::contains;
  /// True if other is contained in this shape.
  virtual bool contains(const RegularTileShape& other) const = 0;

  using TileShape::isContainedIn;
  virtual bool isContainedIn(const IntOctagon& other) const = 0;
};

}  // namespace freerouting::geometry::planar
