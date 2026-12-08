#pragma once
// Port of app.freerouting.geometry.planar.PlacementTransform

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

namespace freerouting::geometry::planar {

/// Transformation of component-relative coordinates to board coordinates: optional mirroring,
/// rotation in degrees and translation to the placement location.
class PlacementTransform {
 public:
  PlacementTransform(FloatPoint location, double rotation, bool mirrored, bool rotateFirst)
      : location_(location), rotation_(rotation), mirrored_(mirrored), rotateFirst_(rotateFirst) {}

  /// Mirrors and rotates point (no translation).
  FloatPoint direction(const FloatPoint& point) const;
  /// Mirrors, rotates and translates point.
  FloatPoint point(const FloatPoint& point) const;

  /// Rotates point around the origin by degrees (exact for multiples of 90).
  static FloatPoint rotate(const FloatPoint& point, double degrees);

  /// Places a pad shape rotated by pinRotation at offset.
  ShapePtr shape(const ShapePtr& shape, const FloatPoint& offset, double pinRotation) const;

  FloatPoint padPoint(const FloatPoint& point, const FloatPoint& offset, double pinRotation) const;

  AreaPtr area(const Area& area) const;

 private:
  FloatPoint location_;
  double rotation_;
  bool mirrored_;
  bool rotateFirst_;
};

}  // namespace freerouting::geometry::planar
