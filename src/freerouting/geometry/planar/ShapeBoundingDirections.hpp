#pragma once
// Port of app.freerouting.geometry.planar.ShapeBoundingDirections,
// OrthogonalBoundingDirections and FortyfiveDegreeBoundingDirections.

#include "freerouting/geometry/planar/PlanarFwd.hpp"

namespace freerouting::geometry::planar {

/// Describes the directions of the bounding shapes (boxes: 4 directions, octagons: 8).
class ShapeBoundingDirections {
 public:
  virtual ~ShapeBoundingDirections() = default;

  /// Number of directions.
  virtual int count() const = 0;

  virtual RegularTileShapePtr bounds(const ConvexShape& shape) const = 0;
  virtual RegularTileShapePtr bounds(const IntBox& box) const = 0;
  virtual RegularTileShapePtr bounds(const IntOctagon& oct) const = 0;
  virtual RegularTileShapePtr bounds(const Simplex& simplex) const = 0;
  virtual RegularTileShapePtr bounds(const Circle& circle) const = 0;
  virtual RegularTileShapePtr bounds(const PolygonShape& polygon) const = 0;
};

/// Bounding directions of IntBoxes.
class OrthogonalBoundingDirections final : public ShapeBoundingDirections {
 public:
  static const OrthogonalBoundingDirections& INSTANCE();

  int count() const override { return 4; }
  RegularTileShapePtr bounds(const ConvexShape& shape) const override;
  RegularTileShapePtr bounds(const IntBox& box) const override;
  RegularTileShapePtr bounds(const IntOctagon& oct) const override;
  RegularTileShapePtr bounds(const Simplex& simplex) const override;
  RegularTileShapePtr bounds(const Circle& circle) const override;
  RegularTileShapePtr bounds(const PolygonShape& polygon) const override;

 private:
  OrthogonalBoundingDirections() = default;
};

/// Bounding directions of IntOctagons.
class FortyfiveDegreeBoundingDirections final : public ShapeBoundingDirections {
 public:
  static const FortyfiveDegreeBoundingDirections& INSTANCE();

  int count() const override { return 8; }
  RegularTileShapePtr bounds(const ConvexShape& shape) const override;
  RegularTileShapePtr bounds(const IntBox& box) const override;
  RegularTileShapePtr bounds(const IntOctagon& oct) const override;
  RegularTileShapePtr bounds(const Simplex& simplex) const override;
  RegularTileShapePtr bounds(const Circle& circle) const override;
  RegularTileShapePtr bounds(const PolygonShape& polygon) const override;

 private:
  FortyfiveDegreeBoundingDirections() = default;
};

/// Port of the Java enum FortyfiveDegreeDirection (same ordinal order).
enum class FortyfiveDegreeDirection { RIGHT, RIGHT45, UP, UP45, LEFT, LEFT45, DOWN, DOWN45 };

/// FortyfiveDegreeDirection.getDirection()
const IntDirectionPtr& getDirection(FortyfiveDegreeDirection dir);

}  // namespace freerouting::geometry::planar
