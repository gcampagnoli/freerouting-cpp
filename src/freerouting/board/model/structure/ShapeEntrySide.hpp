#pragma once
// Port of app.freerouting.board.model.structure.ShapeEntrySide
//
// A small value type. Java passes it by (nullable) reference; the port uses values, and
// `const ShapeEntrySide*` where Java allows null.

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <optional>

namespace freerouting::geometry::planar {
class LineSegment;
}

namespace freerouting::board::model::structure {

/// The side of a tile shape where a trace enters it, used when shoving.
class ShapeEntrySide {
 public:
  /// Java NOT_CALCULATED: no = -1, no border intersection.
  static ShapeEntrySide notCalculated() { return ShapeEntrySide(-1, std::nullopt); }

  /// Side where polyline (up to line no) enters shape.
  ShapeEntrySide(const geometry::planar::Polyline& polyline, int no,
                 const geometry::planar::TileShape& shape);
  /// Side of shape nearest to fromPoint.
  ShapeEntrySide(const geometry::planar::Point& fromPoint, const geometry::planar::TileShape& shape);
  /// Side used to shove shape to the left or right of lineSegment.
  ShapeEntrySide(const geometry::planar::LineSegment& lineSegment,
                 const geometry::planar::TileShape& shape, bool shoveToTheLeft);
  ShapeEntrySide(int no, std::optional<geometry::planar::FloatPoint> borderIntersection)
      : no(no), borderIntersection(borderIntersection) {}

  int no;
  /// Java nullable FloatPoint.
  std::optional<geometry::planar::FloatPoint> borderIntersection;
};

}  // namespace freerouting::board::model::structure
