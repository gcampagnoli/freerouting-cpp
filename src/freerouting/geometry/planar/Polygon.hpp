#pragma once
// Port of app.freerouting.geometry.planar.Polygon

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <vector>

namespace freerouting::geometry::planar {

/// Polygon plane shape; duplicate and collinear corners are removed on construction.
class Polygon {
 public:
  explicit Polygon(const std::vector<PointPtr>& points);

  /// Removes spike corners (where the border turns back on itself); returns corners unchanged
  /// when nothing was removed. A closing duplicate of the first corner is preserved.
  static std::vector<PointPtr> withoutSpikes(const std::vector<PointPtr>& corners);

  std::vector<PointPtr> cornerArray() const { return corners_; }

  /// Polygon with the corners in reverse order.
  Polygon revertCorners() const;

  /// Winding number of the closed polygon (1 for counterclockwise, -1 for clockwise).
  int windingNumberAfterClosing() const;

 private:
  std::vector<PointPtr> corners_;
};

}  // namespace freerouting::geometry::planar
