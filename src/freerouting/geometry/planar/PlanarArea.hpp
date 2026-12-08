#pragma once
// Port of app.freerouting.geometry.planar.PlanarArea
//
// The Java class wraps a JTS Geometry. This port uses a Boost.Geometry multi_polygon of double
// points (clockwise outer rings, counterclockwise holes, closed rings: the same orientation JTS
// overlay operations produce). Results are deterministic but the vertex order of boolean
// operations is not guaranteed to be identical to JTS.

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <boost/geometry/geometries/multi_polygon.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

#include <array>
#include <memory>
#include <vector>

namespace freerouting::geometry::planar {

/// Immutable planar area with boolean operations (union, difference, intersection).
class PlanarArea {
 public:
  using BgPoint = boost::geometry::model::d2::point_xy<double>;
  using BgPolygon = boost::geometry::model::polygon<BgPoint>;
  using BgMultiPolygon = boost::geometry::model::multi_polygon<BgPolygon>;

  /// Contour of one island: outer ring and hole rings (closed: first point == last point).
  struct Contour {
    std::vector<FloatPoint> outer;
    std::vector<std::vector<FloatPoint>> holes;
  };

  explicit PlanarArea(BgMultiPolygon geometry);

  static const PlanarArea& empty();
  static PlanarArea fromBox(const IntBox* box);
  static PlanarArea fromBox(const IntBox& box) { return fromBox(&box); }
  static PlanarArea fromCircle(const Circle* circle, int numPoints);
  static PlanarArea fromPolylineShape(const PolylineShape* poly);
  static PlanarArea fromShape(const Shape* shape);
  static PlanarArea fromArea(const Area* area);

  /// Rectangle of the given width and length rotated by angleRadians around (centerX, centerY).
  static PlanarArea createRotatedSpoke(double centerX, double centerY, double spokeWidth,
                                       double length, double angleRadians);

  bool isEmpty() const;

  PlanarArea difference(const PlanarArea& other) const;
  PlanarArea unionWith(const PlanarArea& other) const;
  PlanarArea intersection(const PlanarArea& other) const;

  static PlanarArea unionAll(const std::vector<PlanarArea>& areas);
  PlanarArea subtractAll(const std::vector<PlanarArea>& cutouts) const;

  /// The connected polygons of this area.
  std::vector<PlanarArea> decomposeIntoIslands() const;

  /// True if (x, y) lies in the interior of this area.
  bool contains(double x, double y) const;

  double getArea() const;
  /// Centre of the bounding envelope.
  std::array<double, 2> getCenter() const;
  /// {minX, minY, width, height} of the bounding envelope.
  std::array<double, 4> getBoundingBox() const;

  std::vector<Contour> toContours() const;

  const BgMultiPolygon& geometry() const { return *geometry_; }

 private:
  std::shared_ptr<const BgMultiPolygon> geometry_;
};

/// Port of app.freerouting.geometry.planar.PlanarAreas
namespace planar_areas {
inline PlanarArea unionAll(const std::vector<PlanarArea>& areas) {
  return PlanarArea::unionAll(areas);
}
inline PlanarArea subtractAll(const PlanarArea* target, const std::vector<PlanarArea>& cutouts) {
  if (target == nullptr) return PlanarArea::empty();
  return target->subtractAll(cutouts);
}
}  // namespace planar_areas

}  // namespace freerouting::geometry::planar
