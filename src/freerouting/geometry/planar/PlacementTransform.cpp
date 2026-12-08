// Port of app.freerouting.geometry.planar.PlacementTransform
#include "freerouting/FastCast.hpp"
#include "freerouting/geometry/planar/PlacementTransform.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/PolylineArea.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"

#include <cmath>
#include <stdexcept>

namespace freerouting::geometry::planar {

namespace {

// Java Math.toRadians (JDK 9+): angdeg * DEGREES_TO_RADIANS.
constexpr double DEGREES_TO_RADIANS = 0.017453292519943295;

}  // namespace

FloatPoint PlacementTransform::direction(const FloatPoint& point) const {
  FloatPoint result = point;
  if (mirrored_ && !rotateFirst_) result = FloatPoint(-result.x, result.y);
  result = rotate(result, rotation_);
  if (mirrored_ && rotateFirst_) result = FloatPoint(-result.x, result.y);
  return result;
}

FloatPoint PlacementTransform::point(const FloatPoint& point) const {
  FloatPoint offset = direction(point);
  return FloatPoint(location_.x + offset.x, location_.y + offset.y);
}

FloatPoint PlacementTransform::rotate(const FloatPoint& point, double degrees) {
  if (std::fmod(degrees, 90.0) == 0) {
    return point.turn90Degree(javaFloorMod(javaDoubleToInt(degrees / 90), 4), FloatPoint::ZERO());
  }
  return point.rotate(degrees * DEGREES_TO_RADIANS, FloatPoint::ZERO());
}

ShapePtr PlacementTransform::shape(const ShapePtr& shape, const FloatPoint& offset,
                                   double pinRotation) const {
  if (shape->isEmpty()) return shape;
  if (auto circle = dynamic_cast<const Circle*>(shape.get())) {
    return Circle::make(padPoint(circle->center->toFloat(), offset, pinRotation).round(),
                        circle->radius);
  }
  std::vector<FloatPoint> corners = shape->cornerApproxArr();
  const size_t n = corners.size();
  std::vector<PointPtr> placed(n);
  for (size_t i = 0; i < n; i++) {
    placed[mirrored_ ? n - 1 - i : i] = padPoint(corners[i], offset, pinRotation).round();
  }
  if (fastCast<const TileShape>(shape.get())) {
    // Java Arrays.stream(placed).distinct(): first occurrences, by Point.equals.
    std::vector<PointPtr> unique;
    for (const auto& p : placed) {
      bool seen = false;
      for (const auto& u : unique) {
        if (u->equals(*p)) {
          seen = true;
          break;
        }
      }
      if (!seen) unique.push_back(p);
    }
    std::vector<PointPtr> normalized =
        unique.size() < 3 ? unique : PolygonShape(unique).corners;
    switch (normalized.size()) {
      case 0: return IntBox::EMPTY();
      case 1: return TileShape::getInstance(*normalized[0]);
      case 2: {
        Polyline polyline(normalized);
        return LineSegment(polyline, 1).toSimplex();
      }
      default: return TileShape::getInstance(normalized);
    }
  }
  return PolygonShape::make(placed);
}

FloatPoint PlacementTransform::padPoint(const FloatPoint& point, const FloatPoint& offset,
                                        double pinRotation) const {
  FloatPoint rotated = rotate(point, pinRotation);
  return this->point(FloatPoint(offset.x + rotated.x, offset.y + rotated.y));
}

AreaPtr PlacementTransform::area(const Area& area) const {
  ShapePtr border = shape(area.getBorder(), FloatPoint::ZERO(), 0);
  std::vector<ShapePtr> holes = area.getHoles();
  if (holes.empty()) return border;
  std::vector<PolylineShapePtr> placedHoles;
  placedHoles.reserve(holes.size());
  for (const auto& hole : holes) {
    auto placedHole = as<PolylineShape>(shape(hole, FloatPoint::ZERO(), 0));
    if (!placedHole) throw std::bad_cast();  // Java ClassCastException
    placedHoles.push_back(placedHole);
  }
  auto placedBorder = as<PolylineShape>(border);
  if (!placedBorder) throw std::bad_cast();
  return PolylineArea::make(placedBorder, std::move(placedHoles));
}

}  // namespace freerouting::geometry::planar
