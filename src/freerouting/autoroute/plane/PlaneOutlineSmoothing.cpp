// Port of app.freerouting.autoroute.plane.PlaneOutlineSmoothing
#include "freerouting/autoroute/plane/PlaneOutlineSmoothing.hpp"

#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/PolylineArea.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace freerouting::autoroute::plane {

using namespace geometry::planar;

AreaPtr PlaneOutlineSmoothing::smooth(const AreaPtr& area, bool fillets, double distance) {
  if (distance <= 0) return area;
  auto border = as<PolylineShape>(area->getBorder());
  if (!border) return area;
  std::vector<FloatPoint> corners = border->cornerApproxArr();
  if (corners.size() < 3) return area;
  constexpr double PI = std::numbers::pi;
  std::vector<IntPointPtr> result;
  size_t n = corners.size();
  for (size_t i = 0; i < n; i++) {
    const FloatPoint& previous = corners[(i + n - 1) % n];
    const FloatPoint& corner = corners[i];
    const FloatPoint& next = corners[(i + 1) % n];
    double lengthA = corner.distance(previous);
    double lengthB = corner.distance(next);
    if (lengthA <= 0 || lengthB <= 0) continue;
    double ax = (previous.x - corner.x) / lengthA;
    double ay = (previous.y - corner.y) / lengthA;
    double bx = (next.x - corner.x) / lengthB;
    double by = (next.y - corner.y) / lengthB;
    double cosine = std::max(-1.0, std::min(1.0, ax * bx + ay * by));
    double angle = std::acos(cosine);
    if (angle < 1e-6 || PI - angle < 1e-6) {
      result.push_back(corner.round());
      continue;
    }
    double along = fillets ? distance / std::tan(angle / 2.0) : distance;
    along = std::min(along, 0.5 * std::min(lengthA, lengthB));
    double radius = 0;
    if (fillets) radius = along * std::tan(angle / 2.0);
    FloatPoint start(corner.x + ax * along, corner.y + ay * along);
    FloatPoint end(corner.x + bx * along, corner.y + by * along);
    result.push_back(start.round());
    if (fillets && radius > 0) {
      double bisectorX = ax + bx;
      double bisectorY = ay + by;
      double bisector = std::hypot(bisectorX, bisectorY);
      double centreDistance = radius / std::sin(angle / 2.0);
      FloatPoint centre(corner.x + bisectorX / bisector * centreDistance,
                        corner.y + bisectorY / bisector * centreDistance);
      double from = std::atan2(start.y - centre.y, start.x - centre.x);
      double to = std::atan2(end.y - centre.y, end.x - centre.x);
      double sweep = to - from;
      while (sweep > PI) sweep -= 2 * PI;
      while (sweep < -PI) sweep += 2 * PI;
      double step = 2.0 * std::acos(std::max(0.0, 1.0 - MAX_ARC_ERROR / radius));
      int segments = step > 0 ? std::max(1, static_cast<int>(std::ceil(std::abs(sweep) / step))) : 1;
      for (int k = 1; k < segments; k++) {
        double phi = from + sweep * k / segments;
        result.push_back(
            FloatPoint(centre.x + radius * std::cos(phi), centre.y + radius * std::sin(phi)).round());
      }
    }
    result.push_back(end.round());
  }
  std::vector<PointPtr> points;
  for (const IntPointPtr& point : result) {
    if (points.empty() || !points.back()->equals(*point)) points.push_back(point);
  }
  if (points.size() > 1 && points.front()->equals(*points.back())) points.pop_back();
  if (points.size() < 3) return area;
  auto smoothed = PolygonShape::make(points);
  std::vector<PolylineShapePtr> polylineHoles;
  for (const ShapePtr& hole : area->getHoles()) {
    if (auto polylineHole = as<PolylineShape>(hole)) polylineHoles.push_back(polylineHole);
  }
  return PolylineArea::make(smoothed, std::move(polylineHoles));
}

}  // namespace freerouting::autoroute::plane
