// Port of app.freerouting.geometry.planar.PlanarArea (JTS replaced by Boost.Geometry)
#include "freerouting/FastCast.hpp"
#include "freerouting/geometry/planar/PlanarArea.hpp"

#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/Shape.hpp"

#include <boost/geometry.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace freerouting::geometry::planar {

namespace bg = boost::geometry;

namespace {

using BgPoint = PlanarArea::BgPoint;
using BgPolygon = PlanarArea::BgPolygon;
using BgMultiPolygon = PlanarArea::BgMultiPolygon;
using BgBox = bg::model::box<BgPoint>;

/// Polygon from a closed coordinate ring, orientation and closure normalised.
BgMultiPolygon polygonFromRing(const std::vector<BgPoint>& ring) {
  BgPolygon poly;
  poly.outer().assign(ring.begin(), ring.end());
  bg::correct(poly);
  BgMultiPolygon result;
  result.push_back(std::move(poly));
  return result;
}

/// Java createLinearRing: needs a closed ring with at least 4 points (else IllegalArgument).
bool isValidLinearRing(const std::vector<BgPoint>& ring) {
  if (ring.size() < 4) return false;
  const BgPoint& f = ring.front();
  const BgPoint& l = ring.back();
  return f.x() == l.x() && f.y() == l.y();
}

/// JTS repairTopology(g): g if valid, otherwise g.buffer(0). Boost.Geometry has no buffer(0);
/// correct() fixes orientation and closure, and a self-union dissolves overlapping parts.
BgMultiPolygon repairTopology(const BgMultiPolygon& g) {
  if (g.empty()) return {};
  if (bg::is_valid(g)) return g;
  BgMultiPolygon fixed = g;
  bg::correct(fixed);
  if (bg::is_valid(fixed)) return fixed;
  BgMultiPolygon dissolved;
  for (const auto& poly : fixed) {
    BgMultiPolygon single;
    single.push_back(poly);
    BgMultiPolygon tmp;
    bg::union_(dissolved, single, tmp);
    dissolved = std::move(tmp);
  }
  return dissolved;
}

template <class Op>
BgMultiPolygon overlay(const BgMultiPolygon& a, const BgMultiPolygon& b, Op op,
                       const char* failMessage) {
  try {
    BgMultiPolygon out;
    op(a, b, out);
    return out;
  } catch (const std::exception&) {
    try {
      BgMultiPolygon out;
      op(repairTopology(a), repairTopology(b), out);
      return out;
    } catch (const std::exception&) {
      throw std::runtime_error(failMessage);
    }
  }
}

std::vector<FloatPoint> ringToPoints(const BgPolygon::ring_type& ring) {
  std::vector<FloatPoint> points;
  points.reserve(ring.size());
  for (const auto& c : ring) points.emplace_back(c.x(), c.y());
  return points;
}

}  // namespace

PlanarArea::PlanarArea(BgMultiPolygon geometry)
    : geometry_(std::make_shared<const BgMultiPolygon>(std::move(geometry))) {}

const PlanarArea& PlanarArea::empty() {
  static const PlanarArea instance{BgMultiPolygon{}};
  return instance;
}

PlanarArea PlanarArea::fromBox(const IntBox* box) {
  if (box == nullptr || box->width() <= 0 || box->height() <= 0) return empty();
  std::vector<BgPoint> coords = {
      {static_cast<double>(box->ll->x), static_cast<double>(box->ll->y)},
      {static_cast<double>(box->ur->x), static_cast<double>(box->ll->y)},
      {static_cast<double>(box->ur->x), static_cast<double>(box->ur->y)},
      {static_cast<double>(box->ll->x), static_cast<double>(box->ur->y)},
      {static_cast<double>(box->ll->x), static_cast<double>(box->ll->y)}};
  return PlanarArea(polygonFromRing(coords));
}

PlanarArea PlanarArea::fromCircle(const Circle* circle, int numPoints) {
  if (circle == nullptr || circle->radius <= 0) return empty();
  int n = std::max(numPoints, 32);
  double circumscribedRadius = circle->radius / std::cos(std::numbers::pi / n);
  // JTS GeometricShapeFactory.createCircle with centre and size = 2 * radius.
  double size = 2.0 * circumscribedRadius;
  double cx = circle->center->x;
  double cy = circle->center->y;
  double minX = cx - size / 2.0;
  double maxX = cx + size / 2.0;
  double minY = cy - size / 2.0;
  double maxY = cy + size / 2.0;
  double xRadius = (maxX - minX) / 2.0;
  double yRadius = (maxY - minY) / 2.0;
  double centreX = minX + xRadius;
  double centreY = minY + yRadius;
  std::vector<BgPoint> pts;
  pts.reserve(static_cast<size_t>(n) + 1);
  for (int i = 0; i < n; i++) {
    double ang = i * (2 * std::numbers::pi / n);
    pts.emplace_back(xRadius * std::cos(ang) + centreX, yRadius * std::sin(ang) + centreY);
  }
  pts.push_back(pts.front());
  return PlanarArea(polygonFromRing(pts));
}

PlanarArea PlanarArea::fromPolylineShape(const PolylineShape* poly) {
  if (poly == nullptr || !poly->isBounded()) return empty();
  int count = poly->borderLineCount();
  if (count < 3) return empty();
  std::vector<BgPoint> coords;
  coords.reserve(static_cast<size_t>(count) + 1);
  for (int i = 0; i < count; i++) {
    FloatPoint p = poly->cornerApprox(i);
    coords.emplace_back(p.x, p.y);
  }
  coords.push_back(coords.front());
  if (!isValidLinearRing(coords)) return empty();
  return PlanarArea(polygonFromRing(coords));
}

PlanarArea PlanarArea::fromShape(const Shape* shape) {
  if (shape == nullptr) return empty();
  if (auto circle = dynamic_cast<const Circle*>(shape)) return fromCircle(circle, 32);
  if (auto box = fastCast<const IntBox>(shape)) return fromBox(box);
  if (auto poly = dynamic_cast<const PolylineShape*>(shape)) return fromPolylineShape(poly);
  return empty();
}

PlanarArea PlanarArea::fromArea(const Area* area) {
  if (area == nullptr || area->isEmpty()) return empty();
  if (auto circle = dynamic_cast<const Circle*>(area)) return fromCircle(circle, 32);
  ShapePtr borderShape = area->getBorder();
  auto border = dynamic_cast<const PolylineShape*>(borderShape.get());
  if (border == nullptr || !border->isBounded()) return empty();
  PlanarArea result = fromPolylineShape(border);
  std::vector<ShapePtr> holes = area->getHoles();
  if (!holes.empty()) {
    std::vector<PlanarArea> holeAreas;
    holeAreas.reserve(holes.size());
    for (const auto& hole : holes) {
      PlanarArea ha = fromShape(hole.get());
      if (!ha.isEmpty()) holeAreas.push_back(ha);
    }
    if (!holeAreas.empty()) result = result.subtractAll(holeAreas);
  }
  return result;
}

PlanarArea PlanarArea::createRotatedSpoke(double centerX, double centerY, double spokeWidth,
                                          double length, double angleRadians) {
  double halfW = spokeWidth / 2.0;
  double halfL = length / 2.0;
  double cos = std::cos(angleRadians);
  double sin = std::sin(angleRadians);
  const double localPts[4][2] = {{-halfW, -halfL}, {halfW, -halfL}, {halfW, halfL}, {-halfW, halfL}};
  std::vector<BgPoint> coords;
  coords.reserve(5);
  for (const auto& lp : localPts) {
    double rx = lp[0] * cos - lp[1] * sin;
    double ry = lp[0] * sin + lp[1] * cos;
    coords.emplace_back(centerX + rx, centerY + ry);
  }
  coords.push_back(coords.front());
  if (!isValidLinearRing(coords)) return empty();
  return PlanarArea(polygonFromRing(coords));
}

bool PlanarArea::isEmpty() const {
  return !geometry_ || geometry_->empty() || bg::area(*geometry_) <= 0.0;
}

PlanarArea PlanarArea::difference(const PlanarArea& other) const {
  if (isEmpty()) return empty();
  if (other.isEmpty()) return *this;
  return PlanarArea(overlay(
      *geometry_, *other.geometry_,
      [](const BgMultiPolygon& a, const BgMultiPolygon& b, BgMultiPolygon& out) {
        bg::difference(a, b, out);
      },
      "Failed to compute planar geometry difference"));
}

PlanarArea PlanarArea::unionWith(const PlanarArea& other) const {
  if (isEmpty()) return other;
  if (other.isEmpty()) return *this;
  return PlanarArea(overlay(
      *geometry_, *other.geometry_,
      [](const BgMultiPolygon& a, const BgMultiPolygon& b, BgMultiPolygon& out) {
        bg::union_(a, b, out);
      },
      "Failed to compute planar geometry union"));
}

PlanarArea PlanarArea::intersection(const PlanarArea& other) const {
  if (isEmpty() || other.isEmpty()) return empty();
  return PlanarArea(overlay(
      *geometry_, *other.geometry_,
      [](const BgMultiPolygon& a, const BgMultiPolygon& b, BgMultiPolygon& out) {
        bg::intersection(a, b, out);
      },
      "Failed to compute planar geometry intersection"));
}

PlanarArea PlanarArea::unionAll(const std::vector<PlanarArea>& areas) {
  std::vector<const BgMultiPolygon*> geoms;
  geoms.reserve(areas.size());
  for (const auto& a : areas) {
    if (!a.isEmpty()) geoms.push_back(a.geometry_.get());
  }
  if (geoms.empty()) return empty();
  // JTS UnaryUnionOp; here a pairwise union in list order, retried on repaired input.
  auto unionList = [&geoms](bool repair) {
    BgMultiPolygon result = repair ? repairTopology(*geoms[0]) : *geoms[0];
    for (size_t i = 1; i < geoms.size(); i++) {
      BgMultiPolygon next = repair ? repairTopology(*geoms[i]) : *geoms[i];
      BgMultiPolygon tmp;
      bg::union_(result, next, tmp);
      result = std::move(tmp);
    }
    return result;
  };
  try {
    return PlanarArea(unionList(false));
  } catch (const std::exception&) {
    try {
      return PlanarArea(unionList(true));
    } catch (const std::exception&) {
      throw std::runtime_error("Failed to compute planar geometry unionAll");
    }
  }
}

PlanarArea PlanarArea::subtractAll(const std::vector<PlanarArea>& cutouts) const {
  if (isEmpty() || cutouts.empty()) return *this;
  PlanarArea combined = unionAll(cutouts);
  return difference(combined);
}

std::vector<PlanarArea> PlanarArea::decomposeIntoIslands() const {
  std::vector<PlanarArea> islands;
  if (isEmpty()) return islands;
  for (const auto& poly : *geometry_) {
    if (!poly.outer().empty() && bg::area(poly) > 0.0) {
      BgMultiPolygon single;
      single.push_back(poly);
      islands.emplace_back(std::move(single));
    }
  }
  return islands;
}

bool PlanarArea::contains(double x, double y) const {
  if (isEmpty()) return false;
  try {
    return bg::within(BgPoint(x, y), *geometry_);
  } catch (const std::exception&) {
    return false;
  }
}

double PlanarArea::getArea() const { return isEmpty() ? 0.0 : bg::area(*geometry_); }

std::array<double, 2> PlanarArea::getCenter() const {
  if (isEmpty()) return {0.0, 0.0};
  BgBox env;
  bg::envelope(*geometry_, env);
  return {(env.min_corner().x() + env.max_corner().x()) / 2.0,
          (env.min_corner().y() + env.max_corner().y()) / 2.0};
}

std::array<double, 4> PlanarArea::getBoundingBox() const {
  if (isEmpty()) return {0.0, 0.0, 0.0, 0.0};
  BgBox env;
  bg::envelope(*geometry_, env);
  return {env.min_corner().x(), env.min_corner().y(),
          env.max_corner().x() - env.min_corner().x(),
          env.max_corner().y() - env.min_corner().y()};
}

std::vector<PlanarArea::Contour> PlanarArea::toContours() const {
  std::vector<Contour> contours;
  if (isEmpty()) return contours;
  for (const PlanarArea& island : decomposeIntoIslands()) {
    const BgPolygon& poly = island.geometry_->front();
    Contour c;
    c.outer = ringToPoints(poly.outer());
    for (const auto& inner : poly.inners()) c.holes.push_back(ringToPoints(inner));
    contours.push_back(std::move(c));
  }
  return contours;
}

}  // namespace freerouting::geometry::planar
