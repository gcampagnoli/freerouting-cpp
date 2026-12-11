// Port of app.freerouting.board.searchtree.ExactCopper
#include "freerouting/FastCast.hpp"
#include "freerouting/board/searchtree/ExactCopper.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <vector>

namespace freerouting::board::searchtree {

using geometry::planar::FloatPoint;

ExactCopper::ExactCopper(geometry::planar::TileShapePtr polygon, FloatPoint centre, double radius)
    : radius(radius),
      hasCorners_(polygon != nullptr),
      polygon_(std::move(polygon)),
      centre_(centre) {
  if (polygon_) corners_ = polygon_->cornerApproxArr();
}

ExactCopper::ExactCopper(std::vector<FloatPoint> segment, double radius)
    : radius(radius), hasCorners_(true), corners_(std::move(segment)), centre_(corners_[0]) {}

ExactCopperPtr ExactCopper::of(const geometry::planar::Shape* shape, double grow) {
  if (auto circle = dynamic_cast<const geometry::planar::Circle*>(shape)) {
    return std::make_shared<const ExactCopper>(nullptr, circle->center->toFloat(),
                                               circle->radius + grow);
  }
  if (auto tile = fastCast<const geometry::planar::TileShape>(shape)) {
    if (!tile->isEmpty() && tile->isBounded() && tile->borderLineCount() > 0) {
      // A query shape may live on the stack (no shared owner): copy it from its border lines
      // instead of calling shared_from_this, which would throw bad_weak_ptr.
      geometry::planar::TileShapePtr owned;
      if (tile->weak_from_this().expired()) {
        std::vector<geometry::planar::LinePtr> lines;
        lines.reserve(static_cast<size_t>(tile->borderLineCount()));
        for (int i = 0; i < tile->borderLineCount(); i++) lines.push_back(tile->borderLine(i));
        owned = geometry::planar::TileShape::getInstance(lines);
      } else {
        owned = tile->selfTile();
      }
      return std::make_shared<const ExactCopper>(owned, FloatPoint(0, 0), grow);
    }
  }
  return nullptr;
}

ExactCopperPtr ExactCopper::ofOval(const core::library::PadOval& oval, double grow) {
  if (oval.start.x == oval.end.x && oval.start.y == oval.end.y) {
    return std::make_shared<const ExactCopper>(nullptr, oval.start, oval.radius + grow);
  }
  return std::make_shared<const ExactCopper>(std::vector<FloatPoint>{oval.start, oval.end},
                                             oval.radius + grow);
}

double ExactCopper::distance(const ExactCopper& a, const ExactCopper& b) {
  double core;
  if (!a.hasCorners_ && !b.hasCorners_) {
    core = a.centre_.distance(b.centre_);
  } else if (!a.hasCorners_) {
    core = pointDistance(b.corners_, a.centre_);
  } else if (!b.hasCorners_) {
    core = pointDistance(a.corners_, b.centre_);
  } else if (a.polygon_ && b.polygon_) {
    core = polygonDistance(a, b);
  } else {
    core = segmentDistance(a, b);
  }
  return std::max(0.0, core - a.radius - b.radius);
}

namespace {

double cross(const FloatPoint& from, const FloatPoint& to, const FloatPoint& point) {
  return (to.x - from.x) * (point.y - from.y) - (to.y - from.y) * (point.x - from.x);
}

bool segmentsCross(const FloatPoint& p1, const FloatPoint& p2, const FloatPoint& q1,
                   const FloatPoint& q2) {
  double d1 = cross(q1, q2, p1);
  double d2 = cross(q1, q2, p2);
  double d3 = cross(p1, p2, q1);
  double d4 = cross(p1, p2, q2);
  return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

}  // namespace

double ExactCopper::segmentDistance(const ExactCopper& a, const ExactCopper& b) {
  const ExactCopper& segment = a.polygon_ == nullptr ? a : b;
  const ExactCopper& other = &segment == &a ? b : a;
  const FloatPoint& start = segment.corners_[0];
  const FloatPoint& end = segment.corners_[1];
  size_t count = other.corners_.size();
  FloatPoint previous = other.corners_[count - 1];
  for (size_t i = 0; i < count; i++) {
    const FloatPoint& current = other.corners_[i];
    if (segmentsCross(start, end, previous, current)) return 0;
    previous = current;
  }
  double result = DBL_MAX;
  for (const FloatPoint& corner : segment.corners_) {
    result = std::min(result, pointDistance(other.corners_, corner));
  }
  for (const FloatPoint& corner : other.corners_) {
    result = std::min(result, pointDistance(segment.corners_, corner));
  }
  return result;
}

double ExactCopper::polygonDistance(const ExactCopper& a, const ExactCopper& b) {
  if (a.polygon_->intersects(static_cast<const geometry::planar::Shape&>(*b.polygon_))) return 0;
  double result = DBL_MAX;
  for (const FloatPoint& corner : a.corners_) {
    result = std::min(result, pointDistance(b.corners_, corner));
  }
  for (const FloatPoint& corner : b.corners_) {
    result = std::min(result, pointDistance(a.corners_, corner));
  }
  return result;
}

double ExactCopper::pointDistance(const std::vector<FloatPoint>& corners, const FloatPoint& point) {
  size_t count = corners.size();
  if (count == 1) return corners[0].distance(point);
  bool left = false;
  bool right = false;
  double best = DBL_MAX;
  FloatPoint previous = corners[count - 1];
  for (size_t i = 0; i < count; i++) {
    const FloatPoint& current = corners[i];
    double ex = current.x - previous.x;
    double ey = current.y - previous.y;
    double px = point.x - previous.x;
    double py = point.y - previous.y;
    double c = ex * py - ey * px;
    if (c > 0) {
      left = true;
    } else if (c < 0) {
      right = true;
    }
    double lengthSquare = ex * ex + ey * ey;
    double t = lengthSquare > 0 ? std::clamp((px * ex + py * ey) / lengthSquare, 0.0, 1.0) : 0;
    double dx = px - t * ex;
    double dy = py - t * ey;
    best = std::min(best, std::sqrt(dx * dx + dy * dy));
    previous = current;
  }
  return count <= 2 || (left && right) ? best : 0;
}

}  // namespace freerouting::board::searchtree
