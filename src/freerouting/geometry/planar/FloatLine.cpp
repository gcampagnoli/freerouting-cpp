// Port of app.freerouting.geometry.planar.FloatLine
#include "freerouting/geometry/planar/FloatLine.hpp"

#include "freerouting/geometry/planar/Limits.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::geometry::planar {

FloatLine FloatLine::adjustDirection(const FloatLine& other) const {
  if (this->b.sideOf(this->a, other.a) == other.b.sideOf(this->a, other.a)) {
    return *this;
  }
  return this->opposite();
}

std::optional<FloatPoint> FloatLine::intersection(const FloatLine& other) const {
  double d1x = this->b.x - this->a.x;
  double d1y = this->b.y - this->a.y;
  double d2x = other.b.x - other.a.x;
  double d2y = other.b.y - other.a.y;
  double det1 = this->a.x * this->b.y - this->a.y * this->b.x;
  double det2 = other.a.x * other.b.y - other.a.y * other.b.x;
  double det = d2x * d1y - d2y * d1x;
  if (det == 0) return std::nullopt;
  double isX = (d2x * det1 - d1x * det2) / det;
  double isY = (d2y * det1 - d1y * det2) / det;
  return FloatPoint(isX, isY);
}

FloatLine FloatLine::translate(double dist) const {
  double dx = b.x - a.x;
  double dy = b.y - a.y;
  double dxdx = dx * dx;
  double dydy = dy * dy;
  double length = std::sqrt(dxdx + dydy);
  FloatPoint newA;
  if (dxdx <= dydy) {
    double relX = (dist * length) / dy;
    newA = FloatPoint(this->a.x - relX, this->a.y);
  } else {
    double relY = (dist * length) / dx;
    newA = FloatPoint(this->a.x, this->a.y + relY);
  }
  FloatPoint newB(newA.x + dx, newA.y + dy);
  return FloatLine(newA, newB);
}

double FloatLine::signedDistance(const FloatPoint& point) const {
  double dx = this->b.x - this->a.x;
  double dy = this->b.y - this->a.y;
  double det = dy * (point.x - this->a.x) - dx * (point.y - this->a.y);
  double length = std::sqrt(dx * dx + dy * dy);
  return det / length;
}

FloatPoint FloatLine::perpendicularProjection(const FloatPoint& point) const {
  double dx = b.x - a.x;
  double dy = b.y - a.y;
  if (dx == 0 && dy == 0) return this->a;
  double dxdx = dx * dx;
  double dydy = dy * dy;
  double dxdy = dx * dy;
  double denominator = dxdx + dydy;
  double det = a.x * b.y - b.x * a.y;
  double x = (point.x * dxdx + point.y * dxdy + det * dy) / denominator;
  double y = (point.x * dxdy + point.y * dydy - det * dx) / denominator;
  return FloatPoint(x, y);
}

double FloatLine::segmentDistance(const FloatPoint& point) const {
  FloatPoint projection = perpendicularProjection(point);
  if (projection.isContainedInBox(this->a, this->b, 0.01)) {
    return point.distance(projection);
  }
  return std::min(point.distance(a), point.distance(b));
}

std::optional<FloatLine> FloatLine::segmentProjection(const FloatLine& lineSegment) const {
  if (this->b.scalarProduct(this->a, lineSegment.a) < 0) return std::nullopt;
  if (this->a.scalarProduct(this->b, lineSegment.b) < 0) return std::nullopt;
  FloatPoint projectedA;
  if (this->a.scalarProduct(this->b, lineSegment.a) < 0) {
    projectedA = this->a;
  } else {
    projectedA = this->perpendicularProjection(lineSegment.a);
    if (std::fabs(projectedA.x) >= Limits::CRIT_INT || std::fabs(projectedA.y) >= Limits::CRIT_INT) {
      return std::nullopt;
    }
  }
  FloatPoint projectedB;
  if (this->b.scalarProduct(this->a, lineSegment.b) < 0) {
    projectedB = this->b;
  } else {
    projectedB = this->perpendicularProjection(lineSegment.b);
  }
  if (std::fabs(projectedB.x) >= Limits::CRIT_INT || std::fabs(projectedB.y) >= Limits::CRIT_INT) {
    return std::nullopt;
  }
  return FloatLine(projectedA, projectedB);
}

std::optional<FloatLine> FloatLine::segmentProjection2(const FloatLine& lineSegment) const {
  if (lineSegment.a.scalarProduct(lineSegment.b, this->b) <= 0) return std::nullopt;
  if (lineSegment.b.scalarProduct(lineSegment.a, this->a) <= 0) return std::nullopt;
  FloatPoint projectedA;
  if (lineSegment.a.scalarProduct(lineSegment.b, this->a) < 0) {
    FloatLine perpendicular(lineSegment.a, lineSegment.b.turn90Degree(1, lineSegment.a));
    auto p = perpendicular.intersection(*this);
    if (!p || std::fabs(p->x) >= Limits::CRIT_INT || std::fabs(p->y) >= Limits::CRIT_INT) {
      return std::nullopt;
    }
    projectedA = *p;
  } else {
    projectedA = this->a;
  }
  FloatPoint projectedB;
  if (lineSegment.b.scalarProduct(lineSegment.a, this->b) < 0) {
    FloatLine perpendicular(lineSegment.b, lineSegment.a.turn90Degree(1, lineSegment.b));
    auto p = perpendicular.intersection(*this);
    if (!p || std::fabs(p->x) >= Limits::CRIT_INT || std::fabs(p->y) >= Limits::CRIT_INT) {
      return std::nullopt;
    }
    projectedB = *p;
  } else {
    projectedB = this->b;
  }
  return FloatLine(projectedA, projectedB);
}

FloatLine FloatLine::shrinkSegment(double offset) const {
  double dx = b.x - a.x;
  double dy = b.y - a.y;
  if (dx == 0 && dy == 0) return *this;
  double length = std::sqrt(dx * dx + dy * dy);
  double effectiveOffset = std::min(offset, length / 2);
  FloatPoint newA(a.x + (dx * effectiveOffset) / length, a.y + (dy * effectiveOffset) / length);
  double newLength = length - effectiveOffset;
  FloatPoint newB(a.x + (dx * newLength) / length, a.y + (dy * newLength) / length);
  return FloatLine(newA, newB);
}

FloatPoint FloatLine::nearestSegmentPoint(const FloatPoint& fromPoint) const {
  FloatPoint projection = this->perpendicularProjection(fromPoint);
  if (projection.isContainedInBox(this->a, this->b, 0.01)) return projection;
  if (fromPoint.distanceSquare(this->a) <= fromPoint.distanceSquare(this->b)) return this->a;
  return this->b;
}

std::vector<FloatLine> FloatLine::divideSegmentIntoSections(int count) const {
  if (count == 0) return {};
  if (count == 1) return {*this};
  double lineLength = this->b.distance(this->a);
  std::vector<FloatLine> result;
  result.reserve(static_cast<size_t>(count));
  double sectionLength = lineLength / count;
  double dx = b.x - a.x;
  double dy = b.y - a.y;
  FloatPoint currentA = this->a;
  for (int i = 0; i < count; i++) {
    FloatPoint currentB;
    if (i == count - 1) {
      currentB = this->b;
    } else {
      double currentDistance = (i + 1) * sectionLength;
      currentB = FloatPoint(a.x + (dx * currentDistance) / lineLength,
                            a.y + (dy * currentDistance) / lineLength);
    }
    result.emplace_back(currentA, currentB);
    currentA = currentB;
  }
  return result;
}

}  // namespace freerouting::geometry::planar
