#pragma once
// Port of app.freerouting.geometry.planar.FloatLine
// Value type. Java `null` results become std::optional.

#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <optional>
#include <vector>

namespace freerouting::geometry::planar {

/// Line or line segment defined by two FloatPoints.
struct FloatLine {
  FloatPoint a;
  FloatPoint b;

  FloatLine() = default;
  FloatLine(const FloatPoint& a, const FloatPoint& b) : a(a), b(b) {}

  FloatLine opposite() const { return FloatLine(b, a); }

  /// Returns this line or its opposite, so that it points into the same direction as other.
  FloatLine adjustDirection(const FloatLine& other) const;

  /// Intersection with other; nullopt if the lines are parallel.
  std::optional<FloatPoint> intersection(const FloatLine& other) const;

  /// Parallel line at distance dist.
  FloatLine translate(double dist) const;

  double signedDistance(const FloatPoint& point) const;

  FloatPoint perpendicularProjection(const FloatPoint& point) const;

  /// Distance of point to this line segment.
  double segmentDistance(const FloatPoint& point) const;

  /// Projection of lineSegment onto this segment; nullopt if empty.
  std::optional<FloatLine> segmentProjection(const FloatLine& lineSegment) const;

  /// Projection of this segment onto lineSegment; nullopt if empty.
  std::optional<FloatLine> segmentProjection2(const FloatLine& lineSegment) const;

  /// Shrinks the segment by offset at both ends.
  FloatLine shrinkSegment(double offset) const;

  FloatPoint nearestSegmentPoint(const FloatPoint& fromPoint) const;

  std::vector<FloatLine> divideSegmentIntoSections(int count) const;
};

}  // namespace freerouting::geometry::planar
