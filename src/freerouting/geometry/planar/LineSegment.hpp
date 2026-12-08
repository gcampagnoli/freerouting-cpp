#pragma once
// Port of app.freerouting.geometry.planar.LineSegment

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <vector>

namespace freerouting::geometry::planar {

/// Line segment given by a middle line and two closing lines at the start and the end.
/// Value type. The start/end point caches are not thread-safe (as in Java); a LineSegment is
/// meant to be used as a local temporary.
class LineSegment {
 public:
  LineSegment(LinePtr startLine, LinePtr middleLine, LinePtr endLine);
  /// Segment no of polyline (1 <= no < lines.length - 1); null lines if out of range.
  LineSegment(const Polyline& polyline, int no);
  /// Border segment no of shape; null lines if out of range.
  LineSegment(const PolylineShape& shape, int no);

  PointPtr startPoint() const;
  PointPtr endPoint() const;
  FloatPoint startPointApprox() const;
  FloatPoint endPointApprox() const;

  const LinePtr& getLine() const { return middle_; }
  const LinePtr& getStartClosingLine() const { return start_; }
  const LinePtr& getEndClosingLine() const { return end_; }

  LineSegment opposite() const;
  PolylinePtr toPolyline() const;
  SimplexPtr toSimplex() const;

  /// Line through point perpendicular to this segment (or a closing line); nullptr if none.
  LinePtr splitLine(const PointPtr& point) const;

  bool contains(const Point* point) const;
  bool contains(const Point& point) const { return contains(&point); }

  IntBoxPtr boundingBox() const;
  IntOctagonPtr boundingOctagon() const;

  LineSegment changeLengthApprox(double newLength) const;

  /// Lines of other intersecting this segment: empty, the intersecting line, or the two closing
  /// lines of an overlapping part.
  std::vector<LinePtr> intersection(const LineSegment& other) const;
  bool intersects(const LineSegment& other) const { return !intersection(other).empty(); }
  bool overlaps(const LineSegment& other) const { return intersection(other).size() > 1; }

  std::vector<IntPointPtr> stairApproximation(double width, bool toTheRight) const;
  std::vector<IntPointPtr> stairApproximation45(double width, bool toTheRight) const;

  /// Indices of the border lines of shape intersected by this segment, sorted by distance.
  std::vector<int> borderIntersections(const TileShape& shape) const;

  LineSegment sortEndpointsInXY() const;

 private:
  LinePtr start_;
  LinePtr middle_;
  LinePtr end_;
  mutable PointPtr precalculatedStartPoint_;
  mutable PointPtr precalculatedEndPoint_;
};

}  // namespace freerouting::geometry::planar
