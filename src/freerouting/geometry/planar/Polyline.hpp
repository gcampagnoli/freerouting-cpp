#pragma once
// Port of app.freerouting.geometry.planar.Polyline

#include "freerouting/datastructures/OnceFlag.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <mutex>
#include <optional>
#include <vector>

namespace freerouting::geometry::planar {

/// A polyline is a sequence of lines; the corners are the intersections of consecutive lines.
/// The first and last line cap the start and end corner. Immutable; hold it by PolylinePtr.
class Polyline : public std::enable_shared_from_this<Polyline> {
 public:
  const std::vector<LinePtr> lines;

  explicit Polyline(const Polygon& polygon);
  explicit Polyline(const std::vector<PointPtr>& points);
  Polyline(const PointPtr& fromCorner, const PointPtr& toCorner);
  /// Creates a polyline from lines; consecutive parallel lines and overlaps are removed.
  explicit Polyline(const std::vector<LinePtr>& inputLines);

  template <class... Args>
  static PolylinePtr make(Args&&... args) {
    return std::make_shared<const Polyline>(std::forward<Args>(args)...);
  }

  PolylinePtr selfPolyline() const;

  int cornerCount() const { return static_cast<int>(lines.size()) - 1; }
  bool isEmpty() const { return lines.size() < 3; }
  bool isPoint() const;
  bool isOrthogonal() const;
  bool isMultipleOf45Degree() const;

  PointPtr firstCorner() const { return corner(0); }
  PointPtr lastCorner() const { return corner(static_cast<int>(lines.size()) - 2); }

  /// All corners (empty if lines.size() < 2).
  const std::vector<PointPtr>& corners() const;
  /// All approximated corners (empty if lines.size() < 2).
  const std::vector<FloatPoint>& cornerApproxArr() const;
  FloatPoint cornerApprox(int cornerIndex) const;
  /// Corner cornerIndex; nullptr if the polyline has fewer than 2 lines.
  PointPtr corner(int cornerIndex) const;

  PolylinePtr reverse() const;

  double lengthApprox(int requestedFromCorner, int requestedToCorner) const;
  double lengthApprox() const { return lengthApprox(0, static_cast<int>(lines.size()) - 2); }

  /// Shapes around the line segments with the given half width.
  std::vector<TileShapePtr> offsetShapes(int halfWidth) const {
    return offsetShapes(halfWidth, 0, static_cast<int>(lines.size()) - 1);
  }
  std::vector<TileShapePtr> offsetShapes(int halfWidth, int requestedFromNo,
                                         int requestedToNo) const;
  /// Offset shape of segment no; nullptr if no is out of range.
  TileShapePtr offsetShape(int halfWidth, int no) const;
  IntBoxPtr offsetBox(int halfWidth, int no) const;

  PolylinePtr translateBy(const Vector& vector) const;
  PolylinePtr turn90Degree(int factor, const IntPoint& pole) const;
  PolylinePtr rotateApprox(double angle, const FloatPoint& pole) const;
  PolylinePtr mirrorVertical(const IntPoint& pole) const;
  PolylinePtr mirrorHorizontal(const IntPoint& pole) const;

  IntBoxPtr boundingBox(int requestedFromCornerNo, int requestedToCornerNo) const;
  IntBoxPtr boundingBox() const;
  IntOctagonPtr boundingOctagon(int requestedFromCornerNo, int requestedToCornerNo) const;

  /// Nearest point on the polyline; nullopt if there are no corners (Java returns null).
  std::optional<FloatPoint> nearestPointApprox(const FloatPoint& fromPoint) const;
  double distance(const FloatPoint& fromPoint) const;

  /// Combines this polyline with other at a common end corner; this if not possible.
  PolylinePtr combine(const PolylinePtr& other) const;

  /// Splits at the intersection of lines[lineIndex] with endLine; empty if not possible
  /// (Java returns null), otherwise two pieces.
  std::vector<PolylinePtr> split(int lineIndex, const Line& endLine) const;
  std::vector<PolylinePtr> split(int lineIndex, const LinePtr& endLine) const;

  /// Polyline without the lines fromNo..toNo; this if the range is invalid.
  PolylinePtr skipLines(int fromNo, int toNo) const;

  bool contains(const Point& point) const;

  /// Shortest perpendicular segment from point to this polyline; nullopt if none.
  std::optional<LineSegment> projectionLine(const PointPtr& point) const;

  PolylinePtr shorten(int newLineCount, double lastSegmentLength) const;

 private:
  struct Init {
    std::vector<LinePtr> lines;
    std::vector<std::optional<FloatPoint>> floatCorners;
  };
  explicit Polyline(Init init);
  static Init fromPolygon(const Polygon& polygon);
  static Init fromPoints(const PointPtr& fromCorner, const PointPtr& toCorner);
  static Init fromLines(const std::vector<LinePtr>& inputLines);

  static constexpr bool USE_BOUNDING_OCTAGON_FOR_OFFSET_SHAPES = true;

  // Lazily computed caches (Java transient fields), each filled once, thread-safely.
  // initialFloatCorners_ holds the corners Java precalculates in the Line[] constructor.
  std::vector<std::optional<FloatPoint>> initialFloatCorners_;
  mutable datastructures::OnceFlag floatCornersOnce_;
  mutable std::vector<FloatPoint> precalculatedFloatCorners_;
  mutable datastructures::OnceFlag cornersOnce_;
  mutable std::vector<PointPtr> precalculatedCorners_;
  mutable datastructures::OnceFlag boxOnce_;
  mutable IntBoxPtr precalculatedBoundingBox_;
};

}  // namespace freerouting::geometry::planar
