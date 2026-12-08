#pragma once
// Port of app.freerouting.geometry.planar.PolygonShape

#include "freerouting/datastructures/OnceFlag.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"

#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::geometry::planar {

/// Shape described by a closed polygon of corner points (counterclockwise, starting at the
/// lowest-left corner). Not necessarily convex.
class PolygonShape final : public PolylineShape {
 public:
  const std::vector<PointPtr> corners;

  explicit PolygonShape(const Polygon& polygon);
  explicit PolygonShape(const std::vector<PointPtr>& corners);

  template <class Arg>
  static PolygonShapePtr make(Arg&& arg) {
    return std::make_shared<const PolygonShape>(std::forward<Arg>(arg));
  }

  PolygonShapePtr selfPolygonShape() const;

  /// Corner no; nullptr if out of range.
  PointPtr corner(int no) const override;
  int borderLineCount() const override { return static_cast<int>(corners.size()); }
  bool cornerIsBounded(int no) const override { return true; }

  bool intersects(const Shape& shape) const override;
  bool intersects(const Circle& circle) const override;
  bool intersects(const Simplex& simplex) const override;
  bool intersects(const IntOctagon& oct) const override;
  bool intersects(const IntBox& box) const override;

  /// Not implemented in Java (returns null); empty here.
  std::vector<PolylinePtr> cutout(const Polyline& polyline) const override;

  /// Not implemented in Java for offset != 0 (returns null); nullptr here.
  PolygonShapePtr enlarge(double offset) const;
  ShapePtr enlargeImpl(double offset) const override { return enlarge(offset); }

  double borderDistance(const FloatPoint& point) const override;
  double smallestRadius() const override;

  bool contains(const FloatPoint& point) const override;
  bool contains(const Point& point) const override { return !isOutside(point); }
  bool containsInside(const Point& point) const override;
  bool isOutside(const Point& point) const override;
  bool containsOnBorder(const Point& point) const override;

  /// Not implemented in Java (warns, returns 0).
  double distance(const FloatPoint& point) const override;

  PolygonShapePtr translateBy(const Vector& vector) const;
  AreaPtr translateByImpl(const Vector& vector) const override { return translateBy(vector); }

  RegularTileShapePtr boundingShapeImpl(const ShapeBoundingDirections& dirs) const override;
  IntBoxPtr boundingBox() const override;
  IntOctagonPtr boundingOctagon() const override;

  bool isConvex() const;
  PolygonShapePtr convexHull() const;
  TileShapePtr boundingTile() const override;

  double area() const override;
  int dimension() const override;
  bool isBounded() const override { return true; }
  bool isEmpty() const override { return corners.empty(); }

  /// Border line no; nullptr if out of range.
  LinePtr borderLine(int no) const override;

  FloatPoint nearestPointApprox(const FloatPoint& fromPoint) const override;

  PolygonShapePtr turn90Degree(int factor, const IntPoint& pole) const;
  AreaPtr turn90DegreeImpl(int factor, const IntPoint& pole) const override {
    return turn90Degree(factor, pole);
  }
  PolygonShapePtr rotateApprox(double angle, const FloatPoint& pole) const;
  AreaPtr rotateApproxImpl(double angle, const FloatPoint& pole) const override {
    return rotateApprox(angle, pole);
  }
  PolygonShapePtr mirrorVertical(const IntPoint& pole) const;
  AreaPtr mirrorVerticalImpl(const IntPoint& pole) const override { return mirrorVertical(pole); }
  PolygonShapePtr mirrorHorizontal(const IntPoint& pole) const;
  AreaPtr mirrorHorizontalImpl(const IntPoint& pole) const override {
    return mirrorHorizontal(pole);
  }

  /// Reuses the cached convex pieces of source if it has the same corners.
  void reuseConvexPiecesOf(const PolygonShape& source) const;

  /// Convex pieces of this polygon (cached). Java returns null when the split fails; the result
  /// is then empty here (and not cached, as in Java).
  std::vector<TileShapePtr> splitToConvex() const override;

 private:
  static std::vector<PointPtr> normalizeCorners(const Polygon& polygon);
  /// Recursive split; nullopt if a division point was not found (Java returns null).
  std::optional<std::vector<PolygonShapePtr>> splitToConvexRecu() const;

  struct DivisionPoint {
    int cornerNoAfterProjection;
    std::optional<FloatPoint> projection;
  };
  DivisionPoint divisionPoint(int concaveCornerNo) const;

  mutable datastructures::OnceFlag boxOnce_;
  mutable IntBoxPtr precalculatedBoundingBox_;
  mutable datastructures::OnceFlag octOnce_;
  mutable IntOctagonPtr precalculatedBoundingOctagon_;
  mutable std::mutex convexMutex_;
  mutable std::optional<std::vector<TileShapePtr>> precalculatedConvexPieces_;
};

}  // namespace freerouting::geometry::planar
