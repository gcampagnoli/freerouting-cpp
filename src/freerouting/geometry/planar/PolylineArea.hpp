#pragma once
// Port of app.freerouting.geometry.planar.PolylineArea

#include "freerouting/datastructures/Stoppable.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <mutex>
#include <optional>
#include <vector>

namespace freerouting::geometry::planar {

/// Area bounded by a polyline shape, with polyline shapes as holes.
class PolylineArea final : public virtual Area {
 public:
  const PolylineShapePtr borderShape;
  const std::vector<PolylineShapePtr> holeArr;

  PolylineArea(PolylineShapePtr borderShape, std::vector<PolylineShapePtr> holeArr);

  static PolylineAreaPtr make(PolylineShapePtr borderShape, std::vector<PolylineShapePtr> holes) {
    return std::make_shared<const PolylineArea>(std::move(borderShape), std::move(holes));
  }

  PolylineAreaPtr selfPolylineArea() const { return as<PolylineArea>(selfArea()); }

  int dimension() const override;
  bool isBounded() const override;
  bool isEmpty() const override;
  bool isContainedIn(const IntBox& box) const override;

  PolylineShapePtr getBorder() const { return borderShape; }
  ShapePtr getBorderImpl() const override;
  const std::vector<PolylineShapePtr>& holes() const { return holeArr; }
  std::vector<ShapePtr> getHoles() const override;

  IntBoxPtr boundingBox() const override;
  IntOctagonPtr boundingOctagon() const override;

  bool contains(const FloatPoint& point) const override;
  bool contains(const Point& point) const override;

  FloatPoint nearestPointApprox(const FloatPoint& fromPoint) const override;

  PolylineAreaPtr translateBy(const Vector& vector) const;
  AreaPtr translateByImpl(const Vector& vector) const override { return translateBy(vector); }

  std::vector<FloatPoint> cornerApproxArr() const override;

  /// Reuses the cached convex pieces of source if border and holes are equal.
  void reuseConvexPiecesOf(const PolylineArea& source) const;

  std::vector<TileShapePtr> splitToConvex() const override { return splitToConvex(nullptr); }
  /// Convex pieces; empty if the split failed or was stopped (Java returns null; not cached).
  std::vector<TileShapePtr> splitToConvex(const datastructures::Stoppable* stoppableThread) const;

  PolylineAreaPtr turn90Degree(int factor, const IntPoint& pole) const;
  AreaPtr turn90DegreeImpl(int factor, const IntPoint& pole) const override {
    return turn90Degree(factor, pole);
  }
  PolylineAreaPtr rotateApprox(double angle, const FloatPoint& pole) const;
  AreaPtr rotateApproxImpl(double angle, const FloatPoint& pole) const override {
    return rotateApprox(angle, pole);
  }
  PolylineAreaPtr mirrorVertical(const IntPoint& pole) const;
  AreaPtr mirrorVerticalImpl(const IntPoint& pole) const override { return mirrorVertical(pole); }
  PolylineAreaPtr mirrorHorizontal(const IntPoint& pole) const;
  AreaPtr mirrorHorizontalImpl(const IntPoint& pole) const override {
    return mirrorHorizontal(pole);
  }

 private:
  mutable std::mutex convexMutex_;
  mutable std::optional<std::vector<TileShapePtr>> precalculatedConvexPieces_;
};

}  // namespace freerouting::geometry::planar
