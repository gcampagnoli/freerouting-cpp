#pragma once
// Port of app.freerouting.geometry.planar.Simplex

#include "freerouting/datastructures/OnceFlag.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"

#include <mutex>
#include <vector>

namespace freerouting::geometry::planar {

/// Convex shape defined as the intersection of half-planes. A half-plane is the region on the
/// right of a directed line. The lines are sorted by direction.
class Simplex final : public TileShape {
 public:
  const Simplex* asSimplex() const override { return this; }
  /// Empty simplex (no lines).
  static const SimplexPtr& EMPTY();

  explicit Simplex(std::vector<LinePtr> lines);

  static SimplexPtr make(std::vector<LinePtr> lines) {
    return std::make_shared<const Simplex>(std::move(lines));
  }

  /// Creates a normalised simplex from lines (sorted, redundant lines removed).
  static SimplexPtr getInstance(const std::vector<LinePtr>& lines);

  SimplexPtr selfSimplex() const;

  bool isEmpty() const override { return lines_.empty(); }
  TileShapePtr simplifyImpl() const override;
  int getId() const override;
  bool cornerIsBounded(int cornerIndex) const override;
  bool isBounded() const override;
  int borderLineCount() const override { return static_cast<int>(lines_.size()); }

  PointPtr corner(int cornerIndex) const override;
  FloatPoint cornerApprox(int cornerIndex) const override;
  std::vector<FloatPoint> cornerApproxArr() const override;

  /// The border line edgeIndex; nullptr if the simplex is empty.
  LinePtr borderLine(int edgeIndex) const override;

  int dimension() const override;
  double maxWidth() const override;
  double minWidth() const override;

  bool isIntBox() const override;
  bool isIntOctagon() const override;

  /// Converts to an IntOctagon; nullptr if this is not an octagon.
  IntOctagonPtr toIntOctagon() const;

  SimplexPtr translateBy(const Vector& vector) const;
  AreaPtr translateByImpl(const Vector& vector) const override { return translateBy(vector); }

  IntBoxPtr boundingBox() const override;
  /// Bounding octagon; nullptr if the corners exceed Limits::CRIT_INT.
  IntOctagonPtr boundingOctagon() const override;
  TileShapePtr boundingTile() const override { return selfTile(); }
  RegularTileShapePtr boundingShapeImpl(const ShapeBoundingDirections& dirs) const override;

  SimplexPtr offset(double width) const;
  ConvexShapePtr offsetImpl(double width) const override { return offset(width); }

  SimplexPtr enlarge(double offset) const;
  ShapePtr enlargeImpl(double offset) const override { return enlarge(offset); }

  using PolylineShape::indexOfRightMostCorner;
  int indexOfRightMostCorner(const Point& fromPoint) const;

  using TileShape::intersection;
  SimplexPtr intersection(const IntBox& box) const;
  SimplexPtr intersection(const IntOctagon& other) const;
  SimplexPtr intersection(const Simplex& other) const;
  TileShapePtr intersectionImpl(const TileShape& other) const override;
  TileShapePtr intersectionImpl(const Simplex& other) const override { return intersection(other); }
  TileShapePtr intersectionImpl(const IntOctagon& other) const override {
    return intersection(other);
  }
  TileShapePtr intersectionImpl(const IntBox& other) const override { return intersection(other); }

  using TileShape::intersects;
  bool intersects(const Shape& other) const override;
  bool intersects(const Simplex& other) const override;
  bool intersects(const IntBox& box) const override;
  bool intersects(const IntOctagon& octagon) const override;
  bool intersects(const Circle& circle) const override;

  int borderLineIndex(const Line& line) const override;

  /// Simplex without the border line no (this if no is out of range).
  SimplexPtr removeBorderLine(int no) const;

  SimplexPtr toSimplex() const override { return selfSimplex(); }

  using TileShape::cutout;
  std::vector<TileShapePtr> cutout(const TileShape& shape) const override;
  /// Java returns null when this simplex is not 2-dimensional; here the result is empty.
  std::vector<TileShapePtr> cutoutFrom(const Simplex& outerSimplex) const override;
  std::vector<TileShapePtr> cutoutFrom(const IntOctagon& oct) const override;
  std::vector<TileShapePtr> cutoutFrom(const IntBox& box) const override;

  /// Removes lines that do not contribute to the border.
  SimplexPtr removeRedundantLines() const;

  const std::vector<LinePtr>& lines() const { return lines_; }

 private:
  /// Division lines at the inner corner; empty if none (Java returns null).
  std::vector<LinePtr> calcDivisionLines(int innerCornerNo, const Simplex& outerSimplex) const;
  int clampIndex(int index, const char* lowMsg, const char* highMsg) const;

  const std::vector<LinePtr> lines_;

  // Lazily computed caches (Java transient fields). Each is filled once, thread-safely.
  mutable datastructures::OnceFlag cornersOnce_;
  mutable std::vector<PointPtr> precalculatedCorners_;
  mutable datastructures::OnceFlag floatCornersOnce_;
  mutable std::vector<FloatPoint> precalculatedFloatCorners_;
  mutable datastructures::OnceFlag boxOnce_;
  mutable IntBoxPtr precalculatedBoundingBox_;
  mutable datastructures::OnceFlag octOnce_;
  mutable IntOctagonPtr precalculatedBoundingOctagon_;
};

}  // namespace freerouting::geometry::planar
