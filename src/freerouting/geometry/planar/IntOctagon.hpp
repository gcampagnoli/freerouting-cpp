#pragma once
// Port of app.freerouting.geometry.planar.IntOctagon

#include "freerouting/datastructures/OnceFlag.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/OctagonBounds.hpp"
#include "freerouting/geometry/planar/RegularTileShape.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"

#include <mutex>
#include <string>
#include <vector>

namespace freerouting::geometry::planar {

/// Convex shape whose border lines are horizontal, vertical or diagonal (45 degree).
class IntOctagon final : public RegularTileShape {
 public:
  const IntOctagon* asIntOctagon() const override { return this; }
  /// Reusable instance of an empty octagon.
  static const IntOctagonPtr& EMPTY();

  /// x coordinate of the left border line
  const int leftX;
  /// x coordinate of the right border line
  const int rightX;
  /// y coordinate of the lower border line
  const int bottomY;
  /// y coordinate of the upper border line
  const int topY;
  /// x axis intersection of the lower left border line
  const int lowerLeftDiagonalX;
  /// x axis intersection of the upper right border line
  const int upperRightDiagonalX;
  /// x axis intersection of the upper left border line
  const int upperLeftDiagonalX;
  /// x axis intersection of the lower right border line
  const int lowerRightDiagonalX;

  IntOctagon(int leftX, int bottomY, int rightX, int topY, int upperLeftDiagonalX,
             int lowerRightDiagonalX, int lowerLeftDiagonalX, int upperRightDiagonalX);

  static IntOctagonPtr make(int leftX, int bottomY, int rightX, int topY, int upperLeftDiagonalX,
                            int lowerRightDiagonalX, int lowerLeftDiagonalX,
                            int upperRightDiagonalX) {
    return std::make_shared<const IntOctagon>(leftX, bottomY, rightX, topY, upperLeftDiagonalX,
                                              lowerRightDiagonalX, lowerLeftDiagonalX,
                                              upperRightDiagonalX);
  }

  IntOctagonPtr selfOct() const { return as<IntOctagon>(selfArea()); }

  bool isEmpty() const override;
  bool isIntOctagon() const override { return true; }
  bool isBounded() const override { return true; }
  bool cornerIsBounded(int no) const override { return true; }
  IntBoxPtr boundingBox() const override;
  IntOctagonPtr boundingOctagon() const override { return selfOct(); }
  TileShapePtr boundingTile() const override { return selfTile(); }
  int dimension() const override;

  PointPtr corner(int no) const override;
  IntPointPtr cornerInt(int no) const;
  int getId() const override;
  int cornerY(int no) const;
  int cornerX(int no) const;
  double area() const override;
  int borderLineCount() const override { return 8; }
  LinePtr borderLine(int no) const override;

  IntOctagonPtr translateBy(const Vector& relCoor) const;
  AreaPtr translateByImpl(const Vector& relCoor) const override { return translateBy(relCoor); }

  double maxWidth() const override;
  double minWidth() const override;

  IntOctagonPtr offset(double distance) const;
  ConvexShapePtr offsetImpl(double distance) const override { return offset(distance); }

  IntOctagonPtr enlarge(double offset) const { return this->offset(offset); }
  ShapePtr enlargeImpl(double offset) const override { return enlarge(offset); }

  using RegularTileShape::contains;
  bool contains(const RegularTileShape& other) const override;
  bool contains(const FloatPoint& point) const override;

  using RegularTileShape::unionWith;
  IntOctagonPtr unionWith(const IntOctagon& other) const;
  IntOctagonPtr unionWith(const IntBox& other) const;
  RegularTileShapePtr unionImpl(const RegularTileShape& other) const override;
  RegularTileShapePtr unionImpl(const IntBox& other) const override { return unionWith(other); }
  RegularTileShapePtr unionImpl(const IntOctagon& other) const override {
    return unionWith(other);
  }

  using TileShape::intersection;
  IntOctagonPtr intersection(const IntOctagon& other) const;
  IntOctagonPtr intersection(const IntBox& other) const;
  SimplexPtr intersection(const Simplex& other) const;
  TileShapePtr intersectionImpl(const TileShape& other) const override;
  TileShapePtr intersectionImpl(const Simplex& other) const override;
  TileShapePtr intersectionImpl(const IntOctagon& other) const override {
    return intersection(other);
  }
  TileShapePtr intersectionImpl(const IntBox& other) const override { return intersection(other); }

  /// Normalises the octagon so that all border lines touch the shape; EMPTY() if empty.
  IntOctagonPtr normalize() const;
  bool isNormalized() const;

  SimplexPtr toSimplex() const override;

  RegularTileShapePtr boundingShapeImpl(const ShapeBoundingDirections& dirs) const override;

  /// Side of the point (x, y) relative to the border line borderLineNo.
  Side sideOfBorderLine(int x, int y, int borderLineNo) const;

  bool isContainedIn(const IntBox& box) const override;
  bool isContainedIn(const IntOctagon& other) const override;

  using TileShape::intersects;
  bool intersects(const Shape& other) const override;
  bool intersects(const IntBox& other) const override;
  bool intersects(const IntOctagon& other) const override { return bounds().intersects(other.bounds()); }
  bool intersects(const Simplex& other) const override;
  bool intersects(const Circle& other) const override;

  /// True if the interiors of this octagon and other intersect.
  bool overlaps(const IntOctagon& other) const { return bounds().overlaps(other.bounds()); }

  /// Port only: the border values as a plain value (see OctagonBounds).
  OctagonBounds bounds() const {
    return {leftX, rightX, bottomY, topY, lowerLeftDiagonalX, upperRightDiagonalX, upperLeftDiagonalX,
            lowerRightDiagonalX};
  }

  int leftXValue(int y) const;
  int rightXValue(int y) const;
  int lowerYValue(int x) const;
  int upperYValue(int x) const;

  Side compare(const RegularTileShape& other, int edgeIndex) const override;
  Side compare(const IntOctagon& other, int edgeIndex) const override;
  Side compare(const IntBox& other, int edgeIndex) const override;

  int borderLineIndex(const Line& line) const override;

  /// Intersection of the ray from point in direction dir with the border.
  IntPointPtr borderPoint(const IntPoint& point, FortyfiveDegreeDirection dir) const;

  /// The nearest border points in the 8 directions, sorted by distance.
  std::vector<IntPointPtr> nearestBorderProjections(const IntPoint& point,
                                                    int maxResultPoints) const;

  /// Side of point relative to the border line lineIndex with tolerance.
  Side borderLineSideOf(const FloatPoint& point, int lineIndex, double tolerance) const;

  bool isIntBox() const override;
  TileShapePtr simplifyImpl() const override;

  using TileShape::cutout;
  std::vector<TileShapePtr> cutout(const TileShape& shape) const override;
  std::vector<TileShapePtr> cutoutFrom(const IntBox& d) const override;
  std::vector<TileShapePtr> cutoutFrom(const IntOctagon& d) const override;
  std::vector<TileShapePtr> cutoutFrom(const Simplex& simplex) const override;

  std::string toString() const;

 private:
  mutable datastructures::OnceFlag simplexOnce_;
  mutable SimplexPtr precalculatedToSimplex_;
};

}  // namespace freerouting::geometry::planar
