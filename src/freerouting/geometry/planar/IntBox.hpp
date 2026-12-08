#pragma once
// Port of app.freerouting.geometry.planar.IntBox

#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/RegularTileShape.hpp"

#include <string>
#include <vector>

namespace freerouting::geometry::planar {

/// Orthogonal rectangle in the plane with integer coordinates.
class IntBox final : public RegularTileShape {
 public:
  const IntBox* asIntBox() const override { return this; }
  /// Standard implementation of an empty box.
  static const IntBoxPtr& EMPTY();

  /// Lower left corner.
  const IntPointPtr ll;
  /// Upper right corner.
  const IntPointPtr ur;

  IntBox(IntPointPtr ll, IntPointPtr ur) : ll(std::move(ll)), ur(std::move(ur)) {}
  IntBox(int lowerLeftX, int lowerLeftY, int upperRightX, int upperRightY);

  static IntBoxPtr make(int llx, int lly, int urx, int ury) {
    return std::make_shared<const IntBox>(llx, lly, urx, ury);
  }

  IntBoxPtr selfBox() const { return as<IntBox>(selfArea()); }

  std::string toString() const;

  bool isIntOctagon() const override { return true; }
  bool isEmpty() const override { return ll->x > ur->x || ll->y > ur->y; }
  int borderLineCount() const override { return 4; }

  int width() const { return ur->x - ll->x; }
  int height() const { return ur->y - ll->y; }

  double maxWidth() const override;
  double minWidth() const override;
  double area() const override;
  double circumference() const override;

  PointPtr corner(int no) const override;
  /// Typed corner (Java returns IntPoint).
  IntPointPtr cornerInt(int no) const;

  int dimension() const override;

  using TileShape::containsInside;
  /// True if point is strictly inside the box.
  bool containsInside(const IntPoint& point) const;

  bool isIntBox() const override { return true; }
  TileShapePtr simplifyImpl() const override { return selfTile(); }

  using TileShape::nearestPoint;
  /// Nearest point of the box to fromPoint.
  FloatPoint nearestPoint(const FloatPoint& fromPoint) const;

  /// The (at most 2) nearest projections of point onto the border lines.
  std::vector<IntPointPtr> nearestBorderProjections(const IntPoint& point,
                                                    int maxResultPoints) const;

  double distance(const FloatPoint& fromPoint) const override;

  /// Distance to other with weighted horizontal/vertical components.
  double weightedDistance(const IntBox& other, double horizontalWeight,
                          double verticalWeight) const;

  IntBoxPtr boundingBox() const override { return selfBox(); }
  int getId() const override;
  IntOctagonPtr boundingOctagon() const override;
  bool isBounded() const override { return true; }
  TileShapePtr boundingTile() const override { return selfTile(); }
  bool cornerIsBounded(int no) const override { return true; }

  using RegularTileShape::unionWith;
  IntBoxPtr unionWith(const IntBox& other) const;
  IntOctagonPtr unionWith(const IntOctagon& other) const;
  RegularTileShapePtr unionImpl(const RegularTileShape& other) const override;
  RegularTileShapePtr unionImpl(const IntBox& other) const override;
  RegularTileShapePtr unionImpl(const IntOctagon& other) const override;

  using TileShape::intersection;
  IntBoxPtr intersection(const IntBox& other) const;
  IntOctagonPtr intersection(const IntOctagon& other) const;
  SimplexPtr intersection(const Simplex& other) const;
  TileShapePtr intersectionImpl(const TileShape& other) const override;
  TileShapePtr intersectionImpl(const IntBox& other) const override;
  TileShapePtr intersectionImpl(const IntOctagon& other) const override;
  TileShapePtr intersectionImpl(const Simplex& other) const override;

  using TileShape::intersects;
  bool intersects(const Shape& other) const override;
  bool intersects(const IntBox& other) const override;
  bool intersects(const IntOctagon& other) const override;
  bool intersects(const Simplex& other) const override;
  bool intersects(const Circle& other) const override;

  /// True if the interiors of this box and other intersect.
  bool overlaps(const IntBox& other) const;

  using RegularTileShape::contains;
  bool contains(const RegularTileShape& other) const override;

  RegularTileShapePtr boundingShapeImpl(const ShapeBoundingDirections& dirs) const override;

  IntOctagonPtr enlarge(double offset) const;
  ShapePtr enlargeImpl(double offset) const override;

  IntBoxPtr translateBy(const Vector& relCoor) const;
  AreaPtr translateByImpl(const Vector& relCoor) const override { return translateBy(relCoor); }

  IntBoxPtr turn90Degree(int factor, const IntPoint& pole) const;
  AreaPtr turn90DegreeImpl(int factor, const IntPoint& pole) const override {
    return turn90Degree(factor, pole);
  }

  LinePtr borderLine(int no) const override;
  int borderLineIndex(const Line& line) const override;

  IntBoxPtr offset(double dist) const;
  ConvexShapePtr offsetImpl(double dist) const override { return offset(dist); }

  IntBoxPtr horizontalOffset(double dist) const;
  IntBoxPtr verticalOffset(double dist) const;

  using TileShape::shrink;
  /// Shrinks the box by width on each side (keeps at least the centre line).
  IntBoxPtr shrink(int width) const;

  Side compare(const RegularTileShape& other, int edgeIndex) const override;
  Side compare(const IntBox& other, int edgeIndex) const override;
  Side compare(const IntOctagon& other, int edgeIndex) const override;

  IntOctagonPtr toIntOctagon() const;
  SimplexPtr toSimplex() const override;

  bool isContainedIn(const IntBox& other) const override;
  bool isContainedIn(const IntOctagon& other) const override;

  /// True if other is contained in the interior of this box.
  bool containsInInterior(const IntBox& other) const;

  /// The part of fromBox nearest to this box.
  IntBoxPtr nearestPart(const IntBox& fromBox) const;

  /// Typed variant of divideIntoSections (Java returns IntBox[]).
  std::vector<IntBoxPtr> divideIntoSections(double maxSectionWidth) const;
  std::vector<TileShapePtr> divideIntoSectionsImpl(double maxSectionWidth) const override;

  using TileShape::cutout;
  std::vector<TileShapePtr> cutout(const TileShape& shape) const override;
  std::vector<TileShapePtr> cutoutFrom(const IntBox& d) const override;
  std::vector<TileShapePtr> cutoutFrom(const Simplex& simplex) const override;
  std::vector<TileShapePtr> cutoutFrom(const IntOctagon& oct) const override;
};

}  // namespace freerouting::geometry::planar
