#pragma once
// Port of app.freerouting.geometry.planar.TileShape

#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"

#include <array>
#include <optional>
#include <vector>

namespace freerouting::geometry::planar {

/// Abstract class with functions for convex shapes whose borders consist of straight lines.
class TileShape : public PolylineShape, public virtual ConvexShape {
 public:
  const TileShape* asTileShape() const override { return this; }
  /// Creates a normalised TileShape from an array of lines (the shape lies on the right of all).
  static TileShapePtr getInstance(const std::vector<LinePtr>& lines);
  /// Creates a TileShape from the corners of a convex polygon (counterclockwise).
  static TileShapePtr getInstance(const std::vector<PointPtr>& convexPolygon);
  /// Creates a half plane from a line.
  static TileShapePtr getInstance(const LinePtr& line);
  /// Creates a normalised IntOctagon.
  static IntOctagonPtr getInstance(int lx, int ly, int rx, int uy, int ulx, int lrx, int llx,
                                   int urx);
  /// Creates an IntOctagon from a box.
  static IntOctagonPtr getInstance(int lowerLeftX, int lowerLeftY, int upperRightX,
                                   int upperRightY);
  /// Smallest box containing point.
  static IntBoxPtr getInstance(const Point& point);

  /// Intersection of this shape with other, simplified.
  TileShapePtr intersectionWithSimplify(const TileShape& other) const;

  /// Converts the shape to the simplest class (IntBox, IntOctagon, Simplex).
  TileShapePtr simplify() const { return simplifyImpl(); }
  virtual TileShapePtr simplifyImpl() const = 0;

  virtual int getId() const = 0;
  virtual bool isIntBox() const = 0;
  virtual bool isIntOctagon() const = 0;

  /// Intersection with other.
  TileShapePtr intersection(const TileShape& other) const { return intersectionImpl(other); }
  TileShapePtr intersection(const Simplex& other) const { return intersectionImpl(other); }
  TileShapePtr intersection(const IntOctagon& other) const { return intersectionImpl(other); }
  TileShapePtr intersection(const IntBox& other) const { return intersectionImpl(other); }
  virtual TileShapePtr intersectionImpl(const TileShape& other) const = 0;
  virtual TileShapePtr intersectionImpl(const Simplex& other) const = 0;
  virtual TileShapePtr intersectionImpl(const IntOctagon& other) const = 0;
  virtual TileShapePtr intersectionImpl(const IntBox& other) const = 0;

  /// Index of the border line equal to line, -1 if none.
  virtual int borderLineIndex(const Line& line) const = 0;

  /// Converts the shape to a Simplex.
  virtual SimplexPtr toSimplex() const = 0;

  double area() const override;
  bool isOutside(const Point& point) const override;

  bool contains(const Point& point) const override { return !isOutside(point); }
  bool contains(const FloatPoint& point) const override { return contains(point, 0); }
  /// True if point is inside with the given tolerance.
  bool contains(const FloatPoint& point, double tolerance) const;
  /// True if all corners of other are contained in this shape.
  bool contains(const TileShape& other) const;

  bool containsInside(const Point& point) const override;

  /// ON_THE_RIGHT if point is inside, ON_THE_LEFT if outside, COLLINEAR if on the border.
  Side sideOfBorder(const FloatPoint& point, double tolerance) const;

  /// Index of a border line containing point, -1 if point is not on the border.
  int containsOnBorderLineNo(const Point& point) const;
  bool containsOnBorder(const Point& point) const override {
    return containsOnBorderLineNo(point) >= 0;
  }

  /// True if the approximated corners of other are inside this shape.
  bool containsApprox(const TileShape& other) const;

  double distance(const FloatPoint& point) const override;
  double borderDistance(const FloatPoint& point) const override;
  double smallestRadius() const override;

  /// Nearest point to fromPoint in this shape (fromPoint itself if inside).
  PointPtr nearestPoint(const PointPtr& fromPoint) const;
  FloatPoint nearestPointApprox(const FloatPoint& fromPoint) const override;

  /// Nearest point on the border; nullptr if the shape has no border lines.
  PointPtr nearestBorderPoint(const Point& fromPoint) const;

  /// Approximate nearest border point (Java returns null when there is none).
  std::optional<FloatPoint> nearestBorderPointApprox(const FloatPoint& fromPoint) const;

  /// The count nearest border points, sorted by distance. Java pads the array with nulls when
  /// fewer points exist; here the result is simply shorter.
  std::vector<FloatPoint> nearestBorderPointsApprox(const FloatPoint& fromPoint, int count) const;

  int indexOfNearestCorner(const Point& fromPoint) const;

  /// Segment from corner 0 to the opposite corner; nullopt if empty.
  std::optional<FloatLine> diagonalCornerSegment() const;

  /// Translations that move shape just outside of this shape, shortest first.
  std::vector<FloatPoint> nearestRelativeOutsideLocations(const TileShape& shape, int count) const;

  ConvexShapePtr shrinkImpl(double offset) const override;

  /// Approximate length of the shape (distance between the two farthest border lines).
  double length() const;

  /// Indices {sideNo1, sideNo2} of touching border lines of this and other; empty if none.
  std::vector<int> touchingSides(const TileShape& other) const;

  /// Smallest distance of the corners to line if the shape is on the left; -1 otherwise.
  double distanceToTheLeft(const Line& line) const;

  /// Side of line on which this shape lies; COLLINEAR if line intersects the shape.
  Side sideOf(const Line& line) const;

  TileShapePtr turn90Degree(int factor, const IntPoint& pole) const {
    return as<TileShape>(turn90DegreeImpl(factor, pole));
  }
  TileShapePtr rotateApprox(double angle, const FloatPoint& pole) const {
    return as<TileShape>(rotateApproxImpl(angle, pole));
  }
  TileShapePtr mirrorVertical(const IntPoint& pole) const {
    return as<TileShape>(mirrorVerticalImpl(pole));
  }
  TileShapePtr mirrorHorizontal(const IntPoint& pole) const {
    return as<TileShape>(mirrorHorizontalImpl(pole));
  }
  using PolylineShape::translateBy;

  AreaPtr turn90DegreeImpl(int factor, const IntPoint& pole) const override;
  AreaPtr rotateApproxImpl(double angle, const FloatPoint& pole) const override;
  AreaPtr mirrorVerticalImpl(const IntPoint& pole) const override;
  AreaPtr mirrorHorizontalImpl(const IntPoint& pole) const override;

  /// Index of the border line first hit by the ray from point in direction; -1 if none.
  int intersectingBorderLineNo(const PointPtr& point, const Direction& direction) const;

  /// Cuts shape out of this shape; returns the remaining convex pieces.
  virtual std::vector<TileShapePtr> cutout(const TileShape& shape) const = 0;
  std::vector<PolylinePtr> cutout(const Polyline& polyline) const override;

  /// Pairs {polyline line index, border line index} where polyline enters/leaves this shape.
  std::vector<std::array<int, 2>> entrancePoints(const Polyline& polyline) const;

  std::vector<TileShapePtr> splitToConvex() const override;

  /// Splits the shape into count slices along the longer side of the bounding box.
  std::vector<TileShapePtr> splitIntoSlices(int count) const;

  static constexpr int MAX_TIGHT_OCTAGON_SPLIT_DEPTH = 12;

  /// Splits convex shapes until each piece is well approximated by its bounding octagon.
  static std::vector<TileShapePtr> splitToTightOctagons(
      const std::vector<TileShapePtr>& convexShapes, double tolerance);

  /// Maximal distance of the bounding octagon corners to this shape.
  double boundingOctagonExcess() const;

  /// Divides the shape into sections of width at most maxSectionWidth (IntBox overrides it).
  std::vector<TileShapePtr> divideIntoSections(double maxSectionWidth) const {
    return divideIntoSectionsImpl(maxSectionWidth);
  }
  virtual std::vector<TileShapePtr> divideIntoSectionsImpl(double maxSectionWidth) const;

  /// True if the segment intersects the interior of this shape.
  bool isIntersectedInteriorBy(const LineSegment& lineSegment) const;
  bool isIntersectedInteriorBy(const Point& startPoint, const Point& endPoint,
                               const Line& line) const;

  virtual std::vector<TileShapePtr> cutoutFrom(const IntBox& shape) const = 0;
  virtual std::vector<TileShapePtr> cutoutFrom(const IntOctagon& shape) const = 0;
  virtual std::vector<TileShapePtr> cutoutFrom(const Simplex& shape) const = 0;

  TileShapePtr selfTile() const { return as<TileShape>(selfArea()); }

 private:
  static void addTightOctagonPieces(const TileShapePtr& shape, double tolerance, int depth,
                                    std::vector<TileShapePtr>& pieces);
};

}  // namespace freerouting::geometry::planar
