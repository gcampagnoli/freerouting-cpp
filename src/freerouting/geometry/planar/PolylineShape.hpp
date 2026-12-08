#pragma once
// Port of app.freerouting.geometry.planar.PolylineShape

#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/Shape.hpp"

#include <optional>
#include <vector>

namespace freerouting::geometry::planar {

/// A Shape whose border is a closed polyline (corners and border lines).
class PolylineShape : public virtual Shape {
 public:
  /// True if the corner with index no is not at infinity.
  virtual bool cornerIsBounded(int no) const = 0;
  virtual int borderLineCount() const = 0;
  virtual PointPtr corner(int no) const = 0;
  virtual LinePtr borderLine(int no) const = 0;

  PolylineShapePtr turn90Degree(int factor, const IntPoint& pole) const {
    return as<PolylineShape>(turn90DegreeImpl(factor, pole));
  }
  PolylineShapePtr rotateApprox(double angle, const FloatPoint& pole) const {
    return as<PolylineShape>(rotateApproxImpl(angle, pole));
  }
  PolylineShapePtr mirrorHorizontal(const IntPoint& pole) const {
    return as<PolylineShape>(mirrorHorizontalImpl(pole));
  }
  PolylineShapePtr mirrorVertical(const IntPoint& pole) const {
    return as<PolylineShape>(mirrorVerticalImpl(pole));
  }
  PolylineShapePtr translateBy(const Vector& vector) const {
    return as<PolylineShape>(translateByImpl(vector));
  }

  /// The corners that are not at infinity.
  std::vector<PointPtr> boundedCorners() const;

  virtual FloatPoint cornerApprox(int no) const;
  std::vector<FloatPoint> cornerApproxArr() const override;

  /// Index of the corner equal to point, -1 if none.
  int equalsCorner(const Point& point) const;

  double circumference() const override;
  FloatPoint centreOfGravity() const override;
  bool isContainedIn(const IntBox& box) const override;

  int indexOfLeftMostCorner(const FloatPoint& fromPoint) const;
  int indexOfRightMostCorner(const FloatPoint& fromPoint) const;

  /// Segment between the left-most and right-most corner seen from fromPoint; nullopt if empty.
  std::optional<FloatLine> polarLineSegment(const FloatPoint& fromPoint) const;

  int prevNo(int no) const { return no == 0 ? borderLineCount() - 1 : no - 1; }
  int nextNo(int no) const { return (no + 1) % borderLineCount(); }

  PolylineShapePtr getBorder() const { return as<PolylineShape>(getBorderImpl()); }
  ShapePtr getBorderImpl() const override { return selfShape(); }
  std::vector<ShapePtr> getHoles() const override { return {}; }

  using Shape::intersects;
  /// True if line intersects this shape.
  bool intersects(const Line& line) const;

  PointPtr leftMostCorner(const PointPtr& fromPoint) const;
  PointPtr rightMostCorner(const PointPtr& fromPoint) const;
};

}  // namespace freerouting::geometry::planar
