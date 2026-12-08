#pragma once
// Port of app.freerouting.geometry.planar.Area (Java interface)
//
// Covariant return types: Java subclasses narrow the return type of methods such as
// translateBy (Area -> PolylineShape -> IntBox). shared_ptr cannot be covariant, so each such
// method is split into
//   - a public virtual `<name>Impl` returning the widest pointer type, and
//   - a public non-virtual `<name>` in every class that narrows it, returning the narrowed type.
// Callers use `<name>` exactly like in Java; implementations override `<name>Impl`.

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <vector>

namespace freerouting::geometry::planar {

/// An Area is a not necessarily simply connected Shape (a border with holes).
class Area : public std::enable_shared_from_this<Area> {
 public:
  virtual ~Area() = default;

  // Type queries used by fastCast (FastCast.hpp) instead of dynamic_cast: the shape classes use
  // virtual inheritance, where dynamic_cast walks the class hierarchy comparing type names.
  // Each returns this area as the named class or nullptr, exactly like dynamic_cast.
  virtual const TileShape* asTileShape() const { return nullptr; }
  virtual const IntOctagon* asIntOctagon() const { return nullptr; }
  virtual const IntBox* asIntBox() const { return nullptr; }
  virtual const Simplex* asSimplex() const { return nullptr; }

  /// True if the area contains no point.
  virtual bool isEmpty() const = 0;

  /// True if the area is contained in a sufficiently large box.
  virtual bool isBounded() const = 0;

  /// 2 for areas with nonempty interior, 1 for line segments, 0 for points, -1 for empty.
  virtual int dimension() const = 0;

  /// True if this area is contained in box.
  virtual bool isContainedIn(const IntBox& box) const = 0;

  /// The border of this area.
  ShapePtr getBorder() const { return getBorderImpl(); }
  virtual ShapePtr getBorderImpl() const = 0;

  /// The holes of this area.
  virtual std::vector<ShapePtr> getHoles() const = 0;

  /// Smallest surrounding IntBox.
  virtual IntBoxPtr boundingBox() const = 0;

  /// Smallest surrounding IntOctagon.
  virtual IntOctagonPtr boundingOctagon() const = 0;

  virtual bool contains(const FloatPoint& point) const = 0;
  virtual bool contains(const Point& point) const = 0;

  /// Approximation of the nearest point in this area to fromPoint.
  virtual FloatPoint nearestPointApprox(const FloatPoint& fromPoint) const = 0;

  AreaPtr turn90Degree(int factor, const IntPoint& pole) const {
    return turn90DegreeImpl(factor, pole);
  }
  virtual AreaPtr turn90DegreeImpl(int factor, const IntPoint& pole) const = 0;

  AreaPtr rotateApprox(double angle, const FloatPoint& pole) const {
    return rotateApproxImpl(angle, pole);
  }
  virtual AreaPtr rotateApproxImpl(double angle, const FloatPoint& pole) const = 0;

  AreaPtr translateBy(const Vector& vector) const { return translateByImpl(vector); }
  virtual AreaPtr translateByImpl(const Vector& vector) const = 0;

  AreaPtr mirrorHorizontal(const IntPoint& pole) const { return mirrorHorizontalImpl(pole); }
  virtual AreaPtr mirrorHorizontalImpl(const IntPoint& pole) const = 0;

  AreaPtr mirrorVertical(const IntPoint& pole) const { return mirrorVerticalImpl(pole); }
  virtual AreaPtr mirrorVerticalImpl(const IntPoint& pole) const = 0;

  /// Approximation of the corners of this area.
  virtual std::vector<FloatPoint> cornerApproxArr() const = 0;

  /// Division of this area into convex pieces.
  virtual std::vector<TileShapePtr> splitToConvex() const = 0;

  AreaPtr selfArea() const { return shared_from_this(); }
};

/// Downcast helper for shared pointers of the shape hierarchy (virtual bases need dynamic_cast).
template <class T, class U>
std::shared_ptr<const T> as(const std::shared_ptr<const U>& p) {
  return std::dynamic_pointer_cast<const T>(p);
}

}  // namespace freerouting::geometry::planar
