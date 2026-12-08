// Port of OrthogonalBoundingDirections, FortyfiveDegreeBoundingDirections and
// FortyfiveDegreeDirection
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"

namespace freerouting::geometry::planar {

const OrthogonalBoundingDirections& OrthogonalBoundingDirections::INSTANCE() {
  static const OrthogonalBoundingDirections instance;
  return instance;
}

RegularTileShapePtr OrthogonalBoundingDirections::bounds(const ConvexShape& shape) const {
  return shape.boundingShape(*this);
}
RegularTileShapePtr OrthogonalBoundingDirections::bounds(const IntBox& box) const {
  return as<RegularTileShape>(box.selfArea());
}
RegularTileShapePtr OrthogonalBoundingDirections::bounds(const IntOctagon& oct) const {
  return oct.boundingBox();
}
RegularTileShapePtr OrthogonalBoundingDirections::bounds(const Simplex& simplex) const {
  return simplex.boundingBox();
}
RegularTileShapePtr OrthogonalBoundingDirections::bounds(const Circle& circle) const {
  return circle.boundingBox();
}
RegularTileShapePtr OrthogonalBoundingDirections::bounds(const PolygonShape& polygon) const {
  return polygon.boundingBox();
}

const FortyfiveDegreeBoundingDirections& FortyfiveDegreeBoundingDirections::INSTANCE() {
  static const FortyfiveDegreeBoundingDirections instance;
  return instance;
}

RegularTileShapePtr FortyfiveDegreeBoundingDirections::bounds(const ConvexShape& shape) const {
  return shape.boundingShape(*this);
}
RegularTileShapePtr FortyfiveDegreeBoundingDirections::bounds(const IntBox& box) const {
  return box.toIntOctagon();
}
RegularTileShapePtr FortyfiveDegreeBoundingDirections::bounds(const IntOctagon& oct) const {
  return as<RegularTileShape>(oct.selfArea());
}
RegularTileShapePtr FortyfiveDegreeBoundingDirections::bounds(const Simplex& simplex) const {
  return simplex.boundingOctagon();
}
RegularTileShapePtr FortyfiveDegreeBoundingDirections::bounds(const Circle& circle) const {
  return circle.boundingOctagon();
}
RegularTileShapePtr FortyfiveDegreeBoundingDirections::bounds(const PolygonShape& polygon) const {
  return polygon.boundingOctagon();
}

const IntDirectionPtr& getDirection(FortyfiveDegreeDirection dir) {
  switch (dir) {
    case FortyfiveDegreeDirection::RIGHT: return Direction::RIGHT();
    case FortyfiveDegreeDirection::RIGHT45: return Direction::RIGHT45();
    case FortyfiveDegreeDirection::UP: return Direction::UP();
    case FortyfiveDegreeDirection::UP45: return Direction::UP45();
    case FortyfiveDegreeDirection::LEFT: return Direction::LEFT();
    case FortyfiveDegreeDirection::LEFT45: return Direction::LEFT45();
    case FortyfiveDegreeDirection::DOWN: return Direction::DOWN();
    default: return Direction::DOWN45();
  }
}

}  // namespace freerouting::geometry::planar
