#pragma once
// Forward declarations and smart-pointer aliases for geometry.planar.
// Immutable polymorphic Java value objects are shared as std::shared_ptr<const T>.

#include <memory>

namespace freerouting::geometry::planar {

class Point;
class IntPoint;
class RationalPoint;
class Vector;
class IntVector;
class RationalVector;
class Direction;
class IntDirection;
class BigIntDirection;
struct FloatPoint;
struct FloatLine;
class Line;
class LineSegment;
class Polyline;
class Shape;
class Area;
class PlanarArea;
class PolylineArea;
class PolylineShape;
class ConvexShape;
class TileShape;
class RegularTileShape;
class IntBox;
class IntOctagon;
class Simplex;
class Circle;
class PolygonShape;
class Polygon;
class Ellipse;
class ShapeBoundingDirections;

using PointPtr = std::shared_ptr<const Point>;
using IntPointPtr = std::shared_ptr<const IntPoint>;
using RationalPointPtr = std::shared_ptr<const RationalPoint>;
using VectorPtr = std::shared_ptr<const Vector>;
using IntVectorPtr = std::shared_ptr<const IntVector>;
using RationalVectorPtr = std::shared_ptr<const RationalVector>;
using DirectionPtr = std::shared_ptr<const Direction>;
using IntDirectionPtr = std::shared_ptr<const IntDirection>;
using BigIntDirectionPtr = std::shared_ptr<const BigIntDirection>;
using LinePtr = std::shared_ptr<const Line>;
using LineSegmentPtr = std::shared_ptr<const LineSegment>;
using PolylinePtr = std::shared_ptr<const Polyline>;
using ShapePtr = std::shared_ptr<const Shape>;
using AreaPtr = std::shared_ptr<const Area>;
using PolylineShapePtr = std::shared_ptr<const PolylineShape>;
using PolylineAreaPtr = std::shared_ptr<const PolylineArea>;
using ConvexShapePtr = std::shared_ptr<const ConvexShape>;
using TileShapePtr = std::shared_ptr<const TileShape>;
using RegularTileShapePtr = std::shared_ptr<const RegularTileShape>;
using IntBoxPtr = std::shared_ptr<const IntBox>;
using IntOctagonPtr = std::shared_ptr<const IntOctagon>;
using SimplexPtr = std::shared_ptr<const Simplex>;
using CirclePtr = std::shared_ptr<const Circle>;
using PolygonShapePtr = std::shared_ptr<const PolygonShape>;

}  // namespace freerouting::geometry::planar
