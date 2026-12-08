// Unit tests for the geometry.planar port.
#include <boost/test/unit_test.hpp>

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/PlanarArea.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"

#include <numeric>

using namespace freerouting;
using namespace freerouting::geometry::planar;

namespace {

double totalArea(const std::vector<TileShapePtr>& pieces) {
  double sum = 0;
  for (const auto& p : pieces) sum += p->area();
  return sum;
}

}  // namespace

BOOST_AUTO_TEST_SUITE(java_compat)

BOOST_AUTO_TEST_CASE(java_random_matches_jdk) {
  // Reference values from java.util.Random(42).
  JavaRandom r(42);
  BOOST_TEST(r.nextInt() == -1170105035);
  BOOST_TEST(r.nextInt() == 234785527);
}

BOOST_AUTO_TEST_CASE(java_rounding) {
  BOOST_TEST(javaRound(2.5) == 3);
  BOOST_TEST(javaRound(-2.5) == -2);
  BOOST_TEST(javaDoubleToInt(1e20) == 2147483647);
  BOOST_TEST(javaDoubleToInt(-1e20) == -2147483647 - 1);
  BOOST_TEST(javaFloorMod(-1, 4) == 3);
}

BOOST_AUTO_TEST_SUITE_END()

BOOST_AUTO_TEST_SUITE(planar)

BOOST_AUTO_TEST_CASE(line_intersection_integer) {
  LinePtr h = Line::make(0, 0, 10, 0);
  LinePtr v = Line::make(5, -5, 5, 5);
  PointPtr is = h->intersection(*v);
  BOOST_TEST(is->equals(*IntPoint::make(5, 0)));
}

BOOST_AUTO_TEST_CASE(line_intersection_rational) {
  LinePtr a = Line::make(0, 0, 3, 1);
  LinePtr b = Line::make(0, 1, 1, 0);
  PointPtr is = a->intersection(*b);
  BOOST_TEST(dynamic_cast<const RationalPoint*>(is.get()) != nullptr);
  FloatPoint f = is->toFloat();
  BOOST_TEST(f.x == 0.75, boost::test_tools::tolerance(1e-12));
  BOOST_TEST(f.y == 0.25, boost::test_tools::tolerance(1e-12));
}

BOOST_AUTO_TEST_CASE(box_basics) {
  IntBoxPtr box = IntBox::make(0, 0, 10, 20);
  BOOST_TEST(box->area() == 200.0);
  BOOST_TEST(box->dimension() == 2);
  BOOST_TEST(box->contains(*IntPoint::make(5, 5)));
  BOOST_TEST(!box->contains(*IntPoint::make(11, 5)));
  BOOST_TEST(box->borderLineCount() == 4);
}

BOOST_AUTO_TEST_CASE(octagon_normalize_and_box) {
  IntBoxPtr box = IntBox::make(0, 0, 10, 10);
  IntOctagonPtr oct = box->toIntOctagon();
  BOOST_TEST(oct->isIntBox());
  BOOST_TEST(oct->area() == 100.0);
  // Cut the corners by 2 units on every diagonal.
  IntOctagonPtr cut = TileShape::getInstance(0, 0, 10, 10, -8, 8, 2, 18);
  BOOST_TEST(cut->dimension() == 2);
  BOOST_TEST(cut->area() == 100.0 - 4 * 2.0, boost::test_tools::tolerance(1e-9));
  // Unnormalized octagon is tightened by normalize().
  IntOctagon loose(0, 0, 10, 10, -100, 100, -100, 100);
  IntOctagonPtr n = loose.normalize();
  BOOST_TEST(n->upperLeftDiagonalX == -10);
  BOOST_TEST(n->lowerRightDiagonalX == 10);
  BOOST_TEST(n->lowerLeftDiagonalX == 0);
  BOOST_TEST(n->upperRightDiagonalX == 20);
}

BOOST_AUTO_TEST_CASE(simplex_intersection_matches_box) {
  IntBoxPtr a = IntBox::make(0, 0, 10, 10);
  IntBoxPtr b = IntBox::make(5, 5, 20, 20);
  SimplexPtr sa = a->toSimplex();
  SimplexPtr sb = b->toSimplex();
  SimplexPtr is = sa->intersection(*sb);
  BOOST_TEST(is->dimension() == 2);
  BOOST_TEST(is->area() == 25.0, boost::test_tools::tolerance(1e-9));
  TileShapePtr simple = is->simplify();
  BOOST_TEST(simple->isIntBox());
  IntBoxPtr bb = simple->boundingBox();
  BOOST_TEST(bb->ll->x == 5);
  BOOST_TEST(bb->ur->y == 10);
}

BOOST_AUTO_TEST_CASE(simplex_disjoint_is_empty) {
  SimplexPtr sa = IntBox::make(0, 0, 10, 10)->toSimplex();
  SimplexPtr sb = IntBox::make(20, 20, 30, 30)->toSimplex();
  BOOST_TEST(sa->intersection(*sb)->isEmpty());
  BOOST_TEST(!sa->intersects(*sb));
}

BOOST_AUTO_TEST_CASE(box_cutout_area) {
  IntBoxPtr outer = IntBox::make(0, 0, 100, 100);
  IntBoxPtr inner = IntBox::make(40, 40, 60, 60);
  std::vector<TileShapePtr> pieces = outer->cutout(*inner);
  BOOST_TEST(!pieces.empty());
  BOOST_TEST(totalArea(pieces) == 10000.0 - 400.0, boost::test_tools::tolerance(1e-9));
}

BOOST_AUTO_TEST_CASE(octagon_cutout_area) {
  IntOctagonPtr outer = IntBox::make(0, 0, 100, 100)->toIntOctagon();
  IntOctagonPtr inner = IntBox::make(40, 40, 60, 60)->toIntOctagon();
  std::vector<TileShapePtr> pieces = outer->cutout(*inner);
  BOOST_TEST(totalArea(pieces) == 10000.0 - 400.0, boost::test_tools::tolerance(1e-9));
}

BOOST_AUTO_TEST_CASE(simplex_cutout_area) {
  SimplexPtr outer = IntBox::make(0, 0, 100, 100)->toSimplex();
  SimplexPtr inner = IntBox::make(40, 40, 60, 60)->toSimplex();
  std::vector<TileShapePtr> pieces = outer->cutout(*inner);
  BOOST_TEST(totalArea(pieces) == 10000.0 - 400.0, boost::test_tools::tolerance(1e-6));
}

BOOST_AUTO_TEST_CASE(polyline_from_points) {
  std::vector<PointPtr> pts = {IntPoint::make(0, 0), IntPoint::make(100, 0),
                               IntPoint::make(100, 100)};
  PolylinePtr pl = Polyline::make(pts);
  BOOST_TEST(pl->cornerCount() == 3);
  BOOST_TEST(pl->firstCorner()->equals(*pts[0]));
  BOOST_TEST(pl->lastCorner()->equals(*pts[2]));
  BOOST_TEST(pl->lengthApprox() == 200.0, boost::test_tools::tolerance(1e-9));
  BOOST_TEST(pl->isOrthogonal());
  std::vector<TileShapePtr> shapes = pl->offsetShapes(5);
  BOOST_TEST(shapes.size() == 2u);
  for (const auto& s : shapes) BOOST_TEST(!s->isEmpty());
  PolylinePtr rev = pl->reverse();
  BOOST_TEST(rev->firstCorner()->equals(*pts[2]));
}

BOOST_AUTO_TEST_CASE(polyline_collinear_points_removed) {
  std::vector<PointPtr> pts = {IntPoint::make(0, 0), IntPoint::make(50, 0),
                               IntPoint::make(100, 0)};
  PolylinePtr pl = Polyline::make(pts);
  BOOST_TEST(pl->cornerCount() == 2);
}

BOOST_AUTO_TEST_CASE(line_segment_intersections) {
  PolylinePtr a = Polyline::make(PointPtr(IntPoint::make(0, 0)), PointPtr(IntPoint::make(10, 10)));
  PolylinePtr b = Polyline::make(PointPtr(IntPoint::make(0, 10)), PointPtr(IntPoint::make(10, 0)));
  LineSegment sa(*a, 1);
  LineSegment sb(*b, 1);
  BOOST_TEST(sa.intersects(sb));
  BOOST_TEST(!sa.overlaps(sb));
  BOOST_TEST(sa.contains(*IntPoint::make(5, 5)));
  BOOST_TEST(!sa.contains(*IntPoint::make(11, 11)));
}

BOOST_AUTO_TEST_CASE(polygon_shape_split_to_convex) {
  // L-shaped polygon, area 300.
  std::vector<PointPtr> pts = {IntPoint::make(0, 0),   IntPoint::make(20, 0),
                               IntPoint::make(20, 10), IntPoint::make(10, 10),
                               IntPoint::make(10, 20), IntPoint::make(0, 20)};
  PolygonShapePtr poly = PolygonShape::make(pts);
  BOOST_TEST(!poly->isConvex());
  BOOST_TEST(poly->area() == 300.0, boost::test_tools::tolerance(1e-9));
  std::vector<TileShapePtr> pieces = poly->splitToConvex();
  BOOST_TEST(pieces.size() >= 2u);
  BOOST_TEST(totalArea(pieces) == 300.0, boost::test_tools::tolerance(1e-9));
  // Deterministic: a second shape yields the same split.
  std::vector<TileShapePtr> again = PolygonShape::make(pts)->splitToConvex();
  BOOST_REQUIRE(again.size() == pieces.size());
  for (size_t i = 0; i < pieces.size(); i++) {
    BOOST_TEST(again[i]->getId() == pieces[i]->getId());
  }
  BOOST_TEST(poly->contains(*IntPoint::make(5, 15)));
  BOOST_TEST(poly->isOutside(*IntPoint::make(15, 15)));
}

BOOST_AUTO_TEST_CASE(circle_bounding_octagon_contains_circle) {
  CirclePtr c = Circle::make(IntPoint::make(0, 0), 100);
  IntOctagonPtr oct = c->boundingOctagon();
  BOOST_TEST(oct->contains(FloatPoint(100, 0)));
  BOOST_TEST(oct->contains(FloatPoint(70.7, 70.7)));
  BOOST_TEST(c->intersects(*IntBox::make(90, -5, 200, 5)));
  BOOST_TEST(!c->intersects(*IntBox::make(101, -5, 200, 5)));
  TileShapePtr tile = c->boundingTileWithDivisions(16);
  BOOST_TEST(tile->area() >= c->area());
}

BOOST_AUTO_TEST_CASE(planar_area_difference) {
  PlanarArea outer = PlanarArea::fromBox(*IntBox::make(0, 0, 100, 100));
  PlanarArea hole = PlanarArea::fromBox(*IntBox::make(40, 40, 60, 60));
  PlanarArea diff = outer.difference(hole);
  BOOST_TEST(diff.getArea() == 9600.0, boost::test_tools::tolerance(1e-9));
  BOOST_TEST(diff.contains(10, 10));
  BOOST_TEST(!diff.contains(50, 50));
  std::vector<PlanarArea::Contour> contours = diff.toContours();
  BOOST_REQUIRE(contours.size() == 1u);
  BOOST_TEST(contours[0].holes.size() == 1u);
  PlanarArea u = PlanarArea::unionAll({outer, PlanarArea::fromBox(*IntBox::make(100, 0, 150, 100))});
  BOOST_TEST(u.getArea() == 15000.0, boost::test_tools::tolerance(1e-9));
  BOOST_TEST(u.decomposeIntoIslands().size() == 1u);
}

BOOST_AUTO_TEST_SUITE_END()
