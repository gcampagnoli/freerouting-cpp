// Port of app.freerouting.geometry.planar.Line
#include "freerouting/geometry/planar/Line.hpp"

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace freerouting::geometry::planar {

namespace signum = datastructures::signum;
using logger::FRLogger;

namespace {

std::array<BigInt, 3> rationalCoordinates(const Point& point) {
  if (auto integer = dynamic_cast<const IntPoint*>(&point)) {
    return {BigInt(integer->x), BigInt(integer->y), BigInt(1)};
  }
  auto& rational = static_cast<const RationalPoint&>(point);
  return {rational.x, rational.y, rational.z};
}

BigInt floorDivide(BigInt numerator, BigInt denominator) {
  if (denominator.sign() < 0) {
    numerator = -numerator;
    denominator = -denominator;
  }
  BigInt q, r;
  divide_qr(numerator, denominator, q, r);
  return r.sign() < 0 ? BigInt(q - 1) : q;
}

struct Interval {
  std::optional<BigInt> lo;
  std::optional<BigInt> hi;
};

void restrictSupportParameter(Interval& interval, const BigInt& origin, const BigInt& direction) {
  const BigInt& limit = Limits::CRIT_INT_BIG;
  BigInt low = std::max(BigInt(-limit), BigInt(-limit - direction));
  BigInt high = std::min(limit, BigInt(limit - direction));
  if (direction.sign() == 0) {
    if (origin < low || origin > high) {
      throw std::invalid_argument("The line is outside the integer coordinate range");
    }
    return;
  }
  BigInt start = direction.sign() > 0 ? low : high;
  BigInt end = direction.sign() > 0 ? high : low;
  BigInt lower = -floorDivide(-(start - origin), direction);
  BigInt upper = floorDivide(end - origin, direction);
  interval.lo = interval.lo ? std::max(*interval.lo, lower) : lower;
  interval.hi = interval.hi ? std::min(*interval.hi, upper) : upper;
}

/// Two integer points on the line through first and second (Java Line.integerSupport).
std::pair<IntPointPtr, IntPointPtr> integerSupport(const Point& first, const Point& second) {
  auto fa = dynamic_cast<const IntPoint*>(&first);
  auto fb = dynamic_cast<const IntPoint*>(&second);
  if (fa != nullptr && fb != nullptr) {
    return {fa->selfInt(), fb->selfInt()};
  }
  if (first.isInfinite() || second.isInfinite()) {
    throw std::invalid_argument("A line requires finite points");
  }
  auto a = rationalCoordinates(first);
  auto b = rationalCoordinates(second);
  BigInt dx = b[0] * a[2] - a[0] * b[2];
  BigInt dy = b[1] * a[2] - a[1] * b[2];
  BigInt g = gcd(dx, dy);
  if (g.sign() == 0) {
    throw std::invalid_argument("A line requires distinct points");
  }
  dx /= g;
  dy /= g;
  BigInt cq, cr;
  divide_qr(BigInt(a[0] * dy - a[1] * dx), a[2], cq, cr);
  if (cr.sign() != 0) {
    throw std::invalid_argument("The line has no integer defining points");
  }
  BigInt x;
  BigInt y;
  if (dx.sign() == 0) {
    x = cq / dy;
    y = 0;
  } else {
    BigInt modulus = abs(dx);
    x = javaMod(BigInt(cq * javaModInverse(javaMod(dy, modulus), modulus)), modulus);
    y = (dy * x - cq) / dx;
  }
  Interval interval;
  restrictSupportParameter(interval, x, dx);
  restrictSupportParameter(interval, y, dy);
  if (*interval.lo > *interval.hi) {
    throw std::invalid_argument("The line has no bounded integer defining points");
  }
  BigInt step = dx.sign() == 0 ? floorDivide(a[1] - y * a[2], dy * a[2])
                               : floorDivide(a[0] - x * a[2], dx * a[2]);
  step = std::min(std::max(step, *interval.lo), *interval.hi);
  x += step * dx;
  y += step * dy;
  return {IntPoint::make(bigToIntExact(x), bigToIntExact(y)),
          IntPoint::make(bigToIntExact(BigInt(x + dx)), bigToIntExact(BigInt(y + dy)))};
}

std::pair<IntPointPtr, IntPointPtr> support(const PointPtr& a, const PointPtr& b) {
  if (!a || !b) throw std::invalid_argument("A line requires finite points");
  return integerSupport(*a, *b);
}

}  // namespace

Line::Line(Support s) : a(std::move(s.a)), b(std::move(s.b)), dir_(std::move(s.dir)) {}

Line::Line(const Point& a, const Point& b) : Line([&] {
    auto s = integerSupport(a, b);
    return Support{s.first, s.second, nullptr};
  }()) {}

Line::Line(const PointPtr& a, const PointPtr& b) : Line([&] {
    auto s = support(a, b);
    return Support{s.first, s.second, nullptr};
  }()) {}

Line::Line(int ax, int ay, int bx, int by)
    : Line(Support{IntPoint::make(ax, ay), IntPoint::make(bx, by), nullptr}) {}

Line::Line(const PointPtr& a, const Direction& dir) : Line([&] {
    PointPtr b = a->translateBy(*dir.getVector());
    auto ia = std::dynamic_pointer_cast<const IntPoint>(a);
    auto ib = std::dynamic_pointer_cast<const IntPoint>(b);
    if (ia && ib) {
      return Support{ia, ib, dir.self()};
    }
    auto s = integerSupport(*a, *b);
    return Support{s.first, s.second, nullptr};
  }()) {}

LinePtr Line::capAt(const PointPtr& point) const {
  try {
    return std::make_shared<const Line>(point, *direction()->turn45Degree(2));
  } catch (const std::invalid_argument&) {
    if (!point || point->isInfinite()) {
      return nullptr;
    }
    auto coordinates = rationalCoordinates(*point);
    BigInt x = floorDivide(coordinates[0], coordinates[2]);
    BigInt y = floorDivide(coordinates[1], coordinates[2]);
    static const int offsets[5][2] = {{0, 0}, {1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    for (const auto& offset : offsets) {
      BigInt ax = x + offset[0];
      BigInt ay = y + offset[1];
      if (abs(ax) > Limits::CRIT_INT_BIG || abs(ay) > Limits::CRIT_INT_BIG) {
        continue;
      }
      try {
        auto cap = std::make_shared<const Line>(
            point, PointPtr(IntPoint::make(bigToIntExact(ax), bigToIntExact(ay))));
        if (!isParallel(*cap)) {
          return cap;
        }
      } catch (const std::invalid_argument&) {
      }
    }
    return nullptr;
  }
}

LinePtr Line::getInstance(const PointPtr& a, const Direction& dir) {
  PointPtr b = a->translateBy(*dir.getVector());
  return std::make_shared<const Line>(a, b);
}

int Line::getId() const { return 31 * a->getId() + b->getId(); }

bool Line::equals(const Line& other) const {
  if (this == &other) return true;
  if (sideOf(*other.a) != Side::COLLINEAR) return false;
  if (sideOf(*other.b) != Side::COLLINEAR) return false;
  VectorPtr dir1 = b->differenceBy(*a);
  VectorPtr dir2 = other.b->differenceBy(*other.a);
  return dir1->projection(*dir2) == Signum::POSITIVE;
}

bool Line::fastEquals(const Line& other) const {
  double dx1 = static_cast<double>(other.a->x) - a->x;
  double dy1 = static_cast<double>(other.a->y) - a->y;
  double dx2 = static_cast<double>(b->x) - a->x;
  double dy2 = static_cast<double>(b->y) - a->y;
  double det = dx1 * dy2 - dx2 * dy1;
  if (det != 0) return false;
  return direction()->equals(*other.direction());
}

DirectionPtr Line::direction() const {
  datastructures::callOnce(dirOnce_, [this] {
    if (!dir_) {
      VectorPtr d = b->differenceBy(*a);
      dir_ = Direction::getInstance(*d);
    }
  });
  return dir_;
}

Side Line::sideOf(const Point& point) const {
  Side result = point.sideOf(*this);
  return side::negate(result);
}

Side Line::sideOf(const FloatPoint& point, double tolerance) const {
  // Java evaluates (thisB.y - thisA.y) in int arithmetic before widening to double.
  double det = static_cast<double>(b->y - a->y) * (point.x - a->x) -
               static_cast<double>(b->x - a->x) * (point.y - a->y);
  if (det - tolerance > 0) return Side::ON_THE_LEFT;
  if (det + tolerance < 0) return Side::ON_THE_RIGHT;
  return Side::COLLINEAR;
}

Side Line::sideOfIntersection(const Line& p1, const Line& p2) const {
  FloatPoint intersectionApprox = p1.intersectionApprox(p2);
  Side result = this->sideOf(intersectionApprox, 1.0);
  if (result == Side::COLLINEAR) {
    PointPtr intersection = p1.intersection(p2);
    result = this->sideOf(*intersection);
  }
  return result;
}

bool Line::isOnTheLeft(const TileShape& tile) const {
  for (int i = 0; i < tile.borderLineCount(); i++) {
    if (this->sideOf(*tile.corner(i)) == Side::ON_THE_RIGHT) return false;
  }
  return true;
}

bool Line::isOnTheRight(const TileShape& tile) const {
  for (int i = 0; i < tile.borderLineCount(); i++) {
    if (this->sideOf(*tile.corner(i)) == Side::ON_THE_LEFT) return false;
  }
  return true;
}

double Line::signedDistance(const FloatPoint& point) const {
  double dx = static_cast<double>(b->x - a->x);
  double dy = static_cast<double>(b->y - a->y);
  double det = dy * (point.x - a->x) - dx * (point.y - a->y);
  double length = std::sqrt(dx * dx + dy * dy);
  return det / length;
}

bool Line::overlaps(const Line& other) const {
  return sideOf(*other.a) == Side::COLLINEAR && sideOf(*other.b) == Side::COLLINEAR;
}

LinePtr Line::opposite() const { return std::make_shared<const Line>(PointPtr(b), PointPtr(a)); }

PointPtr Line::intersection(const Line& other) const {
  IntVectorPtr delta1 = b->differenceByInt(*a);
  IntVectorPtr delta2 = other.b->differenceByInt(*other.a);
  const IntPoint& thisA = *this->a;
  const IntPoint& otherA = *other.a;
  if (delta1->x == 0) {  // this line is vertical
    if (delta2->y == 0) {  // other line is horizontal
      return IntPoint::make(thisA.x, otherA.y);
    }
    if (delta2->x == delta2->y) {  // other line is right diagonal
      int thisX = thisA.x;
      return IntPoint::make(thisX, otherA.y + thisX - otherA.x);
    }
    if (delta2->x == -delta2->y) {  // other line is left diagonal
      int thisX = thisA.x;
      return IntPoint::make(thisX, otherA.y + otherA.x - thisX);
    }
  } else if (delta1->y == 0) {  // this line is horizontal
    if (delta2->x == 0) {  // other line is vertical
      return IntPoint::make(otherA.x, thisA.y);
    }
    if (delta2->x == delta2->y) {  // other line is right diagonal
      int thisY = thisA.y;
      return IntPoint::make(otherA.x + thisY - otherA.y, thisY);
    }
    if (delta2->x == -delta2->y) {  // other line is left diagonal
      int thisY = thisA.y;
      return IntPoint::make(otherA.x + otherA.y - thisY, thisY);
    }
  } else if (delta1->x == delta1->y) {  // this line is right diagonal
    if (delta2->x == 0) {  // other line is vertical
      int otherX = otherA.x;
      return IntPoint::make(otherX, thisA.y + otherX - thisA.x);
    }
    if (delta2->y == 0) {  // other line is horizontal
      int otherY = otherA.y;
      return IntPoint::make(thisA.x + otherY - thisA.y, otherY);
    }
  } else if (delta1->x == -delta1->y) {  // this line is left diagonal
    if (delta2->x == 0) {  // other line is vertical
      int otherX = otherA.x;
      return IntPoint::make(otherX, thisA.y + thisA.x - otherX);
    }
    if (delta2->y == 0) {  // other line is horizontal
      int otherY = otherA.y;
      return IntPoint::make(thisA.x + thisA.y - otherY, otherY);
    }
  }

  BigInt det1 = BigInt(a->determinant(*b));
  BigInt det2 = BigInt(other.a->determinant(*other.b));
  BigInt det = BigInt(delta2->determinant(*delta1));
  BigInt isX = det1 * delta2->x - det2 * delta1->x;
  BigInt isY = det1 * delta2->y - det2 * delta1->y;
  int sign = det.sign();
  if (sign != 0) {
    if (sign < 0) {
      det = -det;
      isX = -isX;
      isY = -isY;
    }
    if (javaMod(isX, det).sign() == 0 && javaMod(isY, det).sign() == 0) {
      isX /= det;
      isY /= det;
      if (std::fabs(bigToDouble(isX)) <= Limits::CRIT_INT &&
          std::fabs(bigToDouble(isY)) <= Limits::CRIT_INT) {
        return IntPoint::make(bigToInt(isX), bigToInt(isY));
      }
      det = 1;
    }
  }
  return std::make_shared<const RationalPoint>(isX, isY, det);
}

FloatPoint Line::intersectionApprox(const Line& other) const {
  const IntPoint& thisA = *a;
  const IntPoint& thisB = *b;
  const IntPoint& otherA = *other.a;
  const IntPoint& otherB = *other.b;
  double d1x = static_cast<double>(thisB.x - thisA.x);
  double d1y = static_cast<double>(thisB.y - thisA.y);
  double d2x = static_cast<double>(otherB.x - otherA.x);
  double d2y = static_cast<double>(otherB.y - otherA.y);
  double det1 = static_cast<double>(thisA.x) * thisB.y - static_cast<double>(thisA.y) * thisB.x;
  double det2 =
      static_cast<double>(otherA.x) * otherB.y - static_cast<double>(otherA.y) * otherB.x;
  double det = d2x * d1y - d2y * d1x;
  double isX;
  double isY;
  if (det == 0) {
    isX = std::numeric_limits<int32_t>::max();
    isY = std::numeric_limits<int32_t>::max();
  } else {
    isX = (d2x * det1 - d1x * det2) / det;
    isY = (d2y * det1 - d1y * det2) / det;
  }
  return FloatPoint(isX, isY);
}

PointPtr Line::perpendicularProjection(const Point& point) const {
  return point.perpendicularProjection(*this);
}

LinePtr Line::translate(double dist) const {
  const IntPoint& ai = *a;
  auto v = std::dynamic_pointer_cast<const IntVector>(direction()->getVector());
  double vxvx = static_cast<double>(v->x) * v->x;
  double vyvy = static_cast<double>(v->y) * v->y;
  double length = std::sqrt(vxvx + vyvy);
  IntPointPtr newA;
  if (vxvx <= vyvy) {
    int relX = static_cast<int32_t>(javaRound((dist * length) / v->y));
    newA = IntPoint::make(ai.x - relX, ai.y);
  } else {
    int relY = static_cast<int32_t>(javaRound((dist * length) / v->x));
    newA = IntPoint::make(ai.x, ai.y + relY);
  }
  return Line::getInstance(newA, *direction());
}

LinePtr Line::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) {
    return self();
  }
  PointPtr newA = a->translateBy(vector);
  PointPtr newB = b->translateBy(vector);
  return std::make_shared<const Line>(newA, newB);
}

bool Line::isOrthogonal() const { return direction()->isOrthogonal(); }
bool Line::isDiagonal() const { return direction()->isDiagonal(); }
bool Line::isMultipleOf45Degree() const { return direction()->isMultipleOf45Degree(); }

bool Line::isParallel(const Line& other) const {
  return this->direction()->sideOf(*other.direction()) == Side::COLLINEAR;
}

bool Line::isPerpendicular(const Line& other) const {
  VectorPtr v1 = direction()->getVector();
  VectorPtr v2 = other.direction()->getVector();
  return v1->projection(*v2) == Signum::ZERO;
}

bool Line::isEqualOrOpposite(const Line& other) const {
  return sideOf(*other.a) == Side::COLLINEAR && sideOf(*other.b) == Side::COLLINEAR;
}

double Line::cosAngle(const Line& other) const {
  VectorPtr v1 = b->differenceBy(*a);
  VectorPtr v2 = other.b->differenceBy(*other.a);
  return v1->cosAngle(*v2);
}

int Line::compareTo(const Line& other) const {
  int dx1 = b->x - a->x;
  int dy1 = b->y - a->y;
  int dx2 = other.b->x - other.a->x;
  int dy2 = other.b->y - other.a->y;
  if (dy1 > 0) {
    if (dy2 < 0) return -1;
    if (dy2 == 0) {
      if (dx2 > 0) return 1;
      return -1;
    }
  } else if (dy1 < 0) {
    if (dy2 >= 0) return 1;
  } else {  // dy1 == 0
    if (dx1 > 0) {
      if (dy2 != 0 || dx2 < 0) return -1;
      return 0;
    }
    if (dy2 > 0 || (dy2 == 0 && dx2 > 0)) return 1;
    if (dy2 < 0) return -1;
    return 0;
  }
  double determinant = static_cast<double>(dx2) * dy1 - static_cast<double>(dy2) * dx1;
  return signum::asInt(determinant);
}

double Line::functionValueApprox(double x) const {
  FloatPoint p1 = a->toFloat();
  FloatPoint p2 = b->toFloat();
  double dx = p2.x - p1.x;
  if (dx == 0) {
    FRLogger::warn("function_value_approx: line is vertical");
    return 0;
  }
  double dy = p2.y - p1.y;
  double det = p1.x * p2.y - p2.x * p1.y;
  return (dy * x - det) / dx;
}

double Line::functionInYValueApprox(double y) const {
  FloatPoint p1 = a->toFloat();
  FloatPoint p2 = b->toFloat();
  double dy = p2.y - p1.y;
  if (dy == 0) {
    FRLogger::warn("function_in_y_value_approx: line is horizontal");
    return 0;
  }
  double dx = p2.x - p1.x;
  double det = p1.x * p2.y - p2.x * p1.y;
  return (dx * y + det) / dy;
}

DirectionPtr Line::perpendicularDirection(const Point& fromPoint) const {
  Side lineSide = this->sideOf(fromPoint);
  if (lineSide == Side::COLLINEAR) return nullptr;
  DirectionPtr dir1 = this->direction()->turn45Degree(2);
  DirectionPtr dir2 = this->direction()->turn45Degree(6);
  PointPtr checkPoint1 = fromPoint.translateBy(*dir1->getVector());
  if (this->sideOf(*checkPoint1) != lineSide) return dir1;
  PointPtr checkPoint2 = fromPoint.translateBy(*dir2->getVector());
  if (this->sideOf(*checkPoint2) != lineSide) return dir2;
  FloatPoint nearestLinePoint = fromPoint.toFloat().projectionApprox(*this);
  if (nearestLinePoint.distanceSquare(checkPoint1->toFloat()) <=
      nearestLinePoint.distanceSquare(checkPoint2->toFloat())) {
    return dir1;
  }
  return dir2;
}

LinePtr Line::turn90Degree(int factor, const IntPoint& pole) const {
  PointPtr newA = a->turn90Degree(factor, pole);
  PointPtr newB = b->turn90Degree(factor, pole);
  return std::make_shared<const Line>(newA, newB);
}

LinePtr Line::mirrorVertical(const IntPoint& pole) const {
  PointPtr newA = b->mirrorVertical(pole);
  PointPtr newB = a->mirrorVertical(pole);
  return std::make_shared<const Line>(newA, newB);
}

LinePtr Line::mirrorHorizontal(const IntPoint& pole) const {
  PointPtr newA = b->mirrorHorizontal(pole);
  PointPtr newB = a->mirrorHorizontal(pole);
  return std::make_shared<const Line>(newA, newB);
}

float Line::length() const {
  double dx = static_cast<double>(b->x) - a->x;
  double dy = static_cast<double>(b->y) - a->y;
  return static_cast<float>(std::sqrt(dx * dx + dy * dy));
}

}  // namespace freerouting::geometry::planar
