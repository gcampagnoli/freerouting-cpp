// Port of app.freerouting.geometry.planar.Point
#include "freerouting/geometry/planar/Point.hpp"

#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/Vector.hpp"

#include <stdexcept>

namespace freerouting::geometry::planar {

using datastructures::BigIntAux;

BigIntAux::RationalCoordinates Point::exactCoordinates() const {
  if (auto integer = dynamic_cast<const IntPoint*>(this)) {
    return {BigInt(integer->x), BigInt(integer->y), BigInt(1)};
  }
  auto rational = static_cast<const RationalPoint*>(this);
  return {rational->x, rational->y, rational->z};
}

IntPointPtr Point::toIntegerExact() const {
  if (auto integer = dynamic_cast<const IntPoint*>(this)) {
    return integer->selfInt();
  }
  auto rational = static_cast<const RationalPoint*>(this);
  if (rational->isInfinite()) {
    throw std::invalid_argument("An infinite point is not an integer board position");
  }
  BigInt qx, rx, qy, ry;
  divide_qr(rational->x, rational->z, qx, rx);
  divide_qr(rational->y, rational->z, qy, ry);
  if (rx.sign() != 0 || ry.sign() != 0 || abs(qx) > Limits::CRIT_INT_BIG ||
      abs(qy) > Limits::CRIT_INT_BIG) {
    throw std::invalid_argument("The point is not a bounded integer board position");
  }
  return IntPoint::make(bigToIntExact(qx), bigToIntExact(qy));
}

const IntPointPtr& Point::ZERO() {
  static const IntPointPtr zero = IntPoint::make(0, 0);
  return zero;
}

PointPtr Point::getInstance(int x, int y) {
  auto result = IntPoint::make(x, y);
  if (javaAbs(x) > Limits::CRIT_INT || javaAbs(y) > Limits::CRIT_INT) {
    return std::make_shared<const RationalPoint>(*result);
  }
  return result;
}

PointPtr Point::getInstance(BigInt x, BigInt y, BigInt z) {
  if (z.sign() < 0) {
    // the denominator z of a RationalPoint is expected to be positive
    x = -x;
    y = -y;
    z = -z;
  }
  if (javaMod(x, z).sign() == 0 && javaMod(y, z).sign() == 0) {
    // x and y can be divided by z
    x /= z;
    y /= z;
    z = 1;
  }
  if (z == 1) {
    if (abs(x) <= Limits::CRIT_INT_BIG && abs(y) <= Limits::CRIT_INT_BIG) {
      // the Point fits into an IntPoint
      return IntPoint::make(bigToInt(x), bigToInt(y));
    }
  }
  return std::make_shared<const RationalPoint>(x, y, z);
}

Side Point::sideOf(const Point& p1, const Point& p2) const {
  VectorPtr v1 = differenceBy(p1);
  VectorPtr v2 = p2.differenceBy(p1);
  return v1->sideOf(*v2);
}

DirectionPtr Point::perpendicularDirection(const Line& line) const {
  Side side = this->sideOf(line);
  if (side == Side::COLLINEAR) {
    return Direction::NULL_DIR();
  }
  if (side == Side::ON_THE_RIGHT) {
    return line.direction()->turn45Degree(2);
  }
  return line.direction()->turn45Degree(6);
}

int Point::compareXY(const Point& other) const {
  int result = compareX(other);
  if (result == 0) {
    result = compareY(other);
  }
  return result;
}

PointPtr Point::turn90Degree(int factor, const Point& pole) const {
  VectorPtr v = this->differenceBy(pole);
  v = v->turn90Degree(factor);
  return pole.translateBy(*v);
}

PointPtr Point::mirrorVertical(const Point& pole) const {
  VectorPtr v = this->differenceBy(pole);
  v = v->mirrorAtYAxis();
  return pole.translateBy(*v);
}

PointPtr Point::mirrorHorizontal(const Point& pole) const {
  VectorPtr v = this->differenceBy(pole);
  v = v->mirrorAtXAxis();
  return pole.translateBy(*v);
}

}  // namespace freerouting::geometry::planar
