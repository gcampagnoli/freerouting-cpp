// Port of app.freerouting.geometry.planar.IntVector
#include "freerouting/geometry/planar/IntVector.hpp"

#include "freerouting/datastructures/BigIntAux.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/RationalVector.hpp"

namespace freerouting::geometry::planar {

namespace signum = datastructures::signum;

bool IntVector::equals(const Vector& other) const {
  if (this == &other) return true;
  auto o = dynamic_cast<const IntVector*>(&other);
  if (o == nullptr) return false;
  return x == o->x && y == o->y;
}

VectorPtr IntVector::negate() const { return IntVector::make(-x, -y); }

VectorPtr IntVector::turn90Degree(int factor) const {
  int n = factor;
  while (n < 0) n += 4;
  while (n >= 4) n -= 4;
  switch (n) {
    case 0: return IntVector::make(x, y);    // 0 degrees
    case 1: return IntVector::make(-y, x);   // 90 degrees
    case 2: return IntVector::make(-x, -y);  // 180 degrees
    case 3: return IntVector::make(y, -x);   // 270 degrees
    default: return Vector::ZERO();
  }
}

VectorPtr IntVector::mirrorAtYAxis() const { return IntVector::make(-this->x, this->y); }

VectorPtr IntVector::mirrorAtXAxis() const { return IntVector::make(this->x, -this->y); }

VectorPtr IntVector::add(const Vector& other) const { return other.add(*this); }

VectorPtr IntVector::add(const IntVector& other) const {
  return IntVector::make(x + other.x, y + other.y);
}

VectorPtr IntVector::add(const RationalVector& other) const { return other.add(*this); }

PointPtr IntVector::addTo(const IntPoint& point) const {
  return IntPoint::make(point.x + x, point.y + y);
}

PointPtr IntVector::addTo(const RationalPoint& point) const { return point.translateBy(*this); }

Side IntVector::sideOf(const Vector& other) const {
  Side tmp = other.sideOf(*this);
  return side::negate(tmp);
}

Side IntVector::sideOf(const IntVector& other) const {
  double determinant = static_cast<double>(other.x) * y - static_cast<double>(other.y) * x;
  return side::of(determinant);
}

Side IntVector::sideOf(const RationalVector& other) const {
  Side tmp = other.sideOf(*this);
  return side::negate(tmp);
}

Signum IntVector::projection(const Vector& other) const { return other.projection(*this); }

Signum IntVector::projection(const IntVector& other) const {
  double tmp = static_cast<double>(x) * other.x + static_cast<double>(y) * other.y;
  return signum::of(tmp);
}

Signum IntVector::projection(const RationalVector& other) const { return other.projection(*this); }

double IntVector::scalarProduct(const Vector& other) const { return other.scalarProduct(*this); }

double IntVector::scalarProduct(const IntVector& other) const {
  return static_cast<double>(x) * other.x + static_cast<double>(y) * other.y;
}

double IntVector::scalarProduct(const RationalVector& other) const {
  return other.scalarProduct(*this);
}

FloatPoint IntVector::toFloat() const { return FloatPoint(x, y); }

VectorPtr IntVector::changeLengthApprox(double length) const {
  FloatPoint newPoint = this->toFloat().changeSize(length);
  return newPoint.round()->differenceBy(*Point::ZERO());
}

DirectionPtr IntVector::toNormalizedDirection() const {
  int dx = x;
  int dy = y;
  int gcd = datastructures::BigIntAux::binaryGcd(javaAbs(dx), javaAbs(dy));
  if (gcd > 1) {
    dx /= gcd;
    dy /= gcd;
  }
  return IntDirection::make(dx, dy);
}

std::string IntVector::toString() const {
  return "(" + std::to_string(x) + "," + std::to_string(y) + ")";
}

}  // namespace freerouting::geometry::planar
