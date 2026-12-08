// Port of app.freerouting.geometry.planar.RationalVector
#include "freerouting/geometry/planar/RationalVector.hpp"

#include "freerouting/datastructures/BigIntAux.hpp"
#include "freerouting/geometry/planar/BigIntDirection.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"

#include <cmath>
#include <stdexcept>

namespace freerouting::geometry::planar {

using datastructures::BigIntAux;
namespace signum = datastructures::signum;

namespace {
BigInt normSign(const BigInt& v, const BigInt& z) { return z.sign() >= 0 ? v : BigInt(-v); }
}  // namespace

RationalVector::RationalVector(const BigInt& x, const BigInt& y, const BigInt& z)
    : x(normSign(x, z)), y(normSign(y, z)), z(normSign(z, z)) {}

RationalVector::RationalVector(const IntVector& vector) : x(vector.x), y(vector.y), z(1) {}

bool RationalVector::equals(const Vector& other) const {
  if (this == &other) return true;
  auto o = dynamic_cast<const RationalVector*>(&other);
  if (o == nullptr) return false;
  BigInt det = BigIntAux::determinant(x, o->x, z, o->z);
  if (det.sign() != 0) return false;
  det = BigIntAux::determinant(y, o->y, z, o->z);
  return det.sign() == 0;
}

VectorPtr RationalVector::negate() const {
  return std::make_shared<const RationalVector>(-x, -y, z);
}

VectorPtr RationalVector::add(const Vector& other) const { return other.add(*this); }

VectorPtr RationalVector::add(const IntVector& other) const {
  auto result =
      BigIntAux::addRationalCoordinates(x, y, z, BigInt(other.x), BigInt(other.y), BigInt(1));
  return std::make_shared<const RationalVector>(result.x, result.y, result.z);
}

VectorPtr RationalVector::add(const RationalVector& other) const {
  auto result = BigIntAux::addRationalCoordinates(x, y, z, other.x, other.y, other.z);
  return std::make_shared<const RationalVector>(result.x, result.y, result.z);
}

Side RationalVector::sideOf(const Vector& other) const {
  Side tmp = other.sideOf(*this);
  return side::negate(tmp);
}

Side RationalVector::sideOf(const IntVector& other) const {
  BigInt det = y * BigInt(other.x) - x * BigInt(other.y);
  return side::of(det.sign());
}

Side RationalVector::sideOf(const RationalVector& other) const {
  BigInt determinant = y * other.x - x * other.y;
  return side::of(determinant.sign());
}

Signum RationalVector::projection(const Vector& other) const { return other.projection(*this); }

Signum RationalVector::projection(const IntVector& other) const {
  BigInt tmp = x * BigInt(other.x) + y * BigInt(other.y);
  return signum::of(tmp.sign());
}

Signum RationalVector::projection(const RationalVector& other) const {
  BigInt tmp = x * other.x + y * other.y;
  return signum::of(tmp.sign());
}

double RationalVector::scalarProduct(const Vector& other) const {
  return other.scalarProduct(*this);
}

double RationalVector::scalarProduct(const IntVector& other) const {
  RationalVector vector(other);
  return vector.scalarProduct(*this);
}

double RationalVector::scalarProduct(const RationalVector& other) const {
  FloatPoint v1 = toFloat();
  FloatPoint v2 = other.toFloat();
  return v1.x * v2.x + v1.y * v2.y;
}

FloatPoint RationalVector::toFloat() const {
  double xd = bigToDouble(x);
  double yd = bigToDouble(y);
  double zd = bigToDouble(z);
  return FloatPoint(xd / zd, yd / zd);
}

VectorPtr RationalVector::changeLengthApprox(double length) const {
  FloatPoint scaled = toFloat().changeSize(length);
  if (!std::isfinite(scaled.x) || !std::isfinite(scaled.y) ||
      std::fabs(scaled.x) > Limits::CRIT_INT || std::fabs(scaled.y) > Limits::CRIT_INT) {
    throw std::invalid_argument("The scaled vector exceeds the integer coordinate range");
  }
  return scaled.round()->differenceBy(*Point::ZERO());
}

VectorPtr RationalVector::turn90Degree(int factor) const {
  int n = factor;
  while (n < 0) n += 4;
  while (n >= 4) n -= 4;
  switch (n) {
    case 1: return std::make_shared<const RationalVector>(-y, x, z);   // 90 degrees
    case 2: return std::make_shared<const RationalVector>(-x, -y, z);  // 180 degrees
    case 3: return std::make_shared<const RationalVector>(y, -x, z);   // 270 degrees
    default: return self();                                            // 0 degrees
  }
}

VectorPtr RationalVector::mirrorAtYAxis() const {
  return std::make_shared<const RationalVector>(-x, y, z);
}

VectorPtr RationalVector::mirrorAtXAxis() const {
  return std::make_shared<const RationalVector>(x, -y, z);
}

DirectionPtr RationalVector::toNormalizedDirection() const {
  BigInt dx = x;
  BigInt dy = y;
  BigInt g = gcd(dx, dy);
  if (g.sign() == 0) {
    return Direction::NULL_DIR();
  }
  dx /= g;
  dy /= g;
  if (abs(dx) <= Limits::CRIT_INT_BIG && abs(dy) <= Limits::CRIT_INT_BIG) {
    return IntDirection::make(bigToInt(dx), bigToInt(dy));
  }
  return std::make_shared<const BigIntDirection>(dx, dy);
}

PointPtr RationalVector::addTo(const IntPoint& point) const {
  BigInt newX = z * BigInt(point.x) + x;
  BigInt newY = z * BigInt(point.y) + y;
  return std::make_shared<const RationalPoint>(newX, newY, z);
}

PointPtr RationalVector::addTo(const RationalPoint& point) const {
  auto result = BigIntAux::addRationalCoordinates(x, y, z, point.x, point.y, point.z);
  return std::make_shared<const RationalPoint>(result.x, result.y, result.z);
}

std::string RationalVector::toString() const {
  return "(" + x.str() + "," + y.str() + "," + z.str() + ")";
}

}  // namespace freerouting::geometry::planar
