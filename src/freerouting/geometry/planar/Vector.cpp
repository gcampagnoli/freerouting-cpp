// Port of app.freerouting.geometry.planar.Vector
#include "freerouting/geometry/planar/Vector.hpp"

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/RationalVector.hpp"

#include <cmath>

namespace freerouting::geometry::planar {

IntVectorPtr Vector::toIntegerExact() const {
  if (auto integer = dynamic_cast<const IntVector*>(this)) {
    return std::static_pointer_cast<const IntVector>(integer->self());
  }
  IntPointPtr integer = Point::ZERO()->translateBy(*this)->toIntegerExact();
  return IntVector::make(integer->x, integer->y);
}

const IntVectorPtr& Vector::ZERO() {
  static const IntVectorPtr zero = IntVector::make(0, 0);
  return zero;
}

VectorPtr Vector::getInstance(int x, int y) {
  auto result = IntVector::make(x, y);
  if (javaAbs(x) > Limits::CRIT_INT || javaAbs(y) > Limits::CRIT_INT) {
    return std::make_shared<const RationalVector>(*result);
  }
  return result;
}

VectorPtr Vector::getInstance(BigInt x, BigInt y, BigInt z) {
  if (z.sign() < 0) {
    // the denominator z of a RationalVector is expected to be positive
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
      return IntVector::make(bigToInt(x), bigToInt(y));
    }
  }
  return std::make_shared<const RationalVector>(x, y, z);
}

double Vector::lengthApprox() const { return this->toFloat().size(); }

double Vector::cosAngle(const Vector& other) const {
  double result = this->scalarProduct(other);
  result /= this->toFloat().size() * other.toFloat().size();
  return result;
}

double Vector::angleApprox(const Vector& other) const {
  double result = std::acos(cosAngle(other));
  if (this->sideOf(other) == Side::ON_THE_LEFT) {
    result = -result;
  }
  return result;
}

double Vector::angleApprox() const {
  IntVector other(1, 0);
  return other.angleApprox(*this);
}

}  // namespace freerouting::geometry::planar
