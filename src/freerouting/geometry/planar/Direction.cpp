// Port of app.freerouting.geometry.planar.Direction, IntDirection and BigIntDirection
#include "freerouting/geometry/planar/Direction.hpp"

#include "freerouting/geometry/planar/BigIntDirection.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/RationalVector.hpp"
#include "freerouting/java_compat.hpp"

#include <cmath>

namespace freerouting::geometry::planar {

namespace signum = datastructures::signum;

// ---------------------------------------------------------------- Direction

#define FR_DIRECTION_CONSTANT(NAME, X, Y)                       \
  const IntDirectionPtr& Direction::NAME() {                    \
    static const IntDirectionPtr value = IntDirection::make(X, Y); \
    return value;                                               \
  }

FR_DIRECTION_CONSTANT(NULL_DIR, 0, 0)
FR_DIRECTION_CONSTANT(RIGHT, 1, 0)
FR_DIRECTION_CONSTANT(RIGHT45, 1, 1)
FR_DIRECTION_CONSTANT(UP, 0, 1)
FR_DIRECTION_CONSTANT(UP45, -1, 1)
FR_DIRECTION_CONSTANT(LEFT, -1, 0)
FR_DIRECTION_CONSTANT(LEFT45, -1, -1)
FR_DIRECTION_CONSTANT(DOWN, 0, -1)
FR_DIRECTION_CONSTANT(DOWN45, 1, -1)

#undef FR_DIRECTION_CONSTANT

DirectionPtr Direction::getInstance(const Vector& vector) { return vector.toNormalizedDirection(); }

DirectionPtr Direction::getInstance(const Point& from, const Point& to) {
  if (from.equals(to)) {
    return nullptr;
  }
  return getInstance(*to.differenceBy(from));
}

DirectionPtr Direction::getInstanceApprox(double angle) {
  const double scaleFactor = 10000;
  int x = javaDoubleToInt(static_cast<double>(javaRound(std::cos(angle) * scaleFactor)));
  int y = javaDoubleToInt(static_cast<double>(javaRound(std::sin(angle) * scaleFactor)));
  return getInstance(IntVector(x, y));
}

bool Direction::equals(const Direction& other) const {
  if (&other == this) return true;
  if (typeid(*this) != typeid(other)) return false;
  if (this->sideOf(other) != Side::COLLINEAR) return false;
  // check, that dir and other_dir do not point into opposite directions
  VectorPtr thisVector = getVector();
  VectorPtr otherVector = other.getVector();
  return thisVector->projection(*otherVector) == Signum::POSITIVE;
}

Side Direction::sideOf(const Direction& other) const {
  return this->getVector()->sideOf(*other.getVector());
}

Signum Direction::projection(const Direction& other) const {
  return this->getVector()->projection(*other.getVector());
}

DirectionPtr Direction::middleApprox(const Direction& other) const {
  FloatPoint v1 = getVector()->toFloat();
  FloatPoint v2 = other.getVector()->toFloat();
  double length1 = v1.size();
  double length2 = v2.size();
  double x = v1.x / length1 + v2.x / length2;
  double y = v1.y / length1 + v2.y / length2;
  const double scaleFactor = 1000;
  IntVector vm(static_cast<int>(javaRound(x * scaleFactor)),
               static_cast<int>(javaRound(y * scaleFactor)));
  return Direction::getInstance(vm);
}

int Direction::compareFrom(const Direction& p1, const Direction& p2) const {
  if (p1.compareTo(*this) >= 0) {
    if (p2.compareTo(*this) >= 0) {
      return p1.compareTo(p2);
    }
    return -1;
  }
  if (p2.compareTo(*this) >= 0) {
    return 1;
  }
  return p1.compareTo(p2);
}

double Direction::angleApprox() const { return this->getVector()->angleApprox(); }

std::string Direction::toString() const {
  if (this->compareTo(*RIGHT()) == 0) return "RIGHT";
  if (this->compareTo(*RIGHT45()) == 0) return "UP-RIGHT";
  if (this->compareTo(*UP()) == 0) return "UP";
  if (this->compareTo(*UP45()) == 0) return "UP-LEFT";
  if (this->compareTo(*LEFT()) == 0) return "LEFT";
  if (this->compareTo(*LEFT45()) == 0) return "DOWN-LEFT";
  if (this->compareTo(*DOWN()) == 0) return "DOWN";
  if (this->compareTo(*DOWN45()) == 0) return "DOWN-RIGHT";
  if (this->compareTo(*NULL_DIR()) == 0) return "NULL";
  return "UNKNOWN";
}

// ------------------------------------------------------------- IntDirection

IntDirection::IntDirection(const IntVector& vector) : x(vector.x), y(vector.y) {}

bool IntDirection::isDiagonal() const { return javaAbs(x) == javaAbs(y); }

VectorPtr IntDirection::getVector() const { return IntVector::make(x, y); }

int IntDirection::compareTo(const IntDirection& other) const {
  if (y > 0) {
    if (other.y < 0) return -1;
    if (other.y == 0) {
      if (other.x > 0) return 1;
      return -1;
    }
  } else if (y < 0) {
    if (other.y >= 0) return 1;
  } else {  // y == 0
    if (x > 0) {
      if (other.y != 0 || other.x < 0) return -1;
      return 0;
    }
    // x < 0
    if (other.y > 0 || (other.y == 0 && other.x > 0)) return 1;
    if (other.y < 0) return -1;
    return 0;
  }
  // now this direction and other are located in the same open horizontal half plane
  double determinant = static_cast<double>(other.x) * y - static_cast<double>(other.y) * x;
  return signum::asInt(determinant);
}

int IntDirection::compareTo(const Direction& otherDirection) const {
  return -otherDirection.compareTo(*this);
}

int IntDirection::compareTo(const BigIntDirection& other) const { return -other.compareTo(*this); }

DirectionPtr IntDirection::opposite() const { return IntDirection::make(-x, -y); }

DirectionPtr IntDirection::turn45Degree(int factor) const {
  int n = javaFloorMod(factor, 8);
  switch (n) {
    case 0: return IntDirection::make(x, y);            // 0 degrees
    case 1: return IntDirection::make(x - y, x + y);    // 45 degrees
    case 2: return IntDirection::make(-y, x);           // 90 degrees
    case 3: return IntDirection::make(-x - y, x - y);   // 135 degrees
    case 4: return IntDirection::make(-x, -y);          // 180 degrees
    case 5: return IntDirection::make(y - x, -x - y);   // 225 degrees
    case 6: return IntDirection::make(y, -x);           // 270 degrees
    case 7: return IntDirection::make(x + y, y - x);    // 315 degrees
    default: return IntDirection::make(0, 0);
  }
}

// ---------------------------------------------------------- BigIntDirection

BigIntDirection::BigIntDirection(const IntDirection& dir) : x(dir.x), y(dir.y) {}

VectorPtr BigIntDirection::getVector() const {
  return std::make_shared<const RationalVector>(x, y, BigInt(1));
}

DirectionPtr BigIntDirection::turn45Degree(int factor) const {
  BigInt rx, ry;
  switch (javaFloorMod(factor, 8)) {
    case 0: rx = x; ry = y; break;
    case 1: rx = x - y; ry = x + y; break;
    case 2: rx = -y; ry = x; break;
    case 3: rx = -x - y; ry = x - y; break;
    case 4: rx = -x; ry = -y; break;
    case 5: rx = y - x; ry = -x - y; break;
    case 6: rx = y; ry = -x; break;
    default: rx = x + y; ry = y - x; break;
  }
  return Direction::getInstance(RationalVector(rx, ry, BigInt(1)));
}

DirectionPtr BigIntDirection::opposite() const {
  return std::make_shared<const BigIntDirection>(-x, -y);
}

int BigIntDirection::compareTo(const Direction& otherDirection) const {
  return -otherDirection.compareTo(*this);
}

int BigIntDirection::compareTo(const IntDirection& otherDirection) const {
  BigIntDirection other(otherDirection);
  return compareTo(other);
}

int BigIntDirection::compareTo(const BigIntDirection& other) const {
  int x1 = x.sign();
  int y1 = y.sign();
  int x2 = other.x.sign();
  int y2 = other.y.sign();
  if (y1 > 0) {
    if (y2 < 0) return -1;
    if (y2 == 0) {
      if (x2 > 0) return 1;
      return -1;
    }
  } else if (y1 < 0) {
    if (y2 >= 0) return 1;
  } else {  // y1 == 0
    if (x1 > 0) {
      if (y2 != 0 || x2 < 0) return -1;
      return 0;
    }
    // x1 < 0
    if (y2 > 0 || (y2 == 0 && x2 > 0)) return 1;
    if (y2 < 0) return -1;
    return 0;
  }
  // now this direction and other are located in the same open horizontal half plane
  BigInt determinant = y * other.x - x * other.y;
  return determinant.sign();
}

}  // namespace freerouting::geometry::planar
