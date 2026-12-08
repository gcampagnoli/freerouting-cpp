// Port of app.freerouting.geometry.planar.RationalPoint
#include "freerouting/geometry/planar/RationalPoint.hpp"

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/RationalVector.hpp"

#include <limits>
#include <stdexcept>

namespace freerouting::geometry::planar {

using datastructures::BigIntAux;

RationalPoint::RationalPoint(BigInt x, BigInt y, BigInt z)
    : x(std::move(x)), y(std::move(y)), z(std::move(z)) {
  if (this->z.sign() < 0) {
    throw std::invalid_argument("RationalPoint: z is expected to be >= 0");
  }
}

RationalPoint::RationalPoint(const IntPoint& point) : x(point.x), y(point.y), z(1) {}

FloatPoint RationalPoint::toFloat() const {
  double xd = bigToDouble(x);
  double yd = bigToDouble(y);
  double zd = bigToDouble(z);
  if (zd == 0) {
    xd = std::numeric_limits<float>::max();
    yd = std::numeric_limits<float>::max();
  } else {
    xd /= zd;
    yd /= zd;
  }
  return FloatPoint(xd, yd);
}

int RationalPoint::getId() const {
  int32_t result = javaBigHash(x);
  result = 31 * result + javaBigHash(y);
  return 31 * result + javaBigHash(z);
}

bool RationalPoint::equals(const Point& other) const {
  if (this == &other) return true;
  auto o = dynamic_cast<const RationalPoint*>(&other);
  if (o == nullptr) return false;
  BigInt det = BigIntAux::determinant(x, o->x, z, o->z);
  if (det.sign() != 0) return false;
  det = BigIntAux::determinant(y, o->y, z, o->z);
  return det.sign() == 0;
}

int RationalPoint::hashCode() const {
  if (z.sign() == 0) return 0;
  BigInt g = gcd(gcd(abs(x), abs(y)), z);
  BigInt rx = x, ry = y, rz = z;
  if (g > 1) {
    rx = x / g;
    ry = y / g;
    rz = z / g;
  }
  int32_t result = javaBigHash(rx);
  result = 31 * result + javaBigHash(ry);
  return 31 * result + javaBigHash(rz);
}

IntBoxPtr RationalPoint::surroundingBox() const {
  int llx = floorCoordinate(x);
  int lly = floorCoordinate(y);
  int urx = ceilCoordinate(x);
  int ury = ceilCoordinate(y);
  return std::make_shared<const IntBox>(llx, lly, urx, ury);
}

IntOctagonPtr RationalPoint::surroundingOctagon() const {
  int lx = floorCoordinate(x);
  int ly = floorCoordinate(y);
  int rx = ceilCoordinate(x);
  int uy = ceilCoordinate(y);
  int ulx = floorCoordinate(x - y);
  int lrx = ceilCoordinate(x - y);
  int llx = floorCoordinate(x + y);
  int urx = ceilCoordinate(x + y);
  return std::make_shared<const IntOctagon>(lx, ly, rx, uy, ulx, lrx, llx, urx);
}

int RationalPoint::floorCoordinate(const BigInt& numerator) const {
  BigInt q, r;
  divide_qr(numerator, z, q, r);
  return boundedInteger(r.sign() < 0 ? BigInt(q - 1) : q);
}

int RationalPoint::ceilCoordinate(const BigInt& numerator) const {
  BigInt q, r;
  divide_qr(numerator, z, q, r);
  return boundedInteger(r.sign() > 0 ? BigInt(q + 1) : q);
}

int RationalPoint::boundedInteger(const BigInt& value) {
  if (value > std::numeric_limits<int32_t>::max()) return std::numeric_limits<int32_t>::max();
  if (value < std::numeric_limits<int32_t>::min()) return std::numeric_limits<int32_t>::min();
  return static_cast<int>(value);
}

bool RationalPoint::isContainedIn(const IntBox& box) const {
  if (x < BigInt(box.ll->x) * z) return false;
  if (y < BigInt(box.ll->y) * z) return false;
  if (x > BigInt(box.ur->x) * z) return false;
  return y <= BigInt(box.ur->y) * z;
}

PointPtr RationalPoint::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) {
    return self();
  }
  return vector.addTo(*this);
}

PointPtr RationalPoint::translateBy(const IntVector& vector) const {
  auto result =
      BigIntAux::addRationalCoordinates(x, y, z, BigInt(vector.x), BigInt(vector.y), BigInt(1));
  return std::make_shared<const RationalPoint>(result.x, result.y, result.z);
}

PointPtr RationalPoint::translateBy(const RationalVector& vector) const {
  auto result = BigIntAux::addRationalCoordinates(x, y, z, vector.x, vector.y, vector.z);
  return std::make_shared<const RationalPoint>(result.x, result.y, result.z);
}

VectorPtr RationalPoint::differenceBy(const Point& other) const {
  if (auto integer = dynamic_cast<const IntPoint*>(&other)) {
    return differenceBy(*integer);
  }
  return differenceBy(static_cast<const RationalPoint&>(other));
}

VectorPtr RationalPoint::differenceBy(const IntPoint& other) const {
  auto result = BigIntAux::addRationalCoordinates(x, y, z, BigInt(-static_cast<int64_t>(other.x)),
                                                  BigInt(-static_cast<int64_t>(other.y)), BigInt(1));
  return std::make_shared<const RationalVector>(result.x, result.y, result.z);
}

VectorPtr RationalPoint::differenceBy(const RationalPoint& other) const {
  auto result = BigIntAux::addRationalCoordinates(x, y, z, -other.x, -other.y, other.z);
  return std::make_shared<const RationalVector>(result.x, result.y, result.z);
}

namespace {
BigIntAux::RationalCoordinates coordinates(const Point& point) {
  if (auto p = dynamic_cast<const IntPoint*>(&point)) {
    return {BigInt(p->x), BigInt(p->y), BigInt(1)};
  }
  if (auto p = dynamic_cast<const RationalPoint*>(&point)) {
    return {p->x, p->y, p->z};
  }
  throw std::invalid_argument("Unsupported point type");
}
}  // namespace

Side RationalPoint::sideOf(const Point& p1, const Point& p2) const {
  auto a = coordinates(p1);
  auto b = coordinates(p2);
  auto v1 = BigIntAux::addRationalCoordinates(x, y, z, -a.x, -a.y, a.z);
  auto i1 = dynamic_cast<const IntPoint*>(&p1);
  auto i2 = dynamic_cast<const IntPoint*>(&p2);
  if (i1 != nullptr && i2 != nullptr) {
    BigInt crossProduct = v1.y * BigInt(static_cast<int64_t>(i2->x) - i1->x) -
                          v1.x * BigInt(static_cast<int64_t>(i2->y) - i1->y);
    return side::of(crossProduct.sign());
  }
  auto v2 = BigIntAux::addRationalCoordinates(b.x, b.y, b.z, -a.x, -a.y, a.z);
  BigInt crossProduct = v1.y * v2.x - v1.x * v2.y;
  return side::of(crossProduct.sign());
}

Side RationalPoint::sideOf(const Line& line) const { return sideOf(*line.a, *line.b); }

PointPtr RationalPoint::perpendicularProjection(const Line& line) const {
  // this function is at the moment only implemented for lines consisting of IntPoints.
  IntVectorPtr v = line.b->differenceByInt(*line.a);
  BigInt vxvx = BigInt(static_cast<int64_t>(v->x) * v->x);
  BigInt vyvy = BigInt(static_cast<int64_t>(v->y) * v->y);
  BigInt vxvy = BigInt(static_cast<int64_t>(v->x) * v->y);
  BigInt denominator = (vxvx + vyvy) * z;
  BigInt det = BigInt(line.a->determinant(*line.b));

  BigInt projX = vxvx * x + vxvy * y + det * v->y * z;
  BigInt projY = vxvy * x + vyvy * y - det * v->x * z;

  int signum = denominator.sign();
  if (signum != 0) {
    if (signum < 0) {
      denominator = -denominator;
      projX = -projX;
      projY = -projY;
    }
    if (javaMod(projX, denominator).sign() == 0 && javaMod(projY, denominator).sign() == 0) {
      projX /= denominator;
      projY /= denominator;
      if (abs(projX) <= Limits::CRIT_INT_BIG && abs(projY) <= Limits::CRIT_INT_BIG) {
        return IntPoint::make(bigToInt(projX), bigToInt(projY));
      }
      denominator = 1;
    }
  }
  return std::make_shared<const RationalPoint>(projX, projY, denominator);
}

int RationalPoint::compareX(const Point& other) const { return -other.compareX(*this); }

int RationalPoint::compareX(const RationalPoint& other) const {
  return bigCompare(this->x * other.z, other.x * this->z);
}

int RationalPoint::compareX(const IntPoint& other) const {
  return bigCompare(this->x, this->z * other.x);
}

int RationalPoint::compareY(const Point& other) const { return -other.compareY(*this); }

int RationalPoint::compareY(const RationalPoint& other) const {
  return bigCompare(this->y * other.z, other.y * this->z);
}

int RationalPoint::compareY(const IntPoint& other) const {
  return bigCompare(this->y, this->z * other.y);
}

std::string RationalPoint::toString() const {
  return "(" + x.str() + "," + y.str() + "," + z.str() + ")";
}

}  // namespace freerouting::geometry::planar
