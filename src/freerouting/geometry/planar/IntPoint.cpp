// Port of app.freerouting.geometry.planar.IntPoint
#include "freerouting/geometry/planar/IntPoint.hpp"

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/RationalVector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cmath>

namespace freerouting::geometry::planar {

using logger::FRLogger;

IntPoint::IntPoint(int x, int y) : x(x), y(y) {
  if (javaAbs(x) > Limits::CRIT_INT) {
    FRLogger::debug("IntPoint: x is out of range");
  }
  if (javaAbs(y) > Limits::CRIT_INT) {
    FRLogger::debug("IntPoint: y is out of range");
  }
}

bool IntPoint::equals(const Point& other) const {
  if (this == &other) return true;
  auto o = dynamic_cast<const IntPoint*>(&other);
  if (o == nullptr) return false;
  return x == o->x && y == o->y;
}

IntBoxPtr IntPoint::surroundingBox() const {
  return std::make_shared<const IntBox>(selfInt(), selfInt());
}

IntOctagonPtr IntPoint::surroundingOctagon() const {
  int tmp1 = x - y;
  int tmp2 = x + y;
  return std::make_shared<const IntOctagon>(x, y, x, y, tmp1, tmp1, tmp2, tmp2);
}

bool IntPoint::isContainedIn(const IntBox& box) const {
  return x >= box.ll->x && y >= box.ll->y && x <= box.ur->x && y <= box.ur->y;
}

PointPtr IntPoint::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) {
    return self();
  }
  return vector.addTo(*this);
}

PointPtr IntPoint::translateBy(const IntVector& vector) const {
  return IntPoint::make(x + vector.x, y + vector.y);
}

PointPtr IntPoint::translateBy(const RationalVector& vector) const { return vector.addTo(*this); }

VectorPtr IntPoint::differenceBy(const Point& other) const {
  VectorPtr tmp = other.differenceBy(*this);
  return tmp->negate();
}

VectorPtr IntPoint::differenceBy(const RationalPoint& other) const {
  VectorPtr tmp = other.differenceBy(*this);
  return tmp->negate();
}

VectorPtr IntPoint::differenceBy(const IntPoint& other) const { return differenceByInt(other); }

IntVectorPtr IntPoint::differenceByInt(const IntPoint& other) const {
  return IntVector::make(x - other.x, y - other.y);
}

Side IntPoint::sideOf(const Line& line) const {
  VectorPtr v1 = differenceBy(*line.a);
  VectorPtr v2 = line.b->differenceBy(*line.a);
  return v1->sideOf(*v2);
}

FloatPoint IntPoint::toFloat() const { return FloatPoint(x, y); }

PointPtr IntPoint::perpendicularProjection(const Line& line) const {
  // this function is at the moment only implemented for lines consisting of IntPoints.
  IntVectorPtr v = line.b->differenceByInt(*line.a);
  BigInt vxvx = BigInt(static_cast<int64_t>(v->x) * v->x);
  BigInt vyvy = BigInt(static_cast<int64_t>(v->y) * v->y);
  BigInt vxvy = BigInt(static_cast<int64_t>(v->x) * v->y);
  BigInt denominator = vxvx + vyvy;
  BigInt det = BigInt(line.a->determinant(*line.b));
  BigInt pointX = BigInt(x);
  BigInt pointY = BigInt(y);

  BigInt projX = vxvx * pointX + vxvy * pointY + det * v->y;
  BigInt projY = vxvy * pointX + vyvy * pointY - det * v->x;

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
      return IntPoint::make(bigToInt(projX), bigToInt(projY));
    }
  }
  return std::make_shared<const RationalPoint>(projX, projY, denominator);
}

double IntPoint::signedArea(const IntPoint& p1, const IntPoint& p2) const {
  IntVectorPtr d21 = p2.differenceByInt(p1);
  IntVectorPtr d01 = this->differenceByInt(p1);
  return static_cast<double>(d21->determinant(*d01));
}

double IntPoint::distance(const IntPoint& toPoint) const {
  return std::sqrt(distanceSquare(toPoint));
}

IntPointPtr IntPoint::orthogonalProjection(const IntPoint& other) const {
  int horizontalDistance = javaAbs(this->x - other.x);
  int verticalDistance = javaAbs(this->y - other.y);
  if (horizontalDistance <= verticalDistance) {
    // projection onto the vertical line through other
    return IntPoint::make(other.x, this->y);
  }
  // projection onto the horizontal line through other
  return IntPoint::make(this->x, other.y);
}

IntPointPtr IntPoint::fortyfiveDegreeProjection(const IntPoint& other) const {
  int dx = this->x - other.x;
  int dy = this->y - other.y;
  double distArr[4];
  distArr[0] = javaAbs(dx);
  distArr[1] = javaAbs(dy);
  double diagonal1 = (static_cast<double>(dy) - static_cast<double>(dx)) / 2;
  double diagonal2 = (static_cast<double>(dy) + static_cast<double>(dx)) / 2;
  distArr[2] = std::fabs(diagonal1);
  distArr[3] = std::fabs(diagonal2);
  double minDist = distArr[0];
  for (int i = 1; i < 4; i++) {
    if (distArr[i] < minDist) {
      minDist = distArr[i];
    }
  }
  if (minDist == distArr[0]) {
    // projection onto the vertical line through other
    return IntPoint::make(other.x, this->y);
  }
  if (minDist == distArr[1]) {
    // projection onto the horizontal line through other
    return IntPoint::make(this->x, other.y);
  }
  if (minDist == distArr[2]) {
    // projection onto the right diagonal line through other
    int diagonalValue = javaDoubleToInt(diagonal2);
    return IntPoint::make(other.x + diagonalValue, other.y + diagonalValue);
  }
  // projection onto the left diagonal line through other
  int diagonalValue = javaDoubleToInt(diagonal1);
  return IntPoint::make(other.x - diagonalValue, other.y + diagonalValue);
}

IntPointPtr IntPoint::fortyfiveDegreeCorner(const IntPoint& toPoint, bool leftTurn) const {
  int dx = toPoint.x - this->x;
  int dy = toPoint.y - this->y;

  // handle the 8 sections between the 45 degree lines
  if (dy > 0 && dy < dx) {
    return leftTurn ? IntPoint::make(toPoint.x - dy, this->y)
                    : IntPoint::make(this->x + dy, toPoint.y);
  }
  if (dx > 0 && dy > dx) {
    return leftTurn ? IntPoint::make(toPoint.x, this->y + dx)
                    : IntPoint::make(this->x, toPoint.y - dx);
  }
  if (dx < 0 && dy > -dx) {
    return leftTurn ? IntPoint::make(this->x, toPoint.y + dx)
                    : IntPoint::make(toPoint.x, this->y - dx);
  }
  if (dy > 0 && dy < -dx) {
    return leftTurn ? IntPoint::make(this->x - dy, toPoint.y)
                    : IntPoint::make(toPoint.x + dy, this->y);
  }
  if (dy < 0 && dy > dx) {
    return leftTurn ? IntPoint::make(toPoint.x - dy, this->y)
                    : IntPoint::make(this->x + dy, toPoint.y);
  }
  if (dx < 0 && dy < dx) {
    return leftTurn ? IntPoint::make(toPoint.x, this->y + dx)
                    : IntPoint::make(this->x, toPoint.y - dx);
  }
  if (dx > 0 && dy < -dx) {
    return leftTurn ? IntPoint::make(this->x, toPoint.y + dx)
                    : IntPoint::make(toPoint.x, this->y - dx);
  }
  if (dy < 0 && dy > -dx) {
    return leftTurn ? IntPoint::make(this->x - dy, toPoint.y)
                    : IntPoint::make(toPoint.x + dy, this->y);
  }
  // the line from this point to toPoint is already a multiple of 45 degree
  return nullptr;
}

IntPointPtr IntPoint::ninetyDegreeCorner(const IntPoint& toPoint, bool leftTurn) const {
  int dx = toPoint.x - this->x;
  int dy = toPoint.y - this->y;

  // handle the 4 quadrants
  if ((dx > 0 && dy > 0) || (dx < 0 && dy < 0)) {
    return leftTurn ? IntPoint::make(toPoint.x, this->y) : IntPoint::make(this->x, toPoint.y);
  }
  if ((dx < 0 && dy > 0) || (dx > 0 && dy < 0)) {
    return leftTurn ? IntPoint::make(this->x, toPoint.y) : IntPoint::make(toPoint.x, this->y);
  }
  // the line from this point to toPoint is already orthogonal
  return nullptr;
}

int IntPoint::compareX(const Point& other) const { return -other.compareX(*this); }

int IntPoint::compareX(const IntPoint& other) const {
  if (this->x > other.x) return 1;
  if (this->x == other.x) return 0;
  return -1;
}

int IntPoint::compareX(const RationalPoint& other) const { return -other.compareX(*this); }

int IntPoint::compareY(const Point& other) const { return -other.compareY(*this); }

int IntPoint::compareY(const IntPoint& other) const {
  if (this->y > other.y) return 1;
  if (this->y == other.y) return 0;
  return -1;
}

int IntPoint::compareY(const RationalPoint& other) const { return -other.compareY(*this); }

std::string IntPoint::toString() const {
  return "(" + std::to_string(x) + "," + std::to_string(y) + ")";
}

}  // namespace freerouting::geometry::planar
