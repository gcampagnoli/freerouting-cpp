// Port of app.freerouting.geometry.planar.IntOctagon
#include "freerouting/geometry/planar/IntOctagon.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace freerouting::geometry::planar {

using logger::FRLogger;

const IntOctagonPtr& IntOctagon::EMPTY() {
  static const IntOctagonPtr empty =
      IntOctagon::make(Limits::CRIT_INT, Limits::CRIT_INT, -Limits::CRIT_INT, -Limits::CRIT_INT,
                       Limits::CRIT_INT, -Limits::CRIT_INT, Limits::CRIT_INT, -Limits::CRIT_INT);
  return empty;
}

IntOctagon::IntOctagon(int leftX, int bottomY, int rightX, int topY, int upperLeftDiagonalX,
                       int lowerRightDiagonalX, int lowerLeftDiagonalX, int upperRightDiagonalX)
    : leftX(leftX),
      rightX(rightX),
      bottomY(bottomY),
      topY(topY),
      lowerLeftDiagonalX(lowerLeftDiagonalX),
      upperRightDiagonalX(upperRightDiagonalX),
      upperLeftDiagonalX(upperLeftDiagonalX),
      lowerRightDiagonalX(lowerRightDiagonalX) {}

bool IntOctagon::isEmpty() const {
  return this == EMPTY().get() || leftX > rightX || bottomY > topY ||
         lowerLeftDiagonalX > upperRightDiagonalX || upperLeftDiagonalX > lowerRightDiagonalX;
}

IntBoxPtr IntOctagon::boundingBox() const { return IntBox::make(leftX, bottomY, rightX, topY); }

int IntOctagon::dimension() const {
  if (this == EMPTY().get() || this->isEmpty()) return -1;
  if (rightX > leftX && topY > bottomY && lowerRightDiagonalX > upperLeftDiagonalX &&
      upperRightDiagonalX > lowerLeftDiagonalX) {
    return 2;
  }
  if (rightX == leftX && topY == bottomY) return 0;
  return 1;
}

PointPtr IntOctagon::corner(int no) const { return cornerInt(no); }

IntPointPtr IntOctagon::cornerInt(int no) const {
  switch (no) {
    case 0: return IntPoint::make(lowerLeftDiagonalX - bottomY, bottomY);
    case 1: return IntPoint::make(lowerRightDiagonalX + bottomY, bottomY);
    case 2: return IntPoint::make(rightX, rightX - lowerRightDiagonalX);
    case 3: return IntPoint::make(rightX, upperRightDiagonalX - rightX);
    case 4: return IntPoint::make(upperRightDiagonalX - topY, topY);
    case 5: return IntPoint::make(upperLeftDiagonalX + topY, topY);
    case 6: return IntPoint::make(leftX, leftX - upperLeftDiagonalX);
    case 7: return IntPoint::make(leftX, lowerLeftDiagonalX - leftX);
    default: throw std::invalid_argument("IntOctagon.corner: no out of range");
  }
}

int IntOctagon::getId() const {
  int result = leftX;
  result = 31 * result + rightX;
  result = 31 * result + bottomY;
  result = 31 * result + topY;
  result = 31 * result + lowerLeftDiagonalX;
  result = 31 * result + upperRightDiagonalX;
  result = 31 * result + upperLeftDiagonalX;
  return 31 * result + lowerRightDiagonalX;
}

int IntOctagon::cornerY(int no) const {
  switch (no) {
    case 0:
    case 1: return bottomY;
    case 2: return rightX - lowerRightDiagonalX;
    case 3: return upperRightDiagonalX - rightX;
    case 4:
    case 5: return topY;
    case 6: return leftX - upperLeftDiagonalX;
    case 7: return lowerLeftDiagonalX - leftX;
    default: throw std::invalid_argument("IntOctagon.corner: no out of range");
  }
}

int IntOctagon::cornerX(int no) const {
  switch (no) {
    case 0: return lowerLeftDiagonalX - bottomY;
    case 1: return lowerRightDiagonalX + bottomY;
    case 2:
    case 3: return rightX;
    case 4: return upperRightDiagonalX - topY;
    case 5: return upperLeftDiagonalX + topY;
    case 6:
    case 7: return leftX;
    default: throw std::invalid_argument("IntOctagon.corner: no out of range");
  }
}

double IntOctagon::area() const {
  double result = static_cast<double>(lowerLeftDiagonalX - bottomY) *
                  static_cast<double>(bottomY - lowerLeftDiagonalX + leftX);
  result += static_cast<double>(lowerRightDiagonalX + bottomY) *
            static_cast<double>(rightX - lowerRightDiagonalX - bottomY);
  result += static_cast<double>(rightX) *
            static_cast<double>(upperRightDiagonalX - 2 * rightX - bottomY + topY +
                                lowerRightDiagonalX);
  result += static_cast<double>(upperRightDiagonalX - topY) *
            static_cast<double>(topY - upperRightDiagonalX + rightX);
  result += static_cast<double>(upperLeftDiagonalX + topY) *
            static_cast<double>(leftX - upperLeftDiagonalX - topY);
  result += static_cast<double>(leftX) *
            static_cast<double>(lowerLeftDiagonalX - 2 * leftX - topY + bottomY +
                                upperLeftDiagonalX);
  return 0.5 * std::fabs(result);
}

LinePtr IntOctagon::borderLine(int no) const {
  switch (no) {
    case 0: return Line::make(0, bottomY, 1, bottomY);
    case 1: return Line::make(lowerRightDiagonalX, 0, lowerRightDiagonalX + 1, 1);
    case 2: return Line::make(rightX, 0, rightX, 1);
    case 3: return Line::make(upperRightDiagonalX, 0, upperRightDiagonalX - 1, 1);
    case 4: return Line::make(0, topY, -1, topY);
    case 5: return Line::make(upperLeftDiagonalX, 0, upperLeftDiagonalX - 1, -1);
    case 6: return Line::make(leftX, 0, leftX, -1);
    case 7: return Line::make(lowerLeftDiagonalX, 0, lowerLeftDiagonalX + 1, -1);
    default: throw std::invalid_argument("IntOctagon.borderLine: no out of range");
  }
}

IntOctagonPtr IntOctagon::translateBy(const Vector& relCoor) const {
  if (relCoor.equals(*Vector::ZERO())) return selfOct();
  IntVectorPtr r = relCoor.toIntegerExact();
  return IntOctagon::make(leftX + r->x, bottomY + r->y, rightX + r->x, topY + r->y,
                          upperLeftDiagonalX + r->x - r->y, lowerRightDiagonalX + r->x - r->y,
                          lowerLeftDiagonalX + r->x + r->y, upperRightDiagonalX + r->x + r->y);
}

double IntOctagon::maxWidth() const {
  double width1 = std::max(rightX - leftX, topY - bottomY);
  double width2 = std::max(upperRightDiagonalX - lowerLeftDiagonalX,
                           lowerRightDiagonalX - upperLeftDiagonalX);
  return std::max(width1, width2 / Limits::sqrt2);
}

double IntOctagon::minWidth() const {
  double width1 = std::min(rightX - leftX, topY - bottomY);
  double width2 = std::min(upperRightDiagonalX - lowerLeftDiagonalX,
                           lowerRightDiagonalX - upperLeftDiagonalX);
  return std::min(width1, width2 / Limits::sqrt2);
}

IntOctagonPtr IntOctagon::offset(double distance) const {
  int width = static_cast<int32_t>(javaRound(distance));
  if (width == 0) return selfOct();
  int diaWidth = static_cast<int32_t>(javaRound(Limits::sqrt2 * distance));
  IntOctagon result(leftX - width, bottomY - width, rightX + width, topY + width,
                    upperLeftDiagonalX - diaWidth, lowerRightDiagonalX + diaWidth,
                    lowerLeftDiagonalX - diaWidth, upperRightDiagonalX + diaWidth);
  return result.normalize();
}

bool IntOctagon::contains(const RegularTileShape& other) const {
  return other.isContainedIn(*this);
}

bool IntOctagon::contains(const FloatPoint& point) const {
  if (leftX > point.x || bottomY > point.y || rightX < point.x || topY < point.y) return false;
  double tmp1 = point.x - point.y;
  double tmp2 = point.x + point.y;
  return upperLeftDiagonalX <= tmp1 && lowerRightDiagonalX >= tmp1 &&
         lowerLeftDiagonalX <= tmp2 && upperRightDiagonalX >= tmp2;
}

RegularTileShapePtr IntOctagon::unionImpl(const RegularTileShape& other) const {
  return other.unionWith(*this);
}

IntOctagonPtr IntOctagon::unionWith(const IntOctagon& other) const {
  return IntOctagon::make(std::min(leftX, other.leftX), std::min(bottomY, other.bottomY),
                          std::max(rightX, other.rightX), std::max(topY, other.topY),
                          std::min(upperLeftDiagonalX, other.upperLeftDiagonalX),
                          std::max(lowerRightDiagonalX, other.lowerRightDiagonalX),
                          std::min(lowerLeftDiagonalX, other.lowerLeftDiagonalX),
                          std::max(upperRightDiagonalX, other.upperRightDiagonalX));
}

IntOctagonPtr IntOctagon::unionWith(const IntBox& other) const {
  return unionWith(*other.toIntOctagon());
}

TileShapePtr IntOctagon::intersectionImpl(const TileShape& other) const {
  return other.intersection(*this);
}

SimplexPtr IntOctagon::intersection(const Simplex& other) const {
  return other.intersection(*this);
}

TileShapePtr IntOctagon::intersectionImpl(const Simplex& other) const {
  return intersection(other);
}

IntOctagonPtr IntOctagon::intersection(const IntOctagon& other) const {
  IntOctagon result(std::max(leftX, other.leftX), std::max(bottomY, other.bottomY),
                    std::min(rightX, other.rightX), std::min(topY, other.topY),
                    std::max(upperLeftDiagonalX, other.upperLeftDiagonalX),
                    std::min(lowerRightDiagonalX, other.lowerRightDiagonalX),
                    std::max(lowerLeftDiagonalX, other.lowerLeftDiagonalX),
                    std::min(upperRightDiagonalX, other.upperRightDiagonalX));
  return result.normalize();
}

IntOctagonPtr IntOctagon::intersection(const IntBox& other) const {
  return intersection(*other.toIntOctagon());
}

IntOctagonPtr IntOctagon::normalize() const {
  if (leftX > rightX || bottomY > topY || lowerLeftDiagonalX > upperRightDiagonalX ||
      upperLeftDiagonalX > lowerRightDiagonalX) {
    return EMPTY();
  }
  int newLx = leftX;
  int newRx = rightX;
  int newLy = bottomY;
  int newUy = topY;
  int newLlx = lowerLeftDiagonalX;
  int newUlx = upperLeftDiagonalX;
  int newLrx = lowerRightDiagonalX;
  int newUrx = upperRightDiagonalX;

  if (newLx < newLlx - newUy) newLx = newLlx - newUy;
  if (newLx < newUlx + newLy) newLx = newUlx + newLy;
  if (newRx > newUrx - newLy) newRx = newUrx - newLy;
  if (newRx > newLrx + newUy) newRx = newLrx + newUy;
  if (newLy < newLx - newLrx) newLy = newLx - newLrx;
  if (newLy < newLlx - newRx) newLy = newLlx - newRx;
  if (newUy > newUrx - newLx) newUy = newUrx - newLx;
  if (newUy > newRx - newUlx) newUy = newRx - newUlx;
  if (newLlx - newLx < newLy) newLlx = newLx + newLy;
  if (newRx - newLrx < newLy) newLrx = newRx - newLy;
  if (newUrx - newRx > newUy) newUrx = newUy + newRx;
  if (newLx - newUlx > newUy) newUlx = newLx - newUy;

  int diagUpperY = javaDoubleToInt(std::ceil((newUrx - newUlx) / 2.0));
  if (newUy > diagUpperY) newUy = diagUpperY;
  int diagLowerY = javaDoubleToInt(std::floor((newLlx - newLrx) / 2.0));
  if (newLy < diagLowerY) newLy = diagLowerY;
  int diagRightX = javaDoubleToInt(std::ceil((newUrx + newLrx) / 2.0));
  if (newRx > diagRightX) newRx = diagRightX;
  int diagLeftX = javaDoubleToInt(std::floor((newLlx + newUlx) / 2.0));
  if (newLx < diagLeftX) newLx = diagLeftX;

  if (newLx > newRx || newLy > newUy || newLlx > newUrx || newUlx > newLrx) {
    return EMPTY();
  }
  if (leftX == newLx && rightX == newRx && bottomY == newLy && topY == newUy &&
      lowerLeftDiagonalX == newLlx && upperLeftDiagonalX == newUlx &&
      lowerRightDiagonalX == newLrx && upperRightDiagonalX == newUrx) {
    // Java returns `this`; a stack instance (as in offset()) has no shared owner, so copy it.
    if (weak_from_this().expired()) {
      return IntOctagon::make(leftX, bottomY, rightX, topY, upperLeftDiagonalX,
                              lowerRightDiagonalX, lowerLeftDiagonalX, upperRightDiagonalX);
    }
    return selfOct();
  }
  return IntOctagon::make(newLx, newLy, newRx, newUy, newUlx, newLrx, newLlx, newUrx);
}

bool IntOctagon::isNormalized() const {
  IntOctagonPtr on = this->normalize();
  return leftX == on->leftX && bottomY == on->bottomY && rightX == on->rightX &&
         topY == on->topY && lowerLeftDiagonalX == on->lowerLeftDiagonalX &&
         lowerRightDiagonalX == on->lowerRightDiagonalX &&
         upperLeftDiagonalX == on->upperLeftDiagonalX &&
         upperRightDiagonalX == on->upperRightDiagonalX;
}

SimplexPtr IntOctagon::toSimplex() const {
  if (isEmpty()) return Simplex::EMPTY();
  datastructures::callOnce(simplexOnce_, [this] {
    std::vector<LinePtr> lines(8);
    for (int i = 0; i < 8; i++) {
      lines[static_cast<size_t>(i)] = borderLine(i);
    }
    Simplex currentSimplex(lines);
    precalculatedToSimplex_ = currentSimplex.removeRedundantLines();
  });
  return precalculatedToSimplex_;
}

RegularTileShapePtr IntOctagon::boundingShapeImpl(const ShapeBoundingDirections& dirs) const {
  return dirs.bounds(*this);
}

Side IntOctagon::sideOfBorderLine(int x, int y, int borderLineNo) const {
  int tmp;
  switch (borderLineNo) {
    case 0: tmp = this->bottomY - y; break;
    case 1: tmp = x - y - this->lowerRightDiagonalX; break;
    case 2: tmp = x - this->rightX; break;
    case 3: tmp = x + y - this->upperRightDiagonalX; break;
    case 4: tmp = y - this->topY; break;
    case 5: tmp = this->upperLeftDiagonalX + y - x; break;
    case 6: tmp = this->leftX - x; break;
    case 7: tmp = this->lowerLeftDiagonalX - x - y; break;
    default:
      FRLogger::warn("IntOctagon.sideOfBorderLine: borderLineNo out of range");
      tmp = 0;
  }
  if (tmp < 0) return Side::ON_THE_LEFT;
  if (tmp > 0) return Side::ON_THE_RIGHT;
  return Side::COLLINEAR;
}

bool IntOctagon::isContainedIn(const IntBox& box) const {
  return leftX >= box.ll->x && bottomY >= box.ll->y && rightX <= box.ur->x && topY <= box.ur->y;
}

bool IntOctagon::isContainedIn(const IntOctagon& other) const {
  return leftX >= other.leftX && bottomY >= other.bottomY && rightX <= other.rightX &&
         topY <= other.topY && lowerLeftDiagonalX >= other.lowerLeftDiagonalX &&
         upperLeftDiagonalX >= other.upperLeftDiagonalX &&
         lowerRightDiagonalX <= other.lowerRightDiagonalX &&
         upperRightDiagonalX <= other.upperRightDiagonalX;
}

bool IntOctagon::intersects(const Shape& other) const { return other.intersects(*this); }

bool IntOctagon::intersects(const IntBox& other) const {
  return intersects(*other.toIntOctagon());
}

bool IntOctagon::intersects(const IntOctagon& other) const {
  int isLx = std::max(other.leftX, this->leftX);
  int isRx = std::min(other.rightX, this->rightX);
  if (isLx > isRx) return false;
  int isLy = std::max(other.bottomY, this->bottomY);
  int isUy = std::min(other.topY, this->topY);
  if (isLy > isUy) return false;
  int isLlx = std::max(other.lowerLeftDiagonalX, this->lowerLeftDiagonalX);
  int isUrx = std::min(other.upperRightDiagonalX, this->upperRightDiagonalX);
  if (isLlx > isUrx) return false;
  int isUlx = std::max(other.upperLeftDiagonalX, this->upperLeftDiagonalX);
  int isLrx = std::min(other.lowerRightDiagonalX, this->lowerRightDiagonalX);
  return isUlx <= isLrx;
}

bool IntOctagon::intersects(const Simplex& other) const { return other.intersects(*this); }

bool IntOctagon::intersects(const Circle& other) const { return other.intersects(*this); }

bool IntOctagon::overlaps(const IntOctagon& other) const {
  int isLx = std::max(other.leftX, this->leftX);
  int isRx = std::min(other.rightX, this->rightX);
  if (isLx >= isRx) return false;
  int isLy = std::max(other.bottomY, this->bottomY);
  int isUy = std::min(other.topY, this->topY);
  if (isLy >= isUy) return false;
  int isLlx = std::max(other.lowerLeftDiagonalX, this->lowerLeftDiagonalX);
  int isUrx = std::min(other.upperRightDiagonalX, this->upperRightDiagonalX);
  if (isLlx >= isUrx) return false;
  int isUlx = std::max(other.upperLeftDiagonalX, this->upperLeftDiagonalX);
  int isLrx = std::min(other.lowerRightDiagonalX, this->lowerRightDiagonalX);
  return isUlx < isLrx;
}

int IntOctagon::leftXValue(int y) const {
  int result = std::max(leftX, upperLeftDiagonalX + y);
  return std::max(result, lowerLeftDiagonalX - y);
}

int IntOctagon::rightXValue(int y) const {
  int result = std::min(rightX, upperRightDiagonalX - y);
  return std::min(result, lowerRightDiagonalX + y);
}

int IntOctagon::lowerYValue(int x) const {
  int result = std::max(bottomY, lowerLeftDiagonalX - x);
  return std::max(result, x - lowerRightDiagonalX);
}

int IntOctagon::upperYValue(int x) const {
  int result = std::min(topY, x - upperLeftDiagonalX);
  return std::min(result, upperRightDiagonalX - x);
}

Side IntOctagon::compare(const RegularTileShape& other, int edgeIndex) const {
  Side result = other.compare(*this, edgeIndex);
  return side::negate(result);
}

Side IntOctagon::compare(const IntOctagon& other, int edgeIndex) const {
  // biggerIsLeft: ON_THE_LEFT if this value is bigger than the other value.
  auto cmp = [](int a, int b, bool biggerIsLeft) {
    if (a == b) return Side::COLLINEAR;
    return ((a > b) == biggerIsLeft) ? Side::ON_THE_LEFT : Side::ON_THE_RIGHT;
  };
  switch (edgeIndex) {
    case 0: return cmp(bottomY, other.bottomY, true);
    case 1: return cmp(lowerRightDiagonalX, other.lowerRightDiagonalX, false);
    case 2: return cmp(rightX, other.rightX, false);
    case 3: return cmp(upperRightDiagonalX, other.upperRightDiagonalX, false);
    case 4: return cmp(topY, other.topY, false);
    case 5: return cmp(upperLeftDiagonalX, other.upperLeftDiagonalX, true);
    case 6: return cmp(leftX, other.leftX, true);
    case 7: return cmp(lowerLeftDiagonalX, other.lowerLeftDiagonalX, true);
    default: throw std::invalid_argument("IntBox.compare: edgeIndex out of range");
  }
}

Side IntOctagon::compare(const IntBox& other, int edgeIndex) const {
  return compare(*other.toIntOctagon(), edgeIndex);
}

int IntOctagon::borderLineIndex(const Line& line) const {
  FRLogger::warn("edge_index_of_line not yet implemented for octagons");
  return -1;
}

IntPointPtr IntOctagon::borderPoint(const IntPoint& point, FortyfiveDegreeDirection dir) const {
  int resultX;
  int resultY;
  switch (dir) {
    case FortyfiveDegreeDirection::RIGHT:
      resultX = std::min(rightX, upperRightDiagonalX - point.y);
      resultX = std::min(resultX, lowerRightDiagonalX + point.y);
      resultY = point.y;
      break;
    case FortyfiveDegreeDirection::LEFT:
      resultX = std::max(leftX, upperLeftDiagonalX + point.y);
      resultX = std::max(resultX, lowerLeftDiagonalX - point.y);
      resultY = point.y;
      break;
    case FortyfiveDegreeDirection::UP:
      resultX = point.x;
      resultY = std::min(topY, point.x - upperLeftDiagonalX);
      resultY = std::min(resultY, upperRightDiagonalX - point.x);
      break;
    case FortyfiveDegreeDirection::DOWN:
      resultX = point.x;
      resultY = std::max(bottomY, lowerLeftDiagonalX - point.x);
      resultY = std::max(resultY, point.x - lowerRightDiagonalX);
      break;
    case FortyfiveDegreeDirection::RIGHT45:
      resultX = javaDoubleToInt(std::ceil(0.5 * (point.x - point.y + upperRightDiagonalX)));
      resultX = std::min(resultX, rightX);
      resultX = std::min(resultX, point.x - point.y + topY);
      resultY = point.y - point.x + resultX;
      break;
    case FortyfiveDegreeDirection::UP45:
      resultX = javaDoubleToInt(std::floor(0.5 * (point.x + point.y + upperLeftDiagonalX)));
      resultX = std::max(resultX, leftX);
      resultX = std::max(resultX, point.x + point.y - topY);
      resultY = point.y + point.x - resultX;
      break;
    case FortyfiveDegreeDirection::LEFT45:
      resultX = javaDoubleToInt(std::floor(0.5 * (point.x - point.y + lowerLeftDiagonalX)));
      resultX = std::max(resultX, leftX);
      resultX = std::max(resultX, point.x - point.y + bottomY);
      resultY = point.y - point.x + resultX;
      break;
    case FortyfiveDegreeDirection::DOWN45:
      resultX = javaDoubleToInt(std::ceil(0.5 * (point.x + point.y + lowerRightDiagonalX)));
      resultX = std::min(resultX, rightX);
      resultX = std::min(resultX, point.x + point.y - bottomY);
      resultY = point.y + point.x - resultX;
      break;
    default:
      FRLogger::warn("IntOctagon.border_point: unexpected 45 degree direction");
      resultX = 0;
      resultY = 0;
  }
  return IntPoint::make(resultX, resultY);
}

std::vector<IntPointPtr> IntOctagon::nearestBorderProjections(const IntPoint& point,
                                                              int maxResultPoints) const {
  if (!this->contains(point) || maxResultPoints <= 0) return {};
  maxResultPoints = std::min(maxResultPoints, 8);
  std::vector<IntPointPtr> result(static_cast<size_t>(maxResultPoints));
  std::vector<double> minDist(static_cast<size_t>(maxResultPoints),
                              std::numeric_limits<double>::max());
  FloatPoint insidePoint = point.toFloat();
  for (int d = 0; d < 8; d++) {
    auto currentDirection = static_cast<FortyfiveDegreeDirection>(d);
    IntPointPtr currentBorderPoint = borderPoint(point, currentDirection);
    double currentDistance = insidePoint.distanceSquare(currentBorderPoint->toFloat());
    for (int i = 0; i < maxResultPoints; i++) {
      if (currentDistance < minDist[static_cast<size_t>(i)]) {
        for (int k = maxResultPoints - 1; k > i; k--) {
          minDist[static_cast<size_t>(k)] = minDist[static_cast<size_t>(k - 1)];
          result[static_cast<size_t>(k)] = result[static_cast<size_t>(k - 1)];
        }
        minDist[static_cast<size_t>(i)] = currentDistance;
        result[static_cast<size_t>(i)] = currentBorderPoint;
        break;
      }
    }
  }
  return result;
}

Side IntOctagon::borderLineSideOf(const FloatPoint& point, int lineIndex,
                                  double tolerance) const {
  // Returns ON_THE_RIGHT if inner > tolerance, ON_THE_LEFT if inner < -tolerance.
  auto classify = [tolerance](double inner) {
    if (inner > tolerance) return Side::ON_THE_RIGHT;
    if (inner < -tolerance) return Side::ON_THE_LEFT;
    return Side::COLLINEAR;
  };
  switch (lineIndex) {
    case 0:
      if (point.y > this->bottomY + tolerance) return Side::ON_THE_RIGHT;
      if (point.y < this->bottomY - tolerance) return Side::ON_THE_LEFT;
      return Side::COLLINEAR;
    case 2:
      if (point.x < this->rightX - tolerance) return Side::ON_THE_RIGHT;
      if (point.x > this->rightX + tolerance) return Side::ON_THE_LEFT;
      return Side::COLLINEAR;
    case 4:
      if (point.y < this->topY - tolerance) return Side::ON_THE_RIGHT;
      if (point.y > this->topY + tolerance) return Side::ON_THE_LEFT;
      return Side::COLLINEAR;
    case 6:
      if (point.x > this->leftX + tolerance) return Side::ON_THE_RIGHT;
      if (point.x < this->leftX - tolerance) return Side::ON_THE_LEFT;
      return Side::COLLINEAR;
    case 1: return classify(point.y - point.x + lowerRightDiagonalX);
    case 3: return classify(-(point.x + point.y - upperRightDiagonalX));
    case 5: return classify(-(point.y - point.x + upperLeftDiagonalX));
    case 7: return classify(point.x + point.y - lowerLeftDiagonalX);
    default:
      FRLogger::warn("IntOctagon.borderLineSideOf: lineIndex out of range");
      return Side::COLLINEAR;
  }
}

bool IntOctagon::isIntBox() const {
  if (lowerLeftDiagonalX != leftX + bottomY) return false;
  if (lowerRightDiagonalX != rightX - bottomY) return false;
  if (upperRightDiagonalX != rightX + topY) return false;
  return upperLeftDiagonalX == leftX - topY;
}

TileShapePtr IntOctagon::simplifyImpl() const {
  if (this->isIntBox()) return this->boundingBox();
  return selfTile();
}

std::vector<TileShapePtr> IntOctagon::cutout(const TileShape& shape) const {
  return shape.cutoutFrom(*this);
}

std::vector<TileShapePtr> IntOctagon::cutoutFrom(const Simplex& simplex) const {
  return this->toSimplex()->cutoutFrom(simplex);
}

std::string IntOctagon::toString() const {
  return "IntOctagon(leftX=" + std::to_string(leftX) + ", bottomY=" + std::to_string(bottomY) +
         ", rightX=" + std::to_string(rightX) + ", topY=" + std::to_string(topY) +
         ", upperLeftDiagonalX=" + std::to_string(upperLeftDiagonalX) +
         ", lowerRightDiagonalX=" + std::to_string(lowerRightDiagonalX) +
         ", lowerLeftDiagonalX=" + std::to_string(lowerLeftDiagonalX) +
         ", upperRightDiagonalX=" + std::to_string(upperRightDiagonalX) + ")";
}

// ---- cutoutFrom(IntBox) and cutoutFrom(IntOctagon): mechanically translated from Java ----

std::vector<TileShapePtr> IntOctagon::cutoutFrom(const IntBox& d) const {
  IntOctagonPtr c = this->intersection(d);
  if (this->isEmpty() || c->dimension() < this->dimension()) {
    return {d.toIntOctagon()};
  }
  IntBoxPtr boxes[4];
  boxes[0] =
      IntBox::make(d.ll->x, c->lowerLeftDiagonalX - c->leftX, c->leftX, c->leftX - c->upperLeftDiagonalX);
  boxes[1] =
      IntBox::make(
          c->rightX, c->rightX - c->lowerRightDiagonalX, d.ur->x, c->upperRightDiagonalX - c->rightX);
  boxes[2] =
      IntBox::make(
          c->lowerLeftDiagonalX - c->bottomY, d.ll->y, c->lowerRightDiagonalX + c->bottomY, c->bottomY);
  boxes[3] =
      IntBox::make(c->upperLeftDiagonalX + c->topY, c->topY, c->upperRightDiagonalX - c->topY, d.ur->y);
  IntOctagonPtr octagons[4];
  IntOctagonPtr currentOct =
      IntOctagon::make(
          d.ll->x,
          boxes[0]->ur->y,
          boxes[3]->ll->x,
          d.ur->y,
          -Limits::CRIT_INT,
          c->upperLeftDiagonalX,
          -Limits::CRIT_INT,
          Limits::CRIT_INT);
  octagons[0] = currentOct->normalize();
  currentOct =
      IntOctagon::make(
          d.ll->x,
          d.ll->y,
          boxes[2]->ll->x,
          boxes[0]->ll->y,
          -Limits::CRIT_INT,
          Limits::CRIT_INT,
          -Limits::CRIT_INT,
          c->lowerLeftDiagonalX);
  octagons[1] = currentOct->normalize();
  currentOct =
      IntOctagon::make(
          boxes[2]->ur->x,
          d.ll->y,
          d.ur->x,
          boxes[1]->ll->y,
          c->lowerRightDiagonalX,
          Limits::CRIT_INT,
          -Limits::CRIT_INT,
          Limits::CRIT_INT);
  octagons[2] = currentOct->normalize();
  currentOct =
      IntOctagon::make(
          boxes[3]->ur->x,
          boxes[1]->ur->y,
          d.ur->x,
          d.ur->y,
          -Limits::CRIT_INT,
          Limits::CRIT_INT,
          c->upperRightDiagonalX,
          Limits::CRIT_INT);
  octagons[3] = currentOct->normalize();
  IntBoxPtr b = boxes[0];
  IntOctagonPtr o = octagons[0];
  if (b->ur->x - b->ll->x > o->topY - o->bottomY) {
    boxes[0] = IntBox::make(b->ll->x, b->ll->y, b->ur->x, o->topY);
    currentOct =
        IntOctagon::make(
            b->ur->x,
            o->bottomY,
            o->rightX,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[0] = currentOct->normalize();
  }
  b = boxes[3];
  o = octagons[0];
  if (b->ur->y - b->ll->y > o->rightX - o->leftX) {
    boxes[3] = IntBox::make(o->leftX, b->ll->y, b->ur->x, b->ur->y);
    currentOct =
        IntOctagon::make(
            o->leftX,
            o->bottomY,
            o->rightX,
            b->ll->y,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[0] = currentOct->normalize();
  }
  b = boxes[3];
  o = octagons[3];
  if (b->ur->y - b->ll->y > o->rightX - o->leftX) {
    boxes[3] = IntBox::make(b->ll->x, b->ll->y, o->rightX, b->ur->y);
    currentOct =
        IntOctagon::make(
            o->leftX,
            o->bottomY,
            o->rightX,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[3] = currentOct->normalize();
  }
  b = boxes[1];
  o = octagons[3];
  if (b->ur->x - b->ll->x > o->topY - o->bottomY) {
    boxes[1] = IntBox::make(b->ll->x, b->ll->y, b->ur->x, o->topY);
    currentOct =
        IntOctagon::make(
            o->leftX,
            o->bottomY,
            b->ll->x,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[3] = currentOct->normalize();
  }
  b = boxes[1];
  o = octagons[2];
  if (b->ur->x - b->ll->x > o->topY - o->bottomY) {
    boxes[1] = IntBox::make(b->ll->x, o->bottomY, b->ur->x, b->ur->y);
    currentOct =
        IntOctagon::make(
            o->leftX,
            o->bottomY,
            b->ll->x,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[2] = currentOct->normalize();
  }
  b = boxes[2];
  o = octagons[2];
  if (b->ur->y - b->ll->y > o->rightX - o->leftX) {
    boxes[2] = IntBox::make(b->ll->x, b->ll->y, o->rightX, b->ur->y);
    currentOct =
        IntOctagon::make(
            o->leftX,
            b->ur->y,
            o->rightX,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[2] = currentOct->normalize();
  }
  b = boxes[2];
  o = octagons[1];
  if (b->ur->y - b->ll->y > o->rightX - o->leftX) {
    boxes[2] = IntBox::make(o->leftX, b->ll->y, b->ur->x, b->ur->y);
    currentOct =
        IntOctagon::make(
            o->leftX,
            b->ur->y,
            o->rightX,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[1] = currentOct->normalize();
  }
  b = boxes[0];
  o = octagons[1];
  if (b->ur->x - b->ll->x > o->topY - o->bottomY) {
    boxes[0] = IntBox::make(b->ll->x, o->bottomY, b->ur->x, b->ur->y);
    currentOct =
        IntOctagon::make(
            b->ur->x,
            o->bottomY,
            o->rightX,
            o->topY,
            o->upperLeftDiagonalX,
            o->lowerRightDiagonalX,
            o->lowerLeftDiagonalX,
            o->upperRightDiagonalX);
    octagons[1] = currentOct->normalize();
  }
  std::vector<TileShapePtr> result;
  for (int i = 0; i < 4; i++) {
    result.push_back(boxes[i]->toIntOctagon());
  }
  for (int i = 0; i < 4; i++) {
    result.push_back(octagons[i]);
  }
  return result;
}
std::vector<TileShapePtr> IntOctagon::cutoutFrom(const IntOctagon& d) const {
  IntOctagonPtr c = this->intersection(d);
  if (this->isEmpty() || c->dimension() < this->dimension()) {
    return {d.selfTile()};
  }
  IntOctagonPtr result[8];
  int tmp = c->lowerLeftDiagonalX - c->leftX;
  result[0] =
      IntOctagon::make(
          d.leftX,
          tmp,
          c->leftX,
          c->leftX - c->upperLeftDiagonalX,
          d.upperLeftDiagonalX,
          d.lowerRightDiagonalX,
          d.lowerLeftDiagonalX,
          d.upperRightDiagonalX);
  int tmp2 = c->lowerLeftDiagonalX - c->bottomY;
  result[1] =
      IntOctagon::make(
          d.leftX,
          d.bottomY,
          tmp2,
          tmp,
          d.upperLeftDiagonalX,
          d.lowerRightDiagonalX,
          d.lowerLeftDiagonalX,
          c->lowerLeftDiagonalX);
  tmp = c->lowerRightDiagonalX + c->bottomY;
  result[2] =
      IntOctagon::make(
          tmp2,
          d.bottomY,
          tmp,
          c->bottomY,
          d.upperLeftDiagonalX,
          d.lowerRightDiagonalX,
          d.lowerLeftDiagonalX,
          d.upperRightDiagonalX);
  tmp2 = c->rightX - c->lowerRightDiagonalX;
  result[3] =
      IntOctagon::make(
          tmp,
          d.bottomY,
          d.rightX,
          tmp2,
          c->lowerRightDiagonalX,
          d.lowerRightDiagonalX,
          d.lowerLeftDiagonalX,
          d.upperRightDiagonalX);
  tmp = c->upperRightDiagonalX - c->rightX;
  result[4] =
      IntOctagon::make(
          c->rightX,
          tmp2,
          d.rightX,
          tmp,
          d.upperLeftDiagonalX,
          d.lowerRightDiagonalX,
          d.lowerLeftDiagonalX,
          d.upperRightDiagonalX);
  tmp2 = c->upperRightDiagonalX - c->topY;
  result[5] =
      IntOctagon::make(
          tmp2,
          tmp,
          d.rightX,
          d.topY,
          d.upperLeftDiagonalX,
          d.lowerRightDiagonalX,
          c->upperRightDiagonalX,
          d.upperRightDiagonalX);
  tmp = c->upperLeftDiagonalX + c->topY;
  result[6] =
      IntOctagon::make(
          tmp,
          c->topY,
          tmp2,
          d.topY,
          d.upperLeftDiagonalX,
          d.lowerRightDiagonalX,
          d.lowerLeftDiagonalX,
          d.upperRightDiagonalX);
  tmp2 = c->leftX - c->upperLeftDiagonalX;
  result[7] =
      IntOctagon::make(
          d.leftX,
          tmp2,
          tmp,
          d.topY,
          d.upperLeftDiagonalX,
          c->upperLeftDiagonalX,
          d.lowerLeftDiagonalX,
          d.upperRightDiagonalX);
  for (int i = 0; i < 8; i++) {
    result[i] = result[i]->normalize();
  }
  IntOctagonPtr curr1 = result[0];
  IntOctagonPtr curr2 = result[7];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr1->rightX - curr1->leftXValue(curr1->topY)
          > curr2->upperYValue(curr1->rightX) - curr2->bottomY) {
    curr1 =
        IntOctagon::make(
            std::min(curr1->leftX, curr2->leftX),
            curr1->bottomY,
            curr1->rightX,
            curr2->topY,
            curr2->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    curr2 =
        IntOctagon::make(
            curr1->rightX,
            curr2->bottomY,
            curr2->rightX,
            curr2->topY,
            curr2->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    result[0] = curr1->normalize();
    result[7] = curr2->normalize();
  }
  curr1 = result[7];
  curr2 = result[6];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr2->upperYValue(curr1->rightX) - curr2->bottomY
          > curr1->rightX - curr1->leftXValue(curr2->bottomY)) {
    curr2 =
        IntOctagon::make(
            curr1->leftX,
            curr2->bottomY,
            curr2->rightX,
            std::max(curr2->topY, curr1->topY),
            curr1->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    curr1 =
        IntOctagon::make(
            curr1->leftX,
            curr1->bottomY,
            curr1->rightX,
            curr2->bottomY,
            curr1->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    result[7] = curr1->normalize();
    result[6] = curr2->normalize();
  }
  curr1 = result[6];
  curr2 = result[5];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr2->upperYValue(curr1->rightX) - curr1->bottomY
          > curr2->rightXValue(curr1->bottomY) - curr2->leftX) {
    curr1 =
        IntOctagon::make(
            curr1->leftX,
            curr1->bottomY,
            curr2->rightX,
            std::max(curr2->topY, curr1->topY),
            curr1->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    curr2 =
        IntOctagon::make(
            curr2->leftX,
            curr2->bottomY,
            curr2->rightX,
            curr1->bottomY,
            curr2->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    result[6] = curr1->normalize();
    result[5] = curr2->normalize();
  }
  curr1 = result[5];
  curr2 = result[4];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr2->rightXValue(curr2->topY) - curr2->leftX
          > curr1->upperYValue(curr2->leftX) - curr2->topY) {
    curr2 =
        IntOctagon::make(
            curr2->leftX,
            curr2->bottomY,
            std::max(curr2->rightX, curr1->rightX),
            curr1->topY,
            curr1->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    curr1 =
        IntOctagon::make(
            curr1->leftX,
            curr1->bottomY,
            curr2->leftX,
            curr1->topY,
            curr1->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    result[5] = curr1->normalize();
    result[4] = curr2->normalize();
  }
  curr1 = result[4];
  curr2 = result[3];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr1->rightXValue(curr1->bottomY) - curr1->leftX
          > curr1->bottomY - curr2->lowerYValue(curr1->leftX)) {
    curr1 =
        IntOctagon::make(
            curr1->leftX,
            curr2->bottomY,
            std::max(curr2->rightX, curr1->rightX),
            curr1->topY,
            curr1->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    curr2 =
        IntOctagon::make(
            curr2->leftX,
            curr2->bottomY,
            curr1->leftX,
            curr2->topY,
            curr2->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    result[4] = curr1->normalize();
    result[3] = curr2->normalize();
  }
  curr1 = result[3];
  curr2 = result[2];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr2->topY - curr2->lowerYValue(curr2->rightX)
          > curr1->rightXValue(curr2->topY) - curr2->rightX) {
    curr2 =
        IntOctagon::make(
            curr2->leftX,
            std::min(curr1->bottomY, curr2->bottomY),
            curr1->rightX,
            curr2->topY,
            curr2->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    curr1 =
        IntOctagon::make(
            curr1->leftX,
            curr2->topY,
            curr1->rightX,
            curr1->topY,
            curr1->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    result[3] = curr1->normalize();
    result[2] = curr2->normalize();
  }
  curr1 = result[2];
  curr2 = result[1];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr1->topY - curr1->lowerYValue(curr1->leftX)
          > curr1->leftX - curr2->leftXValue(curr1->topY)) {
    curr1 =
        IntOctagon::make(
            curr2->leftX,
            std::min(curr1->bottomY, curr2->bottomY),
            curr1->rightX,
            curr1->topY,
            curr2->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    curr2 =
        IntOctagon::make(
            curr2->leftX,
            curr1->topY,
            curr2->rightX,
            curr2->topY,
            curr2->upperLeftDiagonalX,
            curr2->lowerRightDiagonalX,
            curr2->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    result[2] = curr1->normalize();
    result[1] = curr2->normalize();
  }
  curr1 = result[1];
  curr2 = result[0];
  if (!(curr1->isEmpty() || curr2->isEmpty())
      && curr2->rightX - curr2->leftXValue(curr2->bottomY)
          > curr2->bottomY - curr1->lowerYValue(curr2->rightX)) {
    curr2 =
        IntOctagon::make(
            std::min(curr2->leftX, curr1->leftX),
            curr1->bottomY,
            curr2->rightX,
            curr2->topY,
            curr2->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr2->upperRightDiagonalX);
    curr1 =
        IntOctagon::make(
            curr2->rightX,
            curr1->bottomY,
            curr1->rightX,
            curr1->topY,
            curr1->upperLeftDiagonalX,
            curr1->lowerRightDiagonalX,
            curr1->lowerLeftDiagonalX,
            curr1->upperRightDiagonalX);
    result[1] = curr1->normalize();
    result[0] = curr2->normalize();
  }
  return std::vector<TileShapePtr>(std::begin(result), std::end(result));
}

}  // namespace freerouting::geometry::planar
