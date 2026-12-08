// Port of app.freerouting.geometry.planar.IntBox
#include "freerouting/geometry/planar/IntBox.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace freerouting::geometry::planar {

const IntBoxPtr& IntBox::EMPTY() {
  static const IntBoxPtr empty =
      IntBox::make(Limits::CRIT_INT, Limits::CRIT_INT, -Limits::CRIT_INT, -Limits::CRIT_INT);
  return empty;
}

IntBox::IntBox(int lowerLeftX, int lowerLeftY, int upperRightX, int upperRightY)
    : ll(IntPoint::make(lowerLeftX, lowerLeftY)), ur(IntPoint::make(upperRightX, upperRightY)) {}

std::string IntBox::toString() const {
  return "IntBox(ll=" + ll->toString() + ", ur=" + ur->toString() + ")";
}

double IntBox::maxWidth() const { return std::max(ur->x - ll->x, ur->y - ll->y); }
double IntBox::minWidth() const { return std::min(ur->x - ll->x, ur->y - ll->y); }

double IntBox::area() const {
  return static_cast<double>(ur->x - ll->x) * static_cast<double>(ur->y - ll->y);
}

double IntBox::circumference() const { return 2 * ((ur->x - ll->x) + (ur->y - ll->y)); }

PointPtr IntBox::corner(int no) const { return cornerInt(no); }

IntPointPtr IntBox::cornerInt(int no) const {
  switch (no) {
    case 0: return ll;
    case 1: return IntPoint::make(ur->x, ll->y);
    case 2: return ur;
    case 3: return IntPoint::make(ll->x, ur->y);
    default: throw std::invalid_argument("IntBox.corner: no out of range");
  }
}

int IntBox::dimension() const {
  if (isEmpty()) return -1;
  if (ll->equals(*ur)) return 0;
  if (ur->x == ll->x || ll->y == ur->y) return 1;
  return 2;
}

bool IntBox::containsInside(const IntPoint& point) const {
  return point.x > ll->x && point.x < ur->x && point.y > ll->y && point.y < ur->y;
}

FloatPoint IntBox::nearestPoint(const FloatPoint& fromPoint) const {
  double x;
  if (fromPoint.x <= ll->x) {
    x = ll->x;
  } else if (fromPoint.x >= ur->x) {
    x = ur->x;
  } else {
    x = fromPoint.x;
  }
  double y;
  if (fromPoint.y <= ll->y) {
    y = ll->y;
  } else if (fromPoint.y >= ur->y) {
    y = ur->y;
  } else {
    y = fromPoint.y;
  }
  return FloatPoint(x, y);
}

std::vector<IntPointPtr> IntBox::nearestBorderProjections(const IntPoint& point,
                                                          int maxResultPoints) const {
  if (maxResultPoints <= 0) return {};
  maxResultPoints = std::min(maxResultPoints, 2);
  int lowerHorizontalDifference = point.x - ll->x;
  int upperHorizontalDifference = ur->x - point.x;
  int lowerVerticalDifference = point.y - ll->y;
  int upperVerticalDifference = ur->y - point.y;
  int minDiff;
  int secondMinDiff;
  int nearestProjectionX = point.x;
  int nearestProjectionY = point.y;
  int secondNearestProjectionX = point.x;
  int secondNearestProjectionY = point.y;
  if (lowerHorizontalDifference <= upperHorizontalDifference) {
    minDiff = lowerHorizontalDifference;
    secondMinDiff = upperHorizontalDifference;
    nearestProjectionX = ll->x;
    secondNearestProjectionX = ur->x;
  } else {
    minDiff = upperHorizontalDifference;
    secondMinDiff = lowerHorizontalDifference;
    nearestProjectionX = ur->x;
    secondNearestProjectionX = ll->x;
  }
  if (lowerVerticalDifference < minDiff) {
    secondMinDiff = minDiff;
    minDiff = lowerVerticalDifference;
    secondNearestProjectionX = nearestProjectionX;
    secondNearestProjectionY = nearestProjectionY;
    nearestProjectionX = point.x;
    nearestProjectionY = ll->y;
  } else if (lowerVerticalDifference < secondMinDiff) {
    secondMinDiff = lowerVerticalDifference;
    secondNearestProjectionX = point.x;
    secondNearestProjectionY = ll->y;
  }
  if (upperVerticalDifference < minDiff) {
    secondMinDiff = minDiff;
    minDiff = upperVerticalDifference;
    secondNearestProjectionX = nearestProjectionX;
    secondNearestProjectionY = nearestProjectionY;
    nearestProjectionX = point.x;
    nearestProjectionY = ur->y;
  } else if (upperVerticalDifference < secondMinDiff) {
    secondMinDiff = upperVerticalDifference;
    secondNearestProjectionX = point.x;
    secondNearestProjectionY = ur->y;
  }
  std::vector<IntPointPtr> result;
  result.push_back(IntPoint::make(nearestProjectionX, nearestProjectionY));
  if (maxResultPoints > 1) {
    result.push_back(IntPoint::make(secondNearestProjectionX, secondNearestProjectionY));
  }
  return result;
}

double IntBox::distance(const FloatPoint& fromPoint) const {
  return fromPoint.distance(nearestPoint(fromPoint));
}

double IntBox::weightedDistance(const IntBox& other, double horizontalWeight,
                                double verticalWeight) const {
  double maxLlX = std::max(this->ll->x, other.ll->x);
  double maxLlY = std::max(this->ll->y, other.ll->y);
  double minUrX = std::min(this->ur->x, other.ur->x);
  double minUrY = std::min(this->ur->y, other.ur->y);
  if (minUrX >= maxLlX) {
    return std::max(verticalWeight * (maxLlY - minUrY), 0.0);
  }
  if (minUrY >= maxLlY) {
    return std::max(horizontalWeight * (maxLlX - minUrX), 0.0);
  }
  double deltaX = (maxLlX - minUrX) * horizontalWeight;
  double deltaY = (maxLlY - minUrY) * verticalWeight;
  return std::sqrt(deltaX * deltaX + deltaY * deltaY);
}

int IntBox::getId() const { return 31 * ll->getId() + ur->getId(); }

IntOctagonPtr IntBox::boundingOctagon() const { return toIntOctagon(); }

RegularTileShapePtr IntBox::unionImpl(const RegularTileShape& other) const {
  return other.unionWith(*this);
}

IntBoxPtr IntBox::unionWith(const IntBox& other) const {
  int lowerLeftX = std::min(ll->x, other.ll->x);
  int lowerLeftY = std::min(ll->y, other.ll->y);
  int upperRightX = std::max(ur->x, other.ur->x);
  int upperRightY = std::max(ur->y, other.ur->y);
  return IntBox::make(lowerLeftX, lowerLeftY, upperRightX, upperRightY);
}

IntOctagonPtr IntBox::unionWith(const IntOctagon& other) const {
  return other.unionWith(*toIntOctagon());
}

RegularTileShapePtr IntBox::unionImpl(const IntBox& other) const { return unionWith(other); }
RegularTileShapePtr IntBox::unionImpl(const IntOctagon& other) const { return unionWith(other); }

IntBoxPtr IntBox::intersection(const IntBox& other) const {
  if (other.ll->x > ur->x) return EMPTY();
  if (other.ll->y > ur->y) return EMPTY();
  if (ll->x > other.ur->x) return EMPTY();
  if (ll->y > other.ur->y) return EMPTY();
  int lowerLeftX = std::max(ll->x, other.ll->x);
  int upperRightX = std::min(ur->x, other.ur->x);
  int lowerLeftY = std::max(ll->y, other.ll->y);
  int upperRightY = std::min(ur->y, other.ur->y);
  return IntBox::make(lowerLeftX, lowerLeftY, upperRightX, upperRightY);
}

IntOctagonPtr IntBox::intersection(const IntOctagon& other) const {
  return other.intersection(*this->toIntOctagon());
}

SimplexPtr IntBox::intersection(const Simplex& other) const {
  return other.intersection(*this->toSimplex());
}

TileShapePtr IntBox::intersectionImpl(const TileShape& other) const {
  return other.intersection(*this);
}
TileShapePtr IntBox::intersectionImpl(const IntBox& other) const { return intersection(other); }
TileShapePtr IntBox::intersectionImpl(const IntOctagon& other) const {
  return intersection(other);
}
TileShapePtr IntBox::intersectionImpl(const Simplex& other) const { return intersection(other); }

bool IntBox::intersects(const Shape& other) const { return other.intersects(*this); }

bool IntBox::intersects(const IntBox& other) const {
  if (other.ll->x > this->ur->x) return false;
  if (other.ll->y > this->ur->y) return false;
  if (this->ll->x > other.ur->x) return false;
  return this->ll->y <= other.ur->y;
}

bool IntBox::intersects(const IntOctagon& other) const {
  // Port only: same test as other.intersects(*toIntOctagon()) without allocating the octagon.
  return other.bounds().intersects(OctagonBounds::ofBox(ll->x, ll->y, ur->x, ur->y));
}

bool IntBox::intersects(const Simplex& other) const { return other.intersects(*toSimplex()); }

bool IntBox::intersects(const Circle& other) const { return other.intersects(*this); }

bool IntBox::overlaps(const IntBox& other) const {
  if (other.ll->x >= this->ur->x) return false;
  if (other.ll->y >= this->ur->y) return false;
  if (this->ll->x >= other.ur->x) return false;
  return this->ll->y < other.ur->y;
}

bool IntBox::contains(const RegularTileShape& other) const { return other.isContainedIn(*this); }

RegularTileShapePtr IntBox::boundingShapeImpl(const ShapeBoundingDirections& dirs) const {
  return dirs.bounds(*this);
}

IntOctagonPtr IntBox::enlarge(double offset) const { return boundingOctagon()->offset(offset); }

ShapePtr IntBox::enlargeImpl(double offset) const { return enlarge(offset); }

IntBoxPtr IntBox::translateBy(const Vector& relCoor) const {
  if (relCoor.equals(*Vector::ZERO())) return selfBox();
  IntVectorPtr translation = relCoor.toIntegerExact();
  auto newLl = as<IntPoint>(ll->translateBy(*translation));
  auto newUr = as<IntPoint>(ur->translateBy(*translation));
  return std::make_shared<const IntBox>(newLl, newUr);
}

IntBoxPtr IntBox::turn90Degree(int factor, const IntPoint& pole) const {
  auto p1 = as<IntPoint>(ll->turn90Degree(factor, pole));
  auto p2 = as<IntPoint>(ur->turn90Degree(factor, pole));
  int lowerLeftX = std::min(p1->x, p2->x);
  int lowerLeftY = std::min(p1->y, p2->y);
  int upperRightX = std::max(p1->x, p2->x);
  int upperRightY = std::max(p1->y, p2->y);
  return IntBox::make(lowerLeftX, lowerLeftY, upperRightX, upperRightY);
}

LinePtr IntBox::borderLine(int no) const {
  switch (no) {
    case 0: return Line::make(0, ll->y, 1, ll->y);   // lower boundary line
    case 1: return Line::make(ur->x, 0, ur->x, 1);   // right boundary line
    case 2: return Line::make(0, ur->y, -1, ur->y);  // upper boundary line
    case 3: return Line::make(ll->x, 0, ll->x, -1);  // left boundary line
    default: throw std::invalid_argument("IntBox.borderLine: no out of range");
  }
}

int IntBox::borderLineIndex(const Line& line) const {
  logger::FRLogger::warn("borderLineIndex not yet implemented for IntBoxes");
  return -1;
}

IntBoxPtr IntBox::offset(double dist) const {
  if (dist == 0 || isEmpty()) return selfBox();
  int roundedDistance = static_cast<int32_t>(javaRound(dist));
  return IntBox::make(ll->x - roundedDistance, ll->y - roundedDistance, ur->x + roundedDistance,
                      ur->y + roundedDistance);
}

IntBoxPtr IntBox::horizontalOffset(double dist) const {
  if (dist == 0 || isEmpty()) return selfBox();
  int roundedDistance = static_cast<int32_t>(javaRound(dist));
  return IntBox::make(ll->x - roundedDistance, ll->y, ur->x + roundedDistance, ur->y);
}

IntBoxPtr IntBox::verticalOffset(double dist) const {
  if (dist == 0 || isEmpty()) return selfBox();
  int roundedDistance = static_cast<int32_t>(javaRound(dist));
  return IntBox::make(ll->x, ll->y - roundedDistance, ur->x, ur->y + roundedDistance);
}

IntBoxPtr IntBox::shrink(int width) const {
  int lowerLeftX;
  int upperRightX;
  if (2 * width <= this->ur->x - this->ll->x) {
    lowerLeftX = this->ll->x + width;
    upperRightX = this->ur->x - width;
  } else {
    lowerLeftX = (this->ll->x + this->ur->x) / 2;
    upperRightX = lowerLeftX;
  }
  int lowerLeftY;
  int upperRightY;
  if (2 * width <= this->ur->y - this->ll->y) {
    lowerLeftY = this->ll->y + width;
    upperRightY = this->ur->y - width;
  } else {
    lowerLeftY = (this->ll->y + this->ur->y) / 2;
    upperRightY = lowerLeftY;
  }
  return IntBox::make(lowerLeftX, lowerLeftY, upperRightX, upperRightY);
}

Side IntBox::compare(const RegularTileShape& other, int edgeIndex) const {
  Side result = other.compare(*this, edgeIndex);
  return side::negate(result);
}

Side IntBox::compare(const IntBox& other, int edgeIndex) const {
  auto cmp = [](int a, int b, bool smallerIsLeft) {
    if (a == b) return Side::COLLINEAR;
    bool smaller = a < b;
    return (smaller == smallerIsLeft) ? Side::ON_THE_LEFT : Side::ON_THE_RIGHT;
  };
  switch (edgeIndex) {
    case 0: return cmp(ll->y, other.ll->y, false);
    case 1: return cmp(ur->x, other.ur->x, true);
    case 2: return cmp(ur->y, other.ur->y, true);
    case 3: return cmp(ll->x, other.ll->x, false);
    default: throw std::invalid_argument("IntBox.compare: edgeIndex out of range");
  }
}

Side IntBox::compare(const IntOctagon& other, int edgeIndex) const {
  return toIntOctagon()->compare(other, edgeIndex);
}

IntOctagonPtr IntBox::toIntOctagon() const {
  return std::make_shared<const IntOctagon>(ll->x, ll->y, ur->x, ur->y, ll->x - ur->y,
                                            ur->x - ll->y, ll->x + ll->y, ur->x + ur->y);
}

SimplexPtr IntBox::toSimplex() const {
  std::vector<LinePtr> lines;
  if (!isEmpty()) {
    lines.push_back(Line::getInstance(ll, *Direction::RIGHT()));
    lines.push_back(Line::getInstance(ur, *Direction::UP()));
    lines.push_back(Line::getInstance(ur, *Direction::LEFT()));
    lines.push_back(Line::getInstance(ll, *Direction::DOWN()));
  }
  return std::make_shared<const Simplex>(lines);
}

bool IntBox::isContainedIn(const IntBox& other) const {
  if (isEmpty() || this == &other) return true;
  return ll->x >= other.ll->x && ll->y >= other.ll->y && ur->x <= other.ur->x &&
         ur->y <= other.ur->y;
}

bool IntBox::isContainedIn(const IntOctagon& other) const {
  return other.contains(static_cast<const RegularTileShape&>(*toIntOctagon()));
}

bool IntBox::containsInInterior(const IntBox& other) const {
  if (other.isEmpty()) return true;
  return other.ll->x > ll->x && other.ll->y > ll->y && other.ur->x < ur->x &&
         other.ur->y < ur->y;
}

IntBoxPtr IntBox::nearestPart(const IntBox& fromBox) const {
  int llX = fromBox.ll->x >= this->ll->x ? fromBox.ll->x : std::min(fromBox.ur->x, this->ll->x);
  int urX = fromBox.ur->x <= this->ur->x ? fromBox.ur->x : std::max(fromBox.ll->x, this->ur->x);
  int llY = fromBox.ll->y >= this->ll->y ? fromBox.ll->y : std::min(fromBox.ur->y, this->ll->y);
  int urY = fromBox.ur->y <= this->ur->y ? fromBox.ur->y : std::max(fromBox.ll->y, this->ur->y);
  return IntBox::make(llX, llY, urX, urY);
}

std::vector<IntBoxPtr> IntBox::divideIntoSections(double maxSectionWidth) const {
  if (maxSectionWidth <= 0) return {};
  double length = this->ur->x - this->ll->x;
  double height = this->ur->y - this->ll->y;
  int xcount = javaDoubleToInt(std::ceil(length / maxSectionWidth));
  int ycount = javaDoubleToInt(std::ceil(height / maxSectionWidth));
  int sectionLengthX = javaDoubleToInt(std::ceil(length / xcount));
  int sectionLengthY = javaDoubleToInt(std::ceil(height / ycount));
  std::vector<IntBoxPtr> result;
  result.reserve(static_cast<size_t>(std::max(0, xcount * ycount)));
  for (int j = 0; j < ycount; j++) {
    int currentLowerLeftY = this->ll->y + j * sectionLengthY;
    int currentUpperRightY =
        (j == ycount - 1) ? this->ur->y : currentLowerLeftY + sectionLengthY;
    for (int i = 0; i < xcount; i++) {
      int currentLowerLeftX = this->ll->x + i * sectionLengthX;
      int currentUpperRightX =
          (i == xcount - 1) ? this->ur->x : currentLowerLeftX + sectionLengthX;
      result.push_back(IntBox::make(currentLowerLeftX, currentLowerLeftY, currentUpperRightX,
                                    currentUpperRightY));
    }
  }
  return result;
}

std::vector<TileShapePtr> IntBox::divideIntoSectionsImpl(double maxSectionWidth) const {
  auto boxes = divideIntoSections(maxSectionWidth);
  return std::vector<TileShapePtr>(boxes.begin(), boxes.end());
}

std::vector<TileShapePtr> IntBox::cutout(const TileShape& shape) const {
  std::vector<TileShapePtr> result = shape.cutoutFrom(*this);
  for (auto& piece : result) {
    piece = piece->simplify();
  }
  return result;
}

std::vector<TileShapePtr> IntBox::cutoutFrom(const IntBox& d) const {
  IntBoxPtr c = this->intersection(d);
  if (this->isEmpty() || c->dimension() < this->dimension()) {
    return {d.selfTile()};
  }
  IntBoxPtr result[4];
  result[0] = IntBox::make(d.ll->x, d.ll->y, c->ur->x, c->ll->y);
  result[1] = IntBox::make(d.ll->x, c->ll->y, c->ll->x, d.ur->y);
  result[2] = IntBox::make(c->ur->x, d.ll->y, d.ur->x, c->ur->y);
  result[3] = IntBox::make(c->ll->x, c->ur->y, d.ur->x, d.ur->y);
  IntBoxPtr b;
  if (c->ll->x - d.ll->x > c->ll->y - d.ll->y) {
    b = result[0];
    result[0] = IntBox::make(c->ll->x, b->ll->y, b->ur->x, b->ur->y);
    b = result[1];
    result[1] = IntBox::make(b->ll->x, d.ll->y, b->ur->x, b->ur->y);
  }
  if (d.ur->y - c->ur->y > c->ll->x - d.ll->x) {
    b = result[1];
    result[1] = IntBox::make(b->ll->x, b->ll->y, b->ur->x, c->ur->y);
    b = result[3];
    result[3] = IntBox::make(d.ll->x, b->ll->y, b->ur->x, b->ur->y);
  }
  if (d.ur->x - c->ur->x > d.ur->y - c->ur->y) {
    b = result[2];
    result[2] = IntBox::make(b->ll->x, b->ll->y, b->ur->x, d.ur->y);
    b = result[3];
    result[3] = IntBox::make(b->ll->x, b->ll->y, c->ur->x, b->ur->y);
  }
  if (c->ll->y - d.ll->y > d.ur->x - c->ur->x) {
    b = result[0];
    result[0] = IntBox::make(b->ll->x, b->ll->y, d.ur->x, b->ur->y);
    b = result[2];
    result[2] = IntBox::make(b->ll->x, c->ll->y, b->ur->x, b->ur->y);
  }
  return {result[0], result[1], result[2], result[3]};
}

std::vector<TileShapePtr> IntBox::cutoutFrom(const Simplex& simplex) const {
  return this->toSimplex()->cutoutFrom(simplex);
}

std::vector<TileShapePtr> IntBox::cutoutFrom(const IntOctagon& oct) const {
  return this->toIntOctagon()->cutoutFrom(oct);
}

}  // namespace freerouting::geometry::planar
