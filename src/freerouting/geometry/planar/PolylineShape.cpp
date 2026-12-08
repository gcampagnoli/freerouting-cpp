// Port of app.freerouting.geometry.planar.PolylineShape
#include "freerouting/geometry/planar/PolylineShape.hpp"

#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <limits>

namespace freerouting::geometry::planar {

std::vector<PointPtr> PolylineShape::boundedCorners() const {
  int cornerCount = this->borderLineCount();
  std::vector<PointPtr> result;
  for (int i = 0; i < cornerCount; i++) {
    if (this->cornerIsBounded(i)) {
      result.push_back(this->corner(i));
    }
  }
  return result;
}

FloatPoint PolylineShape::cornerApprox(int no) const { return corner(no)->toFloat(); }

std::vector<FloatPoint> PolylineShape::cornerApproxArr() const {
  int cornerCount = this->borderLineCount();
  std::vector<FloatPoint> result;
  result.reserve(static_cast<size_t>(cornerCount));
  for (int i = 0; i < cornerCount; i++) {
    result.push_back(this->cornerApprox(i));
  }
  return result;
}

int PolylineShape::equalsCorner(const Point& point) const {
  for (int i = 0; i < borderLineCount(); i++) {
    if (point.equals(*corner(i))) return i;
  }
  return -1;
}

double PolylineShape::circumference() const {
  if (!isBounded()) {
    return std::numeric_limits<int32_t>::max();
  }
  int cornerCount = borderLineCount();
  double result = 0;
  FloatPoint prevCorner = cornerApprox(cornerCount - 1);
  for (int i = 0; i < cornerCount; i++) {
    FloatPoint currentCorner = cornerApprox(i);
    result += currentCorner.distance(prevCorner);
    prevCorner = currentCorner;
  }
  return result;
}

FloatPoint PolylineShape::centreOfGravity() const {
  int cornerCount = borderLineCount();
  double x = 0;
  double y = 0;
  for (int i = 0; i < cornerCount; i++) {
    FloatPoint currentPoint = cornerApprox(i);
    x += currentPoint.x;
    y += currentPoint.y;
  }
  x /= cornerCount;
  y /= cornerCount;
  return FloatPoint(x, y);
}

bool PolylineShape::isContainedIn(const IntBox& box) const {
  return box.contains(static_cast<const RegularTileShape&>(*boundingBox()));
}

int PolylineShape::indexOfLeftMostCorner(const FloatPoint& fromPoint) const {
  FloatPoint leftMostCorner = cornerApprox(0);
  int cornerCount = borderLineCount();
  int result = 0;
  for (int i = 1; i < cornerCount; i++) {
    FloatPoint currentCorner = cornerApprox(i);
    if (currentCorner.sideOf(fromPoint, leftMostCorner) == Side::ON_THE_LEFT) {
      leftMostCorner = currentCorner;
      result = i;
    }
  }
  return result;
}

int PolylineShape::indexOfRightMostCorner(const FloatPoint& fromPoint) const {
  FloatPoint rightMostCorner = cornerApprox(0);
  int cornerCount = borderLineCount();
  int result = 0;
  for (int i = 1; i < cornerCount; i++) {
    FloatPoint currentCorner = cornerApprox(i);
    if (currentCorner.sideOf(fromPoint, rightMostCorner) == Side::ON_THE_RIGHT) {
      rightMostCorner = currentCorner;
      result = i;
    }
  }
  return result;
}

std::optional<FloatLine> PolylineShape::polarLineSegment(const FloatPoint& fromPoint) const {
  if (this->isEmpty()) {
    logger::FRLogger::warn("PolylineShape.polarLineSegment: shape is empty");
    return std::nullopt;
  }
  FloatPoint leftMostCorner = cornerApprox(0);
  FloatPoint rightMostCorner = cornerApprox(0);
  int cornerCount = borderLineCount();
  for (int i = 1; i < cornerCount; i++) {
    FloatPoint currentCorner = cornerApprox(i);
    if (currentCorner.sideOf(fromPoint, rightMostCorner) == Side::ON_THE_RIGHT) {
      rightMostCorner = currentCorner;
    }
    if (currentCorner.sideOf(fromPoint, leftMostCorner) == Side::ON_THE_LEFT) {
      leftMostCorner = currentCorner;
    }
  }
  return FloatLine(leftMostCorner, rightMostCorner);
}

bool PolylineShape::intersects(const Line& line) const {
  Side sideOfFirstCorner = line.sideOf(*corner(0));
  if (sideOfFirstCorner == Side::COLLINEAR) return true;
  for (int i = 1; i < this->borderLineCount(); i++) {
    if (line.sideOf(*corner(i)) != sideOfFirstCorner) return true;
  }
  return false;
}

PointPtr PolylineShape::leftMostCorner(const PointPtr& fromPoint) const {
  if (this->isEmpty()) return fromPoint;
  PointPtr result = this->corner(0);
  int cornerCount = this->borderLineCount();
  for (int i = 1; i < cornerCount; i++) {
    PointPtr currentCorner = this->corner(i);
    if (currentCorner->sideOf(*fromPoint, *result) == Side::ON_THE_LEFT) {
      result = currentCorner;
    }
  }
  return result;
}

PointPtr PolylineShape::rightMostCorner(const PointPtr& fromPoint) const {
  if (this->isEmpty()) return fromPoint;
  PointPtr result = this->corner(0);
  int cornerCount = this->borderLineCount();
  for (int i = 1; i < cornerCount; i++) {
    PointPtr currentCorner = this->corner(i);
    if (currentCorner->sideOf(*fromPoint, *result) == Side::ON_THE_RIGHT) {
      result = currentCorner;
    }
  }
  return result;
}

}  // namespace freerouting::geometry::planar
