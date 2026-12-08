// Port of app.freerouting.geometry.planar.Polygon
#include "freerouting/geometry/planar/Polygon.hpp"

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cmath>
#include <numbers>

namespace freerouting::geometry::planar {

using logger::FRLogger;

Polygon::Polygon(const std::vector<PointPtr>& points) : corners_(points) {
  if (corners_.empty()) return;
  bool cornerRemoved = true;
  while (cornerRemoved) {
    cornerRemoved = false;
    if (corners_.empty()) return;
    // Remove consecutive duplicate corners.
    std::vector<PointPtr> dedup;
    dedup.reserve(corners_.size());
    dedup.push_back(corners_[0]);
    for (size_t k = 1; k < corners_.size(); k++) {
      if (corners_[k]->equals(*dedup.back())) {
        cornerRemoved = true;
      } else {
        dedup.push_back(corners_[k]);
      }
    }
    corners_ = std::move(dedup);
    // Remove the first corner collinear with its neighbours (not wrapping around).
    for (size_t k = 1; k + 1 < corners_.size(); k++) {
      if (corners_[k]->sideOf(*corners_[k - 1], *corners_[k + 1]) == Side::COLLINEAR) {
        corners_.erase(corners_.begin() + static_cast<std::ptrdiff_t>(k));
        cornerRemoved = true;
        break;
      }
    }
  }
}

namespace {

bool isSpike(const Point& prevCorner, const Point& corner, const Point& nextCorner) {
  FloatPoint prev = prevCorner.toFloat();
  FloatPoint current = corner.toFloat();
  FloatPoint next = nextCorner.toFloat();
  double inX = current.x - prev.x;
  double inY = current.y - prev.y;
  double outX = next.x - current.x;
  double outY = next.y - current.y;
  if (inX * outX + inY * outY >= 0) return false;
  double chordX = next.x - prev.x;
  double chordY = next.y - prev.y;
  double cross = inX * chordY - inY * chordX;
  return cross * cross <= chordX * chordX + chordY * chordY;
}

}  // namespace

std::vector<PointPtr> Polygon::withoutSpikes(const std::vector<PointPtr>& corners) {
  std::vector<PointPtr> result = corners;
  bool closed = result.size() > 1 && result.front()->equals(*result.back());
  if (closed) result.pop_back();
  bool removed = true;
  while (removed && result.size() > 3) {
    removed = false;
    size_t count = result.size();
    for (size_t i = 0; i < count; i++) {
      if (isSpike(*result[(i + count - 1) % count], *result[i], *result[(i + 1) % count])) {
        result.erase(result.begin() + static_cast<std::ptrdiff_t>(i));
        removed = true;
        break;
      }
    }
  }
  if (result.size() == corners.size() - (closed ? 1 : 0)) return corners;
  if (closed) result.push_back(result.front());
  return result;
}

Polygon Polygon::revertCorners() const {
  std::vector<PointPtr> reverseCornerArr(corners_.rbegin(), corners_.rend());
  return Polygon(reverseCornerArr);
}

int Polygon::windingNumberAfterClosing() const {
  const std::vector<PointPtr>& corners = corners_;
  if (corners.size() < 2) return 0;
  VectorPtr firstSideVector = corners[1]->differenceBy(*corners[0]);
  VectorPtr prevSideVector = firstSideVector;
  int cornerCount = static_cast<int>(corners.size());
  if (corners[0]->equals(*corners[static_cast<size_t>(cornerCount - 1)])) --cornerCount;
  double angleSum = 0;
  for (int i = 1; i < cornerCount - 1; i++) {
    VectorPtr nextSideVector =
        corners[static_cast<size_t>(i + 1)]->differenceBy(*corners[static_cast<size_t>(i)]);
    angleSum += prevSideVector->angleApprox(*nextSideVector);
    prevSideVector = nextSideVector;
  }
  if (cornerCount > 1) {
    VectorPtr nextSideVector =
        corners[0]->differenceBy(*corners[static_cast<size_t>(cornerCount - 1)]);
    angleSum += prevSideVector->angleApprox(*nextSideVector);
    prevSideVector = nextSideVector;
  }
  angleSum += prevSideVector->angleApprox(*firstSideVector);
  angleSum /= 2.0 * std::numbers::pi;
  if (std::fabs(angleSum) < 0.5) {
    FRLogger::warn("Polygon.winding_number_after_closing: winding number != 0 expected");
  }
  return static_cast<int32_t>(javaRound(angleSum));
}

}  // namespace freerouting::geometry::planar
