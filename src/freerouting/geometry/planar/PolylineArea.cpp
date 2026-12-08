// Port of app.freerouting.geometry.planar.PolylineArea
#include "freerouting/geometry/planar/PolylineArea.hpp"

#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <limits>
#include <typeinfo>

namespace freerouting::geometry::planar {

using logger::FRLogger;

namespace {

void cutoutHolePiece(const TileShape& dividePiece, const TileShape& holePiece,
                     std::vector<TileShapePtr>& pieces) {
  for (const auto& currentPiece : dividePiece.cutout(holePiece)) {
    if (currentPiece->dimension() == 2) pieces.push_back(currentPiece);
  }
}

bool sameBorder(const PolylineShape& first, const PolylineShape& second) {
  if (typeid(first) != typeid(second) || first.borderLineCount() != second.borderLineCount()) {
    return false;
  }
  for (int i = 0; i < first.borderLineCount(); i++) {
    if (!equals(first.borderLine(i), second.borderLine(i))) return false;
  }
  return true;
}

}  // namespace

PolylineArea::PolylineArea(PolylineShapePtr borderShape, std::vector<PolylineShapePtr> holeArr)
    : borderShape(std::move(borderShape)), holeArr(std::move(holeArr)) {}

int PolylineArea::dimension() const { return borderShape->dimension(); }
bool PolylineArea::isBounded() const { return borderShape->isBounded(); }
bool PolylineArea::isEmpty() const { return borderShape->isEmpty(); }
bool PolylineArea::isContainedIn(const IntBox& box) const {
  return borderShape->isContainedIn(box);
}

ShapePtr PolylineArea::getBorderImpl() const { return borderShape; }

std::vector<ShapePtr> PolylineArea::getHoles() const {
  return std::vector<ShapePtr>(holeArr.begin(), holeArr.end());
}

IntBoxPtr PolylineArea::boundingBox() const { return borderShape->boundingBox(); }
IntOctagonPtr PolylineArea::boundingOctagon() const { return borderShape->boundingOctagon(); }

bool PolylineArea::contains(const FloatPoint& point) const {
  if (!borderShape->contains(point)) return false;
  for (const auto& hole : holeArr) {
    if (hole->contains(point)) return false;
  }
  return true;
}

bool PolylineArea::contains(const Point& point) const {
  if (!borderShape->contains(point)) return false;
  for (const auto& hole : holeArr) {
    if (hole->containsInside(point)) return false;
  }
  return true;
}

FloatPoint PolylineArea::nearestPointApprox(const FloatPoint& fromPoint) const {
  double minDist = std::numeric_limits<double>::max();
  std::optional<FloatPoint> result;
  for (const auto& piece : splitToConvex()) {
    FloatPoint currentNearestPoint = piece->nearestPointApprox(fromPoint);
    double currentDistance = currentNearestPoint.distanceSquare(fromPoint);
    if (currentDistance < minDist) {
      minDist = currentDistance;
      result = currentNearestPoint;
    }
  }
  return result.value();  // Java returns null when there are no pieces
}

PolylineAreaPtr PolylineArea::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) return selfPolylineArea();
  std::vector<PolylineShapePtr> translatedHoles;
  translatedHoles.reserve(holeArr.size());
  for (const auto& h : holeArr) translatedHoles.push_back(h->translateBy(vector));
  return PolylineArea::make(borderShape->translateBy(vector), std::move(translatedHoles));
}

std::vector<FloatPoint> PolylineArea::cornerApproxArr() const {
  std::vector<FloatPoint> result = borderShape->cornerApproxArr();
  for (const auto& h : holeArr) {
    std::vector<FloatPoint> current = h->cornerApproxArr();
    result.insert(result.end(), current.begin(), current.end());
  }
  return result;
}

void PolylineArea::reuseConvexPiecesOf(const PolylineArea& source) const {
  if (&source == this) return;
  std::optional<std::vector<TileShapePtr>> sourcePieces;
  {
    std::lock_guard<std::mutex> lock(source.convexMutex_);
    sourcePieces = source.precalculatedConvexPieces_;
  }
  if (!sourcePieces || this->holeArr.size() != source.holeArr.size() ||
      !sameBorder(*this->borderShape, *source.borderShape)) {
    return;
  }
  for (size_t i = 0; i < holeArr.size(); i++) {
    if (!sameBorder(*this->holeArr[i], *source.holeArr[i])) return;
  }
  std::lock_guard<std::mutex> lock(convexMutex_);
  if (!precalculatedConvexPieces_) precalculatedConvexPieces_ = std::move(sourcePieces);
}

std::vector<TileShapePtr> PolylineArea::splitToConvex(
    const datastructures::Stoppable* stoppableThread) const {
  std::lock_guard<std::mutex> lock(convexMutex_);
  if (!precalculatedConvexPieces_) {
    std::vector<TileShapePtr> currentPieceList = borderShape->splitToConvex();
    if (currentPieceList.empty()) return {};  // Java: border split returned null
    for (const auto& hole : holeArr) {
      if (hole->dimension() < 2) {
        FRLogger::warn("PolylineArea. split_to_convex: dimension 2 for hole expected");
        continue;
      }
      std::vector<TileShapePtr> convexHolePieces = hole->splitToConvex();
      if (convexHolePieces.empty()) return {};
      for (const auto& currentHolePiece : convexHolePieces) {
        std::vector<TileShapePtr> newPieceList;
        for (const auto& currentDividePiece : currentPieceList) {
          if (stoppableThread != nullptr && stoppableThread->isStopRequested()) return {};
          cutoutHolePiece(*currentDividePiece, *currentHolePiece, newPieceList);
        }
        currentPieceList = std::move(newPieceList);
      }
    }
    precalculatedConvexPieces_ = std::move(currentPieceList);
  }
  return *precalculatedConvexPieces_;
}

PolylineAreaPtr PolylineArea::turn90Degree(int factor, const IntPoint& pole) const {
  std::vector<PolylineShapePtr> newHoleArr;
  newHoleArr.reserve(holeArr.size());
  for (const auto& h : holeArr) newHoleArr.push_back(h->turn90Degree(factor, pole));
  return PolylineArea::make(borderShape->turn90Degree(factor, pole), std::move(newHoleArr));
}

PolylineAreaPtr PolylineArea::rotateApprox(double angle, const FloatPoint& pole) const {
  std::vector<PolylineShapePtr> newHoleArr;
  newHoleArr.reserve(holeArr.size());
  for (const auto& h : holeArr) newHoleArr.push_back(h->rotateApprox(angle, pole));
  return PolylineArea::make(borderShape->rotateApprox(angle, pole), std::move(newHoleArr));
}

PolylineAreaPtr PolylineArea::mirrorVertical(const IntPoint& pole) const {
  std::vector<PolylineShapePtr> newHoleArr;
  newHoleArr.reserve(holeArr.size());
  for (const auto& h : holeArr) newHoleArr.push_back(h->mirrorVertical(pole));
  return PolylineArea::make(borderShape->mirrorVertical(pole), std::move(newHoleArr));
}

PolylineAreaPtr PolylineArea::mirrorHorizontal(const IntPoint& pole) const {
  std::vector<PolylineShapePtr> newHoleArr;
  newHoleArr.reserve(holeArr.size());
  for (const auto& h : holeArr) newHoleArr.push_back(h->mirrorHorizontal(pole));
  return PolylineArea::make(borderShape->mirrorHorizontal(pole), std::move(newHoleArr));
}

}  // namespace freerouting::geometry::planar
