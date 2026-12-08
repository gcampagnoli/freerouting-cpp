// Port of app.freerouting.board.model.items.ComponentOutline
//
// printInfo (GUI) and Java serialization are not ported.

#include "freerouting/board/model/items/ComponentOutline.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/PlacementTransform.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cmath>
#include <numbers>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;

namespace {

double toRadians(double degree) { return degree * std::numbers::pi / 180.0; }

double normalizeDegree(double degree) {
  while (degree >= 360) degree -= 360;
  while (degree < 0) degree += 360;
  return degree;
}

}  // namespace

ComponentOutline::ComponentOutline(AreaPtr area, bool isFront, VectorPtr translation,
                                   double rotationInDegree, int id, int componentId,
                                   bool isCourtyard, bool isFabrication, bool isClosed,
                                   FixedState fixedState, facade::BasicBoard* board)
    : Item({}, 0, id, componentId, fixedState, board),
      relativeArea_(std::move(area)),
      translation_(std::move(translation)),
      rotationInDegree_(rotationInDegree),
      isFront_(isFront),
      isCourtyard_(isCourtyard),
      isFabrication_(isFabrication),
      isClosed_(isClosed) {}

ItemPtr ComponentOutline::copy(int id) const {
  return std::make_shared<ComponentOutline>(relativeArea_, isFront_, translation_,
                                            rotationInDegree_, id, getComponentId(), isCourtyard_,
                                            isFabrication_, isClosed_, getFixedState(), board);
}

int ComponentOutline::getLayer() const { return isFront_ ? 0 : board->getLayerCount() - 1; }

IntBoxPtr ComponentOutline::boundingBox() const {
  return const_cast<ComponentOutline*>(this)->getArea()->boundingBox();
}

void ComponentOutline::translateBy(const Vector& vector) {
  translation_ = translation_->add(vector);
  clearDerivedData();
}

void ComponentOutline::changePlacementSide(const IntPoint& pole) {
  isFront_ = !isFront_;
  PointPtr relLocation = Point::ZERO()->translateBy(*translation_);
  translation_ = relLocation->mirrorVertical(pole)->differenceBy(*Point::ZERO());
  clearDerivedData();
}

void ComponentOutline::rotateApprox(double angleInDegree, const FloatPoint& pole) {
  double turnAngle = angleInDegree;
  if (!isFront_ && board->components.getFlipStyleRotateFirst()) turnAngle = 360 - angleInDegree;
  rotationInDegree_ = normalizeDegree(rotationInDegree_ + turnAngle);
  FloatPoint newTranslation = translation_->toFloat().rotate(toRadians(angleInDegree), pole);
  translation_ = newTranslation.round()->differenceBy(*Point::ZERO());
  clearDerivedData();
}

void ComponentOutline::turn90Degree(int factor, const IntPoint& pole) {
  rotationInDegree_ = normalizeDegree(rotationInDegree_ + factor * 90);
  PointPtr relLocation = Point::ZERO()->translateBy(*translation_);
  translation_ = relLocation->turn90Degree(factor, pole)->differenceBy(*Point::ZERO());
  clearDerivedData();
}

AreaPtr ComponentOutline::getArea() {
  if (!precalculatedAbsoluteArea_) {
    if (!relativeArea_) {
      logger::warn("ObstacleArea.get_area: area is null");
      return nullptr;
    }
    if (getComponentId() > 0) {
      precalculatedAbsoluteArea_ =
          board->components.get(getComponentId())
              ->placementTransform(board->components.getFlipStyleRotateFirst())
              .area(*relativeArea_);
      return precalculatedAbsoluteArea_;
    }
    AreaPtr turnedArea = relativeArea_;
    bool rotateFirst = board->components.getFlipStyleRotateFirst();
    if (!isFront_ && !rotateFirst) turnedArea = turnedArea->mirrorVertical(*Point::ZERO());
    if (rotationInDegree_ != 0) {
      double rotation = rotationInDegree_;
      if (std::fmod(rotation, 90) == 0) {
        turnedArea = turnedArea->turn90Degree(static_cast<int>(rotation) / 90, *Point::ZERO());
      } else {
        turnedArea = turnedArea->rotateApprox(toRadians(rotation), FloatPoint::ZERO());
      }
    }
    if (!isFront_ && rotateFirst) turnedArea = turnedArea->mirrorVertical(*Point::ZERO());
    precalculatedAbsoluteArea_ = turnedArea->translateBy(*translation_);
  }
  return precalculatedAbsoluteArea_;
}

void ComponentOutline::clearDerivedData() {
  Item::clearDerivedData();
  precalculatedAbsoluteArea_.reset();
}

}  // namespace freerouting::board::model::items
