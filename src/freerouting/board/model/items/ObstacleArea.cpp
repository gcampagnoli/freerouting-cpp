// Port of app.freerouting.board.model.items.ObstacleArea, ComponentObstacleArea, ViaObstacleArea
// and WireObstacleArea.
//
// printInfo / printShapeInfo (GUI) and Java serialization are not ported.

#include "freerouting/board/model/items/ObstacleArea.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/PlacementTransform.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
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

// --- ObstacleArea ----------------------------------------------------------------------------

ObstacleArea::ObstacleArea(AreaPtr area, int layer, VectorPtr translation, double rotationInDegree,
                           bool sideChanged, std::vector<int> netNumbers, int clearanceClassIndex,
                           int id, int componentId, std::string name, FixedState fixedState,
                           facade::BasicBoard* board)
    : Item(std::move(netNumbers), clearanceClassIndex, id, componentId, fixedState, board),
      name(std::move(name)),
      relativeArea_(std::move(area)),
      layer_(layer),
      translation_(std::move(translation)),
      rotationInDegree_(rotationInDegree),
      sideChanged_(sideChanged) {}

ItemPtr ObstacleArea::copy(int id) const {
  return std::make_shared<ObstacleArea>(relativeArea_, layer_, translation_, rotationInDegree_,
                                        sideChanged_, netNumbers, clearanceClassIndex(), id,
                                        getComponentId(), name, getFixedState(), board);
}

AreaPtr ObstacleArea::getArea() {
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
    if (sideChanged_ && !rotateFirst) turnedArea = turnedArea->mirrorVertical(*Point::ZERO());
    if (rotationInDegree_ != 0) {
      double rotation = rotationInDegree_;
      if (std::fmod(rotation, 90) == 0) {
        turnedArea = turnedArea->turn90Degree(static_cast<int>(rotation) / 90, *Point::ZERO());
      } else {
        turnedArea = turnedArea->rotateApprox(toRadians(rotation), FloatPoint::ZERO());
      }
    }
    if (sideChanged_ && rotateFirst) turnedArea = turnedArea->mirrorVertical(*Point::ZERO());
    precalculatedAbsoluteArea_ = turnedArea->translateBy(*translation_);
  }
  return precalculatedAbsoluteArea_;
}

IntBoxPtr ObstacleArea::boundingBox() const {
  return const_cast<ObstacleArea*>(this)->getArea()->boundingBox();
}

bool ObstacleArea::isObstacle(const Item& other) const {
  if (other.sharesNet(*this)) return false;
  if (dynamic_cast<const Pin*>(&other) != nullptr) return netCount() > 0;
  if (auto* otherArea = dynamic_cast<const ObstacleArea*>(&other)) {
    return netCount() > 0 && otherArea->netCount() > 0;
  }
  return dynamic_cast<const Trace*>(&other) != nullptr || dynamic_cast<const Via*>(&other) != nullptr;
}

Item::TileShapes ObstacleArea::calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) {
  return searchTree.calculateTreeShapes(*this);
}

int ObstacleArea::tileShapeCount() const {
  if (board != nullptr) return treeShapeCount(board->searchTreeManager->getDefaultTree());
  auto tileShapes = const_cast<ObstacleArea*>(this)->splitToConvex();
  return tileShapes ? static_cast<int>(tileShapes->size()) : 0;
}

TileShapePtr ObstacleArea::getTileShape(int no) {
  if (board != nullptr) return Item::getTileShape(no);
  auto tileShapes = splitToConvex();
  if (!tileShapes || no < 0 || no >= static_cast<int>(tileShapes->size())) {
    AreaPtr area = getArea();
    logger::warn("ConvexObstacle.get_tile_shape: requested index " + std::to_string(no) +
                 " out of range (tileShapes=" +
                 (tileShapes ? std::to_string(tileShapes->size()) : std::string("null")) +
                 ") for ObstacleArea id=" + std::to_string(getId()) +
                 " layer=" + std::to_string(layer_) + " name=" + name +
                 " area=" + (area ? "Area" : "null"));
    return nullptr;
  }
  return (*tileShapes)[static_cast<size_t>(no)];
}

void ObstacleArea::translateBy(const Vector& vector) {
  translation_ = translation_->add(vector);
  clearDerivedData();
}

void ObstacleArea::turn90Degree(int factor, const IntPoint& pole) {
  rotationInDegree_ = normalizeDegree(rotationInDegree_ + factor * 90);
  PointPtr relLocation = Point::ZERO()->translateBy(*translation_);
  translation_ = relLocation->turn90Degree(factor, pole)->differenceBy(*Point::ZERO());
  clearDerivedData();
}

void ObstacleArea::rotateApprox(double angleInDegree, const FloatPoint& pole) {
  double turnAngle = angleInDegree;
  if (sideChanged_ && board->components.getFlipStyleRotateFirst()) turnAngle = 360 - angleInDegree;
  rotationInDegree_ = normalizeDegree(rotationInDegree_ + turnAngle);
  FloatPoint newTranslation = translation_->toFloat().rotate(toRadians(angleInDegree), pole);
  translation_ = newTranslation.round()->differenceBy(*Point::ZERO());
  clearDerivedData();
}

void ObstacleArea::changePlacementSide(const IntPoint& pole) {
  sideChanged_ = !sideChanged_;
  if (board != nullptr) layer_ = board->getLayerCount() - layer_ - 1;
  PointPtr relLocation = Point::ZERO()->translateBy(*translation_);
  translation_ = relLocation->mirrorVertical(pole)->differenceBy(*Point::ZERO());
  clearDerivedData();
}

bool ObstacleArea::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::KEEPOUT);
}

std::optional<std::vector<TileShapePtr>> ObstacleArea::splitToConvex() {
  if (!relativeArea_) {
    logger::warn("ObstacleArea.split_to_convex: area is null");
    return std::nullopt;
  }
  return getArea()->splitToConvex();
}

void ObstacleArea::clearDerivedData() {
  Item::clearDerivedData();
  precalculatedAbsoluteArea_.reset();
}

// --- ComponentObstacleArea -------------------------------------------------------------------

ComponentObstacleArea::ComponentObstacleArea(AreaPtr area, int layer, VectorPtr translation,
                                             double rotationInDegree, bool sideChanged,
                                             int clearanceClassIndex, int id, int componentId,
                                             std::string name, FixedState fixedState,
                                             facade::BasicBoard* board)
    : ObstacleArea(std::move(area), layer, std::move(translation), rotationInDegree, sideChanged,
                   {}, clearanceClassIndex, id, componentId, std::move(name), fixedState, board) {}

ItemPtr ComponentObstacleArea::copy(int id) const {
  return std::make_shared<ComponentObstacleArea>(
      getRelativeArea(), getLayer(), getTranslation(), getRotationInDegree(), getSideChanged(),
      clearanceClassIndex(), id, getComponentId(), name, getFixedState(), board);
}

bool ComponentObstacleArea::isObstacle(const Item& other) const {
  return &other != this && dynamic_cast<const ComponentObstacleArea*>(&other) != nullptr &&
         other.getComponentId() != getComponentId();
}

bool ComponentObstacleArea::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::COMPONENT_KEEPOUT);
}

bool ComponentObstacleArea::isFront() const {
  structure::Component* component = board->components.get(getComponentId());
  return component == nullptr || component->placedOnFront();
}

// --- ViaObstacleArea -------------------------------------------------------------------------

ViaObstacleArea::ViaObstacleArea(AreaPtr area, int layer, VectorPtr translation,
                                 double rotationInDegree, bool sideChanged,
                                 std::vector<int> netNumbers, int clearanceClassIndex, int id,
                                 int groupId, std::string name, FixedState fixedState,
                                 facade::BasicBoard* board)
    : ObstacleArea(std::move(area), layer, std::move(translation), rotationInDegree, sideChanged,
                   std::move(netNumbers), clearanceClassIndex, id, groupId, std::move(name),
                   fixedState, board) {}

ItemPtr ViaObstacleArea::copy(int id) const {
  return std::make_shared<ViaObstacleArea>(getRelativeArea(), getLayer(), getTranslation(),
                                           getRotationInDegree(), getSideChanged(), netNumbers,
                                           clearanceClassIndex(), id, getComponentId(), name,
                                           getFixedState(), board);
}

bool ViaObstacleArea::isObstacle(const Item& other) const {
  if (other.sharesNet(*this)) return false;
  return dynamic_cast<const Via*>(&other) != nullptr;
}

bool ViaObstacleArea::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::VIA_KEEPOUT);
}

// --- WireObstacleArea ------------------------------------------------------------------------

WireObstacleArea::WireObstacleArea(AreaPtr area, int layer, VectorPtr translation,
                                   double rotationInDegree, bool sideChanged,
                                   std::vector<int> netNumbers, int clearanceClassIndex, int id,
                                   int groupId, std::string name, FixedState fixedState,
                                   facade::BasicBoard* board)
    : ObstacleArea(std::move(area), layer, std::move(translation), rotationInDegree, sideChanged,
                   std::move(netNumbers), clearanceClassIndex, id, groupId, std::move(name),
                   fixedState, board) {}

ItemPtr WireObstacleArea::copy(int id) const {
  return std::make_shared<WireObstacleArea>(getRelativeArea(), getLayer(), getTranslation(),
                                            getRotationInDegree(), getSideChanged(), netNumbers,
                                            clearanceClassIndex(), id, getComponentId(), name,
                                            getFixedState(), board);
}

bool WireObstacleArea::isObstacle(const Item& other) const {
  if (&other == this || other.sharesNet(*this)) return false;
  return dynamic_cast<const Trace*>(&other) != nullptr;
}

bool WireObstacleArea::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::KEEPOUT);
}

}  // namespace freerouting::board::model::items
