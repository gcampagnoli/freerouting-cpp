// Port of app.freerouting.board.model.items.Via
//
// getAutorouteDrillInfo is defined with the autoroute package (ExpansionDrill).
// printInfo / getHoverInfo (GUI) and Java serialization are not ported.

#include "freerouting/board/model/items/Via.hpp"

#include "freerouting/autoroute/drill/ExpansionDrill.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/HoleSpacing.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;

Via::Via(core::library::Padstack* padstack, const PointPtr& center, std::vector<int> netNumbers,
         int clearanceClassIndex, int id, int groupId, FixedState fixedState, bool attachAllowed,
         facade::BasicBoard* board)
    : DrillItem(center, std::move(netNumbers), clearanceClassIndex, id, groupId, fixedState,
                board),
      attachAllowed(attachAllowed),
      padstack_(padstack) {}

ItemPtr Via::copy(int id) const {
  auto* self = const_cast<Via*>(this);
  auto result = std::make_shared<Via>(padstack_, self->getCenter(), netNumbers,
                                      clearanceClassIndex(), id, getComponentId(),
                                      getFixedState(), attachAllowed, board);
  result->isEscapeVia = isEscapeVia;
  result->escapeViaSmdLayer = escapeViaSmdLayer;
  return result;
}

std::vector<drc::ClearanceViolation> Via::clearanceViolations() {
  std::vector<drc::ClearanceViolation> rawViolations = Item::clearanceViolations();
  if (!isEscapeVia || escapeViaSmdLayer < 0) {
    addHoleToHoleViolations(rawViolations);
    return rawViolations;
  }
  std::vector<drc::ClearanceViolation> filteredViolations;
  for (const drc::ClearanceViolation& violation : rawViolations) {
    if (violation.layer == escapeViaSmdLayer) {
      Item* other = nullptr;
      if (violation.firstItem == this) {
        other = violation.secondItem;
      } else if (violation.secondItem == this) {
        other = violation.firstItem;
      }
      if (other != nullptr && other->sharesNet(*this)) continue;
    }
    filteredViolations.push_back(violation);
  }
  addHoleToHoleViolations(filteredViolations);
  return filteredViolations;
}

void Via::addHoleToHoleViolations(std::vector<drc::ClearanceViolation>& violations) {
  if (board == nullptr || !board->rules) return;
  int minimum = board->rules->getMinHoleToHole();
  if (minimum <= 0 || padstack_ == nullptr || !rules::HoleSpacing::hasHole(padstack_)) return;
  double toleranceUm = board->rules->clearanceToleranceUm;
  double tolerance = 0;
  if (std::isfinite(toleranceUm) && toleranceUm > 0 && board->communication) {
    tolerance = toleranceUm * std::max(1, board->communication->resolution) /
                structure::scale(1.0, board->communication->unit, structure::Unit::UM);
  }
  double radius = padstack_->getDrillRadius();
  FloatPoint center = getCenter()->toFloat();
  for (const rules::HoleSpacing::TooCloseItem& tooClose :
       rules::HoleSpacing::tooClose(board, center, radius, firstLayer(), lastLayer(),
                                    minimum - tolerance, this)) {
    DrillItem* other = tooClose.item;
    IntPointPtr c = center.round();
    int r = static_cast<int>(std::ceil(radius));
    violations.emplace_back(
        this, other, std::make_shared<IntBox>(c->x - r, c->y - r, c->x + r, c->y + r),
        std::max(firstLayer(), other->firstLayer()), minimum, std::max(0.0, tooClose.gap), true);
  }
}

ShapePtr Via::getShape(int index) {
  if (padstack_ == nullptr) {
    logger::warn("Via.get_shape: padstack is null");
    return nullptr;
  }
  if (!precalculatedShapes_) {
    int shapeCount = std::max(0, padstack_->toLayer() - padstack_->fromLayer() + 1);
    std::vector<ShapePtr> shapes(static_cast<size_t>(shapeCount));
    for (int i = 0; i < shapeCount; i++) {
      int padstackLayer = i + firstLayer();
      VectorPtr translateVector = getCenter()->differenceBy(*Point::ZERO());
      ShapePtr currentShape = padstack_->getShape(padstackLayer);
      if (currentShape) shapes[static_cast<size_t>(i)] = as<Shape>(currentShape->translateBy(*translateVector));
    }
    precalculatedShapes_ = std::move(shapes);
  }
  return (*precalculatedShapes_)[static_cast<size_t>(index)];
}

bool Via::isObstacle(const Item& other) const {
  if (&other == this || dynamic_cast<const ComponentObstacleArea*>(&other) != nullptr ||
      dynamic_cast<const WireObstacleArea*>(&other) != nullptr) {
    return false;
  }
  if (auto* area = dynamic_cast<const ConductionArea*>(&other)) {
    if (!area->getIsObstacle()) return false;
  }
  if (!other.sharesNet(*this)) return true;
  if (dynamic_cast<const Trace*>(&other) != nullptr || dynamic_cast<const Via*>(&other) != nullptr) {
    return false;
  }
  if (auto* pin = dynamic_cast<const Pin*>(&other)) {
    return !pin->drillAllowed() ||
           (!attachAllowed && !pin->viaMayAttach() && !ownPadAllowedByRules(*pin));
  }
  return false;
}

bool Via::ownPadAllowedByRules(const Pin& pin) const {
  if (board == nullptr || !board->rules) return false;
  if (board->rules->isViaInPad()) return true;
  return board->rules->isViaTouchingPad() && !holeInPad(pin);
}

bool Via::holeInPad(const Pin& pin) const {
  auto* self = const_cast<Via*>(this);
  auto& mutablePin = const_cast<Pin&>(pin);
  double drillRadius = getPadstack()->getDrillRadius();
  IntPointPtr center = as<IntPoint>(self->getCenter());
  if (drillRadius <= 0 || !center) return false;
  Circle hole(center, static_cast<int>(std::ceil(drillRadius)));
  int fromLayer = std::max(firstLayer(), pin.firstLayer());
  int toLayer = std::min(lastLayer(), pin.lastLayer());
  for (int layer = fromLayer; layer <= toLayer; layer++) {
    ShapePtr pad = mutablePin.getShapeOnLayer(layer);
    if (pad && pad->intersects(hole)) return true;
  }
  return false;
}

bool Via::isTail() {
  ItemSet contactList = getNormalContacts();
  if (contactList.size() <= 1) return true;
  auto it = contactList.begin();
  Item* currentContactItem = *it;
  int firstContactFirstLayer = currentContactItem->firstLayer();
  int firstContactLastLayer = currentContactItem->lastLayer();
  for (++it; it != contactList.end(); ++it) {
    currentContactItem = *it;
    if (currentContactItem->firstLayer() != firstContactFirstLayer ||
        currentContactItem->lastLayer() != firstContactLastLayer) {
      return false;
    }
  }
  return true;
}

void Via::changePlacementSide(const IntPoint& pole) {
  if (board == nullptr) return;
  core::library::Padstack* newPadstack = board->library->getMirroredViaPadstack(padstack_);
  if (newPadstack == nullptr) return;
  padstack_ = newPadstack;
  DrillItem::changePlacementSide(pole);
  clearDerivedData();
}

void Via::clearDerivedData() {
  DrillItem::clearDerivedData();
  precalculatedShapes_.reset();
  autorouteDrillInfo_.reset();
}

void Via::clearAutorouteInfo() {
  DrillItem::clearAutorouteInfo();
  autorouteDrillInfo_.reset();
}

bool Via::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::VIAS);
}

}  // namespace freerouting::board::model::items
