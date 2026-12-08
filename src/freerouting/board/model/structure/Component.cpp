// Port of app.freerouting.board.model.structure.Component and Components
//
// printInfo (GUI) and Java serialization (readObject) are not ported.

#include "freerouting/board/model/structure/Component.hpp"

#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace freerouting::board::model::structure {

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

// --- Component -------------------------------------------------------------------------------

Component::Component(std::string name, std::optional<FloatPoint> exactLocation,
                     double rotationInDegree, bool onFront, const core::library::Package* packageFront,
                     const core::library::Package* packageBack, int id, bool positionFixed,
                     std::optional<std::string> partNumber)
    : name(std::move(name)),
      id(id),
      positionFixed(positionFixed),
      libPackageFront_(packageFront),
      libPackageBack_(packageBack),
      partNumber_(std::move(partNumber)),
      location_(exactLocation ? PointPtr(exactLocation->round()) : nullptr),
      exactLocation_(exactLocation),
      rotationInDegree_(normalizeDegree(rotationInDegree)),
      onFront_(onFront) {}

PointPtr Component::getLocation() const {
  if (exactLocation_) return exactLocation_->round();
  return location_;
}

std::optional<FloatPoint> Component::getExactLocation() const {
  if (exactLocation_) return exactLocation_;
  if (!location_) return std::nullopt;
  return location_->toFloat();
}

PlacementTransform Component::placementTransform(bool rotateFirst) const {
  // Java passes a possibly null location; an unplaced component is transformed around (0,0).
  return PlacementTransform(getExactLocation().value_or(FloatPoint::ZERO()), rotationInDegree_,
                            !onFront_, rotateFirst);
}

void Component::restorePose(const Component& original) {
  exactLocation_ = original.exactLocation_;
  location_ = original.location_;
  rotationInDegree_ = original.rotationInDegree_;
  onFront_ = original.onFront_;
}

void Component::translateBy(const Vector& vector) {
  if (exactLocation_) {
    FloatPoint vf = vector.toFloat();
    exactLocation_ = FloatPoint(exactLocation_->x + vf.x, exactLocation_->y + vf.y);
    location_ = exactLocation_->round();
  } else if (location_) {
    location_ = location_->translateBy(vector);
    exactLocation_ = location_->toFloat();
  }
}

void Component::turn90Degree(int factor, const IntPoint& pole, bool flipStyleRotateFirst) {
  if (factor == 0) return;
  rotationInDegree_ =
      normalizeDegree(rotationInDegree_ + (flipStyleRotateFirst && !onFront_ ? -factor : factor) * 90);
  if (exactLocation_) {
    exactLocation_ = exactLocation_->turn90Degree(factor, pole.toFloat());
    location_ = exactLocation_->round();
  } else if (location_) {
    location_ = location_->turn90Degree(factor, pole);
    exactLocation_ = location_->toFloat();
  }
}

void Component::rotate(double angleInDegree, const IntPoint& pole, bool flipStyleRotateFirst) {
  if (angleInDegree == 0) return;
  if (std::fmod(angleInDegree, 90) == 0) {
    turn90Degree(static_cast<int>(angleInDegree / 90), pole, flipStyleRotateFirst);
    return;
  }
  double turnAngle = angleInDegree;
  if (flipStyleRotateFirst && !placedOnFront()) turnAngle = 360 - angleInDegree;
  rotationInDegree_ = normalizeDegree(rotationInDegree_ + turnAngle);
  if (exactLocation_) {
    exactLocation_ = exactLocation_->rotate(toRadians(angleInDegree), pole.toFloat());
    location_ = exactLocation_->round();
  } else if (location_) {
    location_ = location_->toFloat().rotate(toRadians(angleInDegree), pole.toFloat()).round();
    exactLocation_ = location_->toFloat();
  }
}

void Component::changeSide(const IntPoint& pole, bool flipStyleRotateFirst) {
  if (!flipStyleRotateFirst) rotationInDegree_ = std::fmod(360 - rotationInDegree_, 360);
  onFront_ = !onFront_;
  if (exactLocation_) {
    exactLocation_ = FloatPoint(2 * pole.x - exactLocation_->x, exactLocation_->y);
    location_ = exactLocation_->round();
  } else if (location_) {
    location_ = location_->mirrorVertical(pole);
    exactLocation_ = location_->toFloat();
  }
}

int Component::compareTo(const datastructures::ComparableObject& other) const {
  if (auto* component = dynamic_cast<const Component*>(&other)) {
    return javaCompareToIgnoreCase(name, component->name);
  }
  return 1;
}

std::shared_ptr<datastructures::UndoableObjects::Storable> Component::clone() const {
  auto result = std::make_shared<Component>(name, exactLocation_, rotationInDegree_, onFront_,
                                            libPackageFront_, libPackageBack_, id, positionFixed,
                                            partNumber_);
  // Java copies exactLocation only; a component placed by an integer location keeps it.
  result->location_ = location_;
  result->logicalPart_ = logicalPart_;
  return result;
}

const core::library::Package* Component::getPackage() const {
  return onFront_ ? libPackageFront_ : libPackageBack_;
}

// --- Components ------------------------------------------------------------------------------

Component* Components::addPrecise(const std::string& name, std::optional<FloatPoint> exactLocation,
                                  double rotationInDegree, bool onFront,
                                  const core::library::Package* packageFront,
                                  const core::library::Package* packageBack, bool positionFixed,
                                  std::optional<std::string> partNumber) {
  auto newComponent = std::make_shared<Component>(
      name, exactLocation, rotationInDegree, onFront, packageFront, packageBack,
      static_cast<int>(componentArr_.size()) + 1, positionFixed, std::move(partNumber));
  componentArr_.push_back(newComponent);
  undoList_.insert(newComponent);
  return newComponent.get();
}

void Components::copyFrom(const Components& source) {
  for (const auto& component : source.componentArr_) {
    auto copy = std::static_pointer_cast<Component>(component->clone());
    componentArr_.push_back(copy);
    undoList_.insert(copy);
  }
  flipStyleRotateFirst_ = source.flipStyleRotateFirst_;
}

Component* Components::add(const std::string& name, const PointPtr& location,
                           double rotationInDegree, bool onFront,
                           const core::library::Package* packageFront,
                           const core::library::Package* packageBack, bool positionFixed,
                           std::optional<std::string> partNumber) {
  std::optional<FloatPoint> exact;
  if (location) exact = location->toFloat();
  return addPrecise(name, exact, rotationInDegree, onFront, packageFront, packageBack,
                    positionFixed, std::move(partNumber));
}

Component* Components::add(const PointPtr& location, double rotation, bool onFront,
                           const core::library::Package* componentPackage) {
  std::string componentName = "Component#" + std::to_string(componentArr_.size() + 1);
  return add(componentName, location, rotation, onFront, componentPackage, componentPackage, false,
             std::nullopt);
}

Component* Components::copy(const Component& original, const Vector& translation,
                            const core::library::Package* componentPackage) {
  FloatPoint offset = translation.toFloat();
  FloatPoint location = *original.getExactLocation();
  FloatPoint translated(location.x + offset.x, location.y + offset.y);
  return addPrecise("Component#" + std::to_string(componentArr_.size() + 1), translated,
                    original.getRotationInDegree(), original.placedOnFront(), componentPackage,
                    componentPackage, false, original.getPartNumber());
}

Component* Components::get(const std::string& name) const {
  for (const auto& current : componentArr_) {
    if (current->name == name) return current.get();
  }
  return nullptr;
}

Component* Components::get(int componentId) const {
  if (componentId < 1 || componentId > static_cast<int>(componentArr_.size())) {
    throw std::out_of_range("Components.get: component id " + std::to_string(componentId));
  }
  Component* result = componentArr_[static_cast<size_t>(componentId - 1)].get();
  if (result != nullptr && result->id != componentId) {
    logger::warn("Components.get: inconsistent component ID");
  }
  return result;
}

std::vector<Component*> Components::getAll() const {
  std::vector<Component*> result;
  result.reserve(componentArr_.size());
  for (const auto& component : componentArr_) result.push_back(component.get());
  return result;
}

bool Components::undo(state::BoardObservers* observers) {
  if (!undoList_.undo(nullptr, nullptr)) return false;
  restoreComponentArrFromUndoList(observers);
  return true;
}

bool Components::redo(state::BoardObservers* observers) {
  if (!undoList_.redo(nullptr, nullptr)) return false;
  restoreComponentArrFromUndoList(observers);
  return true;
}

void Components::restoreComponentArrFromUndoList(state::BoardObservers* observers) {
  auto it = undoList_.startReadObject();
  for (;;) {
    auto currentComponent = std::dynamic_pointer_cast<Component>(undoList_.readObject(it));
    if (!currentComponent) break;
    componentArr_[static_cast<size_t>(currentComponent->id - 1)] = currentComponent;
    if (observers != nullptr) observers->notifyMoved(*currentComponent);
  }
}

void Components::move(int componentId, const Vector& vector) {
  Component* currentComponent = get(componentId);
  undoList_.saveForUndo(componentArr_[static_cast<size_t>(componentId - 1)]);
  currentComponent->translateBy(vector);
}

void Components::turn90Degree(int componentId, int factor, const IntPoint& pole) {
  Component* currentComponent = get(componentId);
  undoList_.saveForUndo(componentArr_[static_cast<size_t>(componentId - 1)]);
  currentComponent->turn90Degree(factor, pole, flipStyleRotateFirst_);
}

void Components::rotate(int componentId, double rotationInDegree, const IntPoint& pole) {
  Component* currentComponent = get(componentId);
  undoList_.saveForUndo(componentArr_[static_cast<size_t>(componentId - 1)]);
  currentComponent->rotate(rotationInDegree, pole, flipStyleRotateFirst_);
}

void Components::changeSide(int componentId, const IntPoint& pole) {
  Component* currentComponent = get(componentId);
  undoList_.saveForUndo(componentArr_[static_cast<size_t>(componentId - 1)]);
  currentComponent->changeSide(pole, flipStyleRotateFirst_);
}

}  // namespace freerouting::board::model::structure
