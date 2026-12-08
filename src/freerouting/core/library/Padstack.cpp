// Port of app.freerouting.core.library.Padstack and Padstacks
#include "freerouting/FastCast.hpp"
#include "freerouting/core/library/Padstack.hpp"

#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cctype>
#include <limits>

namespace freerouting::core::library {

using geometry::planar::ConvexShapePtr;
using geometry::planar::Direction;
using geometry::planar::DirectionPtr;
using logger::FRLogger;

Padstack::Padstack(std::string name, int id, std::vector<ConvexShapePtr> shapes,
                   std::vector<std::vector<ConvexShapePtr>> auxiliaryShapes, bool isDrillable,
                   bool placedAbsolute, const Padstacks& padstackList)
    : name(std::move(name)),
      id(id),
      attachAllowed(isDrillable),
      placedAbsolute(placedAbsolute),
      shapes_(std::move(shapes)),
      auxiliaryShapes_(std::move(auxiliaryShapes)),
      padstackList_(padstackList) {}

int Padstack::compareTo(const Padstack& other) const {
  int res = javaCompareToIgnoreCase(this->name, other.name);
  if (res != 0) return res;
  res = javaCompareTo(this->name, other.name);
  if (res != 0) return res;
  return (this->id < other.id) ? -1 : ((this->id == other.id) ? 0 : 1);
}

namespace {
bool isDigitOrDot(char c) { return (c >= '0' && c <= '9') || c == '.'; }
}  // namespace

double Padstack::getDrillRadius() const {
  if (explicitDrillRadius) return *explicitDrillRadius;
  if (cachedDrillRadius_) return *cachedDrillRadius_;
  // Java catches NumberFormatException / ArrayIndexOutOfBoundsException and falls through;
  // here the parse helpers return std::nullopt instead.
  [&] {
    size_t colonIndex = name.find(':');
    if (colonIndex == std::string::npos) return;
    size_t underscoreIndex = name.find('_', colonIndex);
    std::string drillStr = (underscoreIndex != std::string::npos && underscoreIndex > colonIndex)
                               ? name.substr(colonIndex + 1, underscoreIndex - colonIndex - 1)
                               : name.substr(colonIndex + 1);
    auto drillDia = javaParseDouble(javaKeepOnly(drillStr, isDigitOrDot));
    if (!drillDia) return;
    // Java: name.lastIndexOf('_', colonIndex)
    size_t lastUnderscore = name.rfind('_', colonIndex);
    if (lastUnderscore == std::string::npos) return;
    std::string outerStr = name.substr(lastUnderscore + 1, colonIndex - lastUnderscore - 1);
    double outerDia;
    if (outerStr.find('x') != std::string::npos) {
      std::vector<std::string> parts = javaSplit(outerStr, 'x');
      if (parts.size() < 2) return;
      auto w = javaParseDouble(javaKeepOnly(parts[0], isDigitOrDot));
      if (!w) return;
      auto h = javaParseDouble(javaKeepOnly(parts[1], isDigitOrDot));
      if (!h) return;
      outerDia = std::min(*w, *h);
    } else {
      auto o = javaParseDouble(javaKeepOnly(outerStr, isDigitOrDot));
      if (!o) return;
      outerDia = *o;
    }
    if (outerDia > 0) {
      double actualOuterRadius = getSmallestRadius();
      if (actualOuterRadius > 0) cachedDrillRadius_ = actualOuterRadius * (*drillDia / outerDia);
    }
  }();
  if (cachedDrillRadius_) return *cachedDrillRadius_;
  cachedDrillRadius_ = getSmallestRadius() * 0.45;
  return *cachedDrillRadius_;
}

double Padstack::getSmallestRadius() const {
  double minRadius = std::numeric_limits<double>::max();
  for (const ConvexShapePtr& shape : shapes_) {
    if (shape != nullptr) {
      auto box = shape->boundingBox();
      double radius = std::min(box->width(), box->height()) / 2.0;
      if (radius < minRadius) minRadius = radius;
    }
  }
  return minRadius == std::numeric_limits<double>::max() ? 0.0 : minRadius;
}

ConvexShapePtr Padstack::getShape(int layer) const {
  if (layer < 0 || layer >= boardLayerCount()) {
    FRLogger::warn("Padstack.get_layer layer out of range");
    return nullptr;
  }
  return shapes_[static_cast<size_t>(layer)];
}

const PadOval* Padstack::getOval(int layer) const {
  if (layer < 0 || layer >= static_cast<int>(ovals_.size())) return nullptr;
  const auto& o = ovals_[static_cast<size_t>(layer)];
  return o ? &*o : nullptr;
}

const std::vector<ConvexShapePtr>& Padstack::getAuxiliaryShapes(int layer) const {
  static const std::vector<ConvexShapePtr> kEmpty;
  if (layer < 0 || layer >= static_cast<int>(auxiliaryShapes_.size())) return kEmpty;
  return auxiliaryShapes_[static_cast<size_t>(layer)];
}

bool Padstack::hasAuxiliaryShapes() const {
  return std::any_of(auxiliaryShapes_.begin(), auxiliaryShapes_.end(),
                     [](const auto& aux) { return !aux.empty(); });
}

int Padstack::fromLayer() const {
  int result = 0;
  while (result < boardLayerCount() && shapes_[static_cast<size_t>(result)] == nullptr) ++result;
  return result;
}

int Padstack::toLayer() const {
  int result = boardLayerCount() - 1;
  while (result >= 0 && shapes_[static_cast<size_t>(result)] == nullptr) --result;
  return result;
}

std::vector<DirectionPtr> Padstack::getTraceExitDirections(int layer, double factor) const {
  std::vector<DirectionPtr> result;
  if (layer < 0 || layer >= boardLayerCount()) return result;
  const ConvexShapePtr& currentShape = shapes_[static_cast<size_t>(layer)];
  if (currentShape == nullptr) return result;
  if (fastCast<const geometry::planar::IntBox>(currentShape.get()) == nullptr &&
      fastCast<const geometry::planar::IntOctagon>(currentShape.get()) == nullptr) {
    return result;
  }
  auto currentBox = currentShape->boundingBox();
  int w = currentBox->width();
  int h = currentBox->height();
  bool allDirs = std::max(w, h) < factor * std::min(w, h);
  if (allDirs || w >= h) {
    result.push_back(Direction::RIGHT());
    result.push_back(Direction::LEFT());
  }
  if (allDirs || w <= h) {
    result.push_back(Direction::UP());
    result.push_back(Direction::DOWN());
  }
  return result;
}

// ---------------------------------------------------------------- Padstacks

Padstack* Padstacks::get(const std::string& name) const {
  for (const auto& p : padstacks_) {
    if (p != nullptr && p->name == name) return p.get();
  }
  for (const auto& p : padstacks_) {
    if (p != nullptr && javaEqualsIgnoreCase(p->name, name)) return p.get();
  }
  return nullptr;
}

Padstack* Padstacks::get(int padstackId) const {
  if (padstackId <= 0 || padstackId > count()) {
    FRLogger::warn("Padstacks.get: 1 <= padstackId <= " + std::to_string(count()) + " expected");
    return nullptr;
  }
  Padstack* result = padstacks_[static_cast<size_t>(padstackId - 1)].get();
  if (result != nullptr && result->id != padstackId) {
    FRLogger::warn("Padstacks.get: inconsistent padstack ID");
  }
  return result;
}

double Padstacks::getMaxDrillRadius() const {
  double max = 0.0;
  for (const auto& p : padstacks_) {
    if (p != nullptr) max = std::max(max, p->getDrillRadius());
  }
  return max;
}

Padstack* Padstacks::add(const std::string& name, std::vector<ConvexShapePtr> shapes,
                         std::vector<std::vector<ConvexShapePtr>> auxiliaryShapes,
                         bool drillAllowed, bool placedAbsolute) {
  padstacks_.push_back(std::unique_ptr<Padstack>(
      new Padstack(name, count() + 1, std::move(shapes), std::move(auxiliaryShapes), drillAllowed,
                   placedAbsolute, *this)));
  return padstacks_.back().get();
}

Padstack* Padstacks::add(const std::string& name, std::vector<ConvexShapePtr> shapes,
                         bool drillAllowed, bool placedAbsolute) {
  return add(name, std::move(shapes), {}, drillAllowed, placedAbsolute);
}

Padstack* Padstacks::add(std::vector<ConvexShapePtr> shapes) {
  return add("padstack#" + std::to_string(count() + 1), std::move(shapes), false, false);
}

Padstack* Padstacks::add(std::vector<ConvexShapePtr> shapes,
                         std::vector<std::vector<ConvexShapePtr>> auxiliaryShapes) {
  return add("padstack#" + std::to_string(count() + 1), std::move(shapes),
             std::move(auxiliaryShapes), false, false);
}

Padstack* Padstacks::add(const ConvexShapePtr& shape, int fromLayer, int toLayer) {
  int layerCount = boardLayerStructure->count();
  std::vector<ConvexShapePtr> shapes(static_cast<size_t>(layerCount));
  int firstLayer = std::max(fromLayer, 0);
  int lastLayer = std::min(toLayer, layerCount - 1);
  for (int i = firstLayer; i <= lastLayer; i++) shapes[static_cast<size_t>(i)] = shape;
  return add(std::move(shapes));
}

}  // namespace freerouting::core::library
