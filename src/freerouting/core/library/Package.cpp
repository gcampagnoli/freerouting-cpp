// Port of app.freerouting.core.library.Package, Packages, LogicalParts and BoardLibrary
#include "freerouting/core/library/Package.hpp"

#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/LogicalPart.hpp"
#include "freerouting/core/library/Packages.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cctype>

namespace freerouting::core::library {

using geometry::planar::FloatPoint;
using geometry::planar::Point;
using logger::FRLogger;

// ---------------------------------------------------------------- Package

Package::Pin::Pin(std::string name, int padstackId, const geometry::planar::Vector& relativeLocation,
                  double rotationInDegree)
    : Pin(std::move(name), padstackId, relativeLocation.toFloat(), rotationInDegree) {}

Package::Pin::Pin(std::string name, int padstackId, FloatPoint relativeLocation,
                  double rotationInDegree)
    : name(std::move(name)),
      padstackId(padstackId),
      relativeLocation(relativeLocation.round()->differenceBy(*Point::ZERO())),
      rotationInDegree(rotationInDegree),
      exactRelativeLocation_(relativeLocation) {}

Package::Package(std::string name, int id, std::vector<Pin> pins,
                 std::vector<geometry::planar::ShapePtr> outline, std::vector<double> outlineWidths,
                 std::vector<bool> outlineIsClosed, std::vector<Keepout> keepouts,
                 std::vector<Keepout> viaKeepouts, std::vector<Keepout> placeKeepoutArr,
                 bool isFront, const Packages& packageList)
    : name(std::move(name)),
      id(id),
      outline(std::move(outline)),
      outlineWidths(std::move(outlineWidths)),
      outlineIsClosed(std::move(outlineIsClosed)),
      keepouts(std::move(keepouts)),
      viaKeepouts(std::move(viaKeepouts)),
      placeKeepoutArr(std::move(placeKeepoutArr)),
      isFront(isFront),
      pins_(std::move(pins)),
      packageList_(packageList) {}

int Package::compareTo(const Package& other) const {
  int res = javaCompareToIgnoreCase(this->name, other.name);
  if (res != 0) return res;
  res = javaCompareTo(this->name, other.name);
  if (res != 0) return res;
  return (this->id < other.id) ? -1 : ((this->id == other.id) ? 0 : 1);
}

const Package::Pin* Package::getPin(int pinIndex) const {
  if (pinIndex < 0 || pinIndex >= pinCount()) {
    FRLogger::warn("Package.getPin: pinIndex out of range");
    return nullptr;
  }
  return &pins_[static_cast<size_t>(pinIndex)];
}

int Package::getPinIndex(const std::string& name) const {
  for (size_t i = 0; i < pins_.size(); i++) {
    if (pins_[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

// ---------------------------------------------------------------- Packages

namespace {
/// Java: SUFFIX_PATTERN ("::\d+$").matcher(name).replaceFirst("")
std::string stripNumericSuffix(const std::string& name) {
  size_t end = name.size();
  size_t i = end;
  while (i > 0 && std::isdigit(static_cast<unsigned char>(name[i - 1]))) --i;
  if (i == end || i < 2 || name[i - 1] != ':' || name[i - 2] != ':') return name;
  return name.substr(0, i - 2);
}
}  // namespace

Package* Packages::get(const std::string& name, bool isFront) const {
  Package* otherSidePackage = nullptr;
  for (const auto& p : packages_) {
    if (p != nullptr && p->name == name) {
      if (p->isFront == isFront) return p.get();
      otherSidePackage = p.get();
    }
  }
  if (otherSidePackage != nullptr) return otherSidePackage;
  for (const auto& p : packages_) {
    if (p != nullptr && javaEqualsIgnoreCase(p->name, name)) {
      if (p->isFront == isFront) return p.get();
      otherSidePackage = p.get();
    }
  }
  if (otherSidePackage != nullptr) return otherSidePackage;
  std::string baseName = stripNumericSuffix(name);
  if (!javaEqualsIgnoreCase(baseName, name)) {
    for (const auto& p : packages_) {
      if (p != nullptr && javaEqualsIgnoreCase(p->name, baseName)) {
        if (p->isFront == isFront) {
          FRLogger::warn("Package '" + name + "' not found; falling back to base package '" +
                         baseName + "'");
          return p.get();
        }
        otherSidePackage = p.get();
      }
    }
    if (otherSidePackage != nullptr) {
      FRLogger::warn("Package '" + name +
                     "' not found; falling back to other-side base package '" + baseName + "'");
      return otherSidePackage;
    }
  }
  return nullptr;
}

Package* Packages::get(int packageId) const {
  Package* result = packages_.at(static_cast<size_t>(packageId - 1)).get();
  if (result != nullptr && result->id != packageId) {
    FRLogger::warn("Packages.get: inconsistent package ID");
  }
  return result;
}

Package* Packages::add(const std::string& name, std::vector<Package::Pin> pins,
                       std::vector<geometry::planar::ShapePtr> outline,
                       std::vector<double> outlineWidths, std::vector<bool> outlineIsClosed,
                       std::vector<Package::Keepout> keepouts,
                       std::vector<Package::Keepout> viaKeepouts,
                       std::vector<Package::Keepout> placeKeepoutArr, bool isFront) {
  packages_.push_back(std::make_unique<Package>(
      name, count() + 1, std::move(pins), std::move(outline), std::move(outlineWidths),
      std::move(outlineIsClosed), std::move(keepouts), std::move(viaKeepouts),
      std::move(placeKeepoutArr), isFront, *this));
  return packages_.back().get();
}

Package* Packages::add(std::vector<Package::Pin> pins) {
  return add("Package#" + std::to_string(count() + 1), std::move(pins), {}, {}, {}, {}, {}, {},
             true);
}

// ---------------------------------------------------------------- LogicalParts

LogicalPart* LogicalParts::add(const std::string& name,
                               std::vector<LogicalPart::PartPin> partPinArr) {
  std::stable_sort(partPinArr.begin(), partPinArr.end(),
                   [](const auto& a, const auto& b) { return a.compareTo(b) < 0; });
  partArr_.push_back(std::make_unique<LogicalPart>(name, count() + 1, std::move(partPinArr)));
  return partArr_.back().get();
}

LogicalPart* LogicalParts::get(const std::string& name) const {
  for (const auto& p : partArr_) {
    if (p != nullptr && p->name == name) return p.get();
  }
  for (const auto& p : partArr_) {
    if (p != nullptr && javaEqualsIgnoreCase(p->name, name)) return p.get();
  }
  return nullptr;
}

LogicalPart* LogicalParts::get(int partId) const {
  if (partId < 1 || partId > count()) return nullptr;
  LogicalPart* result = partArr_[static_cast<size_t>(partId - 1)].get();
  if (result != nullptr && result->id != partId) {
    FRLogger::warn("LogicalParts.get: inconsistent part ID");
  }
  return result;
}

// ---------------------------------------------------------------- BoardLibrary

Padstack* BoardLibrary::getViaPadstack(int no) const {
  if (no < 0 || no >= viaPadstackCount()) return nullptr;
  return viaPadstacks_[static_cast<size_t>(no)];
}

Padstack* BoardLibrary::getViaPadstack(const std::string& name) const {
  for (Padstack* p : viaPadstacks_) {
    if (p->name == name) return p;
  }
  return nullptr;
}

bool BoardLibrary::addViaPadstack(Padstack* padstack) {
  if (getViaPadstack(padstack->name) != nullptr) return false;
  viaPadstacks_.push_back(padstack);
  return true;
}

bool BoardLibrary::removeViaPadstack(Padstack* padstack) {
  auto it = std::find(viaPadstacks_.begin(), viaPadstacks_.end(), padstack);
  if (it == viaPadstacks_.end()) return false;
  viaPadstacks_.erase(it);
  return true;
}

Padstack* BoardLibrary::getMirroredViaPadstack(Padstack* viaPadstack) const {
  int layerCount = this->padstacks->boardLayerStructure->count();
  if (viaPadstack->fromLayer() == 0 && viaPadstack->toLayer() == layerCount - 1) {
    return viaPadstack;
  }
  int newFromLayer = layerCount - viaPadstack->toLayer() - 1;
  int newToLayer = layerCount - viaPadstack->fromLayer() - 1;
  for (Padstack* p : viaPadstacks_) {
    if (p->fromLayer() == newFromLayer && p->toLayer() == newToLayer) return p;
  }
  return nullptr;
}

}  // namespace freerouting::core::library
