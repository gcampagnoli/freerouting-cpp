// Port of app.freerouting.rules.NetClass and NetClasses
#include "freerouting/rules/NetClass.hpp"

#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>

namespace freerouting::rules {

using logger::FRLogger;

NetClass::NetClass(std::string name, board::model::structure::LayerStructurePtr layerStructure,
                   const ClearanceMatrix* clearanceMatrix, bool ignoredByAutorouter)
    : isIgnoredByAutorouter(ignoredByAutorouter),
      clearanceMatrix_(clearanceMatrix),
      boardLayerStructure_(std::move(layerStructure)),
      name_(std::move(name)) {
  size_t n = boardLayerStructure_->layers.size();
  traceHalfWidthArr_.assign(n, 0);
  activeRoutingLayerArr_.resize(n);
  for (size_t i = 0; i < n; i++) activeRoutingLayerArr_[i] = boardLayerStructure_->layers[i].isSignal;
}

void NetClass::setTraceHalfWidth(int value) {
  std::fill(traceHalfWidthArr_.begin(), traceHalfWidthArr_.end(), value);
}

void NetClass::setTraceHalfWidth(int layer, int value) {
  traceHalfWidthArr_.at(static_cast<size_t>(layer)) = value;
}

void NetClass::setTraceHalfWidthOnInner(int value) {
  for (int i = 1; i < layerCount() - 1; i++) traceHalfWidthArr_[static_cast<size_t>(i)] = value;
}

int NetClass::getTraceHalfWidth(int layer) const {
  if (layer < 0 || layer >= layerCount()) {
    FRLogger::warn(" NetClass.get_trace_half_width: layer out of range");
    return 0;
  }
  return traceHalfWidthArr_[static_cast<size_t>(layer)];
}

void NetClass::copySettingsFrom(const NetClass& other) {
  size_t n = std::min(other.traceHalfWidthArr_.size(), traceHalfWidthArr_.size());
  std::copy_n(other.traceHalfWidthArr_.begin(), n, traceHalfWidthArr_.begin());
  n = std::min(other.activeRoutingLayerArr_.size(), activeRoutingLayerArr_.size());
  std::copy_n(other.activeRoutingLayerArr_.begin(), n, activeRoutingLayerArr_.begin());
  defaultItemClearanceClasses = other.defaultItemClearanceClasses;
  isIgnoredByAutorouter = other.isIgnoredByAutorouter;
  isRoutedFirst = other.isRoutedFirst;
  viaRule_ = other.viaRule_;
  traceClearanceClass_ = other.traceClearanceClass_;
  shoveFixed_ = other.shoveFixed_;
  pullTight_ = other.pullTight_;
  ignoreCyclesWithAreas_ = other.ignoreCyclesWithAreas_;
  minimumTraceLength_ = other.minimumTraceLength_;
  maximumTraceLength_ = other.maximumTraceLength_;
  meanderConstraint_ = other.meanderConstraint_;
}

bool NetClass::isActiveRoutingLayer(int layerNumber) const {
  if (layerNumber < 0 || layerNumber >= static_cast<int>(activeRoutingLayerArr_.size())) {
    return false;
  }
  return activeRoutingLayerArr_[static_cast<size_t>(layerNumber)];
}

void NetClass::setActiveRoutingLayer(int layerNumber, bool active) {
  if (layerNumber < 0 || layerNumber >= static_cast<int>(activeRoutingLayerArr_.size())) return;
  activeRoutingLayerArr_[static_cast<size_t>(layerNumber)] = active;
}

void NetClass::setAllLayersActive(bool value) {
  std::fill(activeRoutingLayerArr_.begin(), activeRoutingLayerArr_.end(), value);
}

void NetClass::setAllInnerLayersActive(bool value) {
  for (int i = 1; i < layerCount() - 1; i++) activeRoutingLayerArr_[static_cast<size_t>(i)] = value;
}

bool NetClass::traceWidthIsLayerDependent() const {
  int compareValue = traceHalfWidthArr_[0];
  for (size_t i = 1; i < traceHalfWidthArr_.size(); i++) {
    if (boardLayerStructure_->layers[i].isSignal && traceHalfWidthArr_[i] != compareValue) {
      return true;
    }
  }
  return false;
}

bool NetClass::traceWidthIsInnerLayerDependent() const {
  int n = layerCount();
  if (n <= 3) return false;
  int firstInnerLayerNo = 1;
  while (firstInnerLayerNo < n - 1 &&
         !boardLayerStructure_->layers[static_cast<size_t>(firstInnerLayerNo)].isSignal) {
    ++firstInnerLayerNo;
  }
  if (firstInnerLayerNo >= n - 1) return false;
  int compareWidth = traceHalfWidthArr_[static_cast<size_t>(firstInnerLayerNo)];
  for (int i = firstInnerLayerNo + 1; i < n - 1; i++) {
    if (boardLayerStructure_->layers[static_cast<size_t>(i)].isSignal &&
        traceHalfWidthArr_[static_cast<size_t>(i)] != compareWidth) {
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------- NetClasses

NetClass* NetClasses::get(const std::string& name) const {
  for (const auto& c : classArr_) {
    if (c->getName() == name) return c.get();
  }
  return nullptr;
}

NetClass* NetClasses::append(const std::string& name,
                             board::model::structure::LayerStructurePtr layerStructure,
                             const ClearanceMatrix* clearanceMatrix, bool ignoredByAutorouter) {
  classArr_.push_back(std::make_shared<NetClass>(name, std::move(layerStructure), clearanceMatrix,
                                                 ignoredByAutorouter));
  return classArr_.back().get();
}

NetClass* NetClasses::append(board::model::structure::LayerStructurePtr layerStructure,
                             const ClearanceMatrix* clearanceMatrix) {
  std::string newName;
  int index = 0;
  do {
    ++index;
    newName = "class" + std::to_string(index);
  } while (get(newName) != nullptr);
  return append(newName, std::move(layerStructure), clearanceMatrix, false);
}

NetClass* NetClasses::find(int traceHalfWidth, int traceClearanceClass,
                           const ViaRule* viaRule) const {
  for (const auto& c : classArr_) {
    if (c->getTraceClearanceClass() == traceClearanceClass && c->getViaRule().get() == viaRule) {
      bool traceWidthsEqual = true;
      for (int i = 0; i < c->layerCount(); i++) {
        if (c->getTraceHalfWidth(i) != traceHalfWidth) {
          traceWidthsEqual = false;
          break;
        }
      }
      if (traceWidthsEqual) return c.get();
    }
  }
  return nullptr;
}

NetClass* NetClasses::find(const std::vector<int>& traceHalfWidthArr, int traceClearanceClass,
                           const ViaRule* viaRule) const {
  for (const auto& c : classArr_) {
    if (c->getTraceClearanceClass() == traceClearanceClass && c->getViaRule().get() == viaRule &&
        static_cast<int>(traceHalfWidthArr.size()) == c->layerCount()) {
      bool traceWidthsEqual = true;
      for (int i = 0; i < c->layerCount(); i++) {
        if (c->getTraceHalfWidth(i) != traceHalfWidthArr[static_cast<size_t>(i)]) {
          traceWidthsEqual = false;
          break;
        }
      }
      if (traceWidthsEqual) return c.get();
    }
  }
  return nullptr;
}

bool NetClasses::remove(const NetClass* netClass) {
  auto it = std::find_if(classArr_.begin(), classArr_.end(),
                         [netClass](const NetClassPtr& c) { return c.get() == netClass; });
  if (it == classArr_.end()) return false;
  removed_.push_back(*it);
  classArr_.erase(it);
  return true;
}

}  // namespace freerouting::rules
