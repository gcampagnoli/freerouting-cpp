// Port of app.freerouting.rules.BoardRules (the clearance class maintenance over board items is
// in board/facade/BoardRulesItems.cpp).
#include "freerouting/rules/BoardRules.hpp"

#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <stdexcept>

namespace freerouting::rules {

using logger::FRLogger;

BoardRules::BoardRules(board::model::structure::LayerStructurePtr layerStructure,
                       ClearanceMatrix clearanceMatrix)
    : clearanceMatrix(std::move(clearanceMatrix)),
      nets(this),
      layerStructure_(std::move(layerStructure)) {
  initDefaultMeanderConstraints(1000.0);
}

void BoardRules::initDefaultMeanderConstraints(double mmToBoardScale) {
  for (MeanderPatternType type : kAllMeanderPatternTypes) {
    if (!explicitMeanderConstraints_.count(type)) {
      defaultMeanderConstraints_.insert_or_assign(
          type, NetMeanderConstraint::createDefaultPreset(type, mmToBoardScale));
    }
  }
}

NetMeanderConstraint BoardRules::getDefaultMeanderConstraint(MeanderPatternType type) const {
  auto it = defaultMeanderConstraints_.find(type);
  if (it != defaultMeanderConstraints_.end()) return it->second;
  return NetMeanderConstraint::createDefaultPreset(type, 1000.0);
}

void BoardRules::setDefaultMeanderConstraint(MeanderPatternType type,
                                             const NetMeanderConstraint& c) {
  defaultMeanderConstraints_.insert_or_assign(type, c);
  explicitMeanderConstraints_.insert(type);
}

NetMeanderConstraint BoardRules::getMeanderConstraint(const Net* net,
                                                      MeanderPatternType fallbackType) const {
  if (net != nullptr) {
    if (net->hasExplicitMeanderConstraint()) return *net->getExplicitMeanderConstraint();
    if (net->getNetClass() != nullptr && net->getNetClass()->hasMeanderConstraint()) {
      return net->getNetClass()->getMeanderConstraint();
    }
  }
  return getDefaultMeanderConstraint(fallbackType);
}

NetMeanderConstraint BoardRules::getMeanderConstraint(const Net* net) const {
  MeanderPatternType defaultType = (net != nullptr && differentialPairs.findForNet(net) != nullptr)
                                       ? MeanderPatternType::DIFF_PAIR
                                       : MeanderPatternType::SINGLE_TRACK;
  return getMeanderConstraint(net, defaultType);
}

int BoardRules::getTraceHalfWidth(int netNumber, int layer) const {
  const Net* currentNet = nets.get(netNumber);
  if (currentNet == nullptr) {
    throw std::logic_error("BoardRules.getTraceHalfWidth: net " + std::to_string(netNumber) +
                           " not found");  // Java: NullPointerException
  }
  return std::max(currentNet->getNetClass()->getTraceHalfWidth(layer), minAllowedTraceHalfWidth_);
}

bool BoardRules::traceWidthsAreLayerDependent(int netNumber) const {
  int compareWidth = getTraceHalfWidth(netNumber, 0);
  for (int i = 1; i < layerStructure_->count(); i++) {
    if (getTraceHalfWidth(netNumber, i) != compareWidth) return true;
  }
  return false;
}

int BoardRules::getMinNetClassTraceHalfWidth() const {
  int result = minTraceHalfWidth_;
  for (int i = 0; i < netClasses.count(); i++) {
    const NetClass* netClass = netClasses.get(i);
    for (int layer = 0; layer < netClass->layerCount(); layer++) {
      int halfWidth = netClass->getTraceHalfWidth(layer);
      if (halfWidth > 0 && netClass->isActiveRoutingLayer(layer)) {
        result = std::min(result, halfWidth);
      }
    }
  }
  return result;
}

void BoardRules::setDefaultTraceHalfWidth(int layer, int value) {
  getDefaultNetClass()->setTraceHalfWidth(layer, value);
  minTraceHalfWidth_ = std::min(minTraceHalfWidth_, value);
  maxTraceHalfWidth_ = std::max(maxTraceHalfWidth_, value);
}

void BoardRules::setDefaultTraceHalfWidths(int value) {
  if (value <= 0) {
    FRLogger::warn("BoardRules.set_trace_half_widths: value out of range");
    return;
  }
  getDefaultNetClass()->setTraceHalfWidth(value);
  minTraceHalfWidth_ = std::min(minTraceHalfWidth_, value);
  maxTraceHalfWidth_ = std::max(maxTraceHalfWidth_, value);
}

NetClass* BoardRules::getDefaultNetClass() {
  if (netClasses.count() <= 0) createDefaultNetClass();
  return netClasses.get(0);
}

NetClass* BoardRules::getNewNetClass() {
  NetClass* result = netClasses.append(layerStructure_, &clearanceMatrix);
  result->setTraceClearanceClass(getDefaultNetClass()->getTraceClearanceClass());
  result->setViaRule(getDefaultViaRule());
  result->setTraceHalfWidth(getDefaultNetClass()->getTraceHalfWidth(0));
  return result;
}

NetClass* BoardRules::getNewNetClass(const std::string& name) {
  NetClass* result = netClasses.append(name, layerStructure_, &clearanceMatrix, false);
  result->setTraceClearanceClass(getDefaultNetClass()->getTraceClearanceClass());
  result->setViaRule(getDefaultViaRule());
  result->setTraceHalfWidth(getDefaultNetClass()->getTraceHalfWidth(0));
  return result;
}

void BoardRules::createDefaultViaRule(NetClass* netClass, const std::string& name) {
  auto defaultRule = std::make_shared<ViaRule>(name);
  int defaultViaClClass =
      netClass->defaultItemClearanceClasses.get(DefaultItemClearanceClasses::ItemClass::VIA);
  for (int i = 0; i < viaInfos.count(); i++) {
    const ViaInfoPtr& currentViaInfo = viaInfos.get(i);
    if (currentViaInfo->getClearanceClassIndex() != defaultViaClClass) continue;
    const core::library::Padstack* currentPadstack = currentViaInfo->getPadstack();
    int currentFromLayer = currentPadstack->fromLayer();
    int currentToLayer = currentPadstack->toLayer();
    ViaInfoPtr existingVia = defaultRule->getLayerRange(currentFromLayer, currentToLayer);
    if (existingVia != nullptr) {
      auto newShape = currentPadstack->getShape(currentFromLayer);
      auto existingShape = existingVia->getPadstack()->getShape(currentFromLayer);
      if (newShape->maxWidth() < existingShape->maxWidth()) {
        defaultRule->removeVia(existingVia.get());
        defaultRule->appendVia(currentViaInfo);
      }
    } else {
      defaultRule->appendVia(currentViaInfo);
    }
  }
  viaRules.push_back(defaultRule);
  netClass->setViaRule(defaultRule);
}

void BoardRules::createDefaultNetClass() {
  NetClass* defaultNetClass = netClasses.append("default", layerStructure_, &clearanceMatrix, false);
  defaultNetClass->setTraceHalfWidth(1500);
  defaultNetClass->setTraceClearanceClass(1);
}

NetClass* BoardRules::appendNetClass() {
  NetClass* newClass = netClasses.append(layerStructure_, &clearanceMatrix);
  const NetClass* defaultClass = netClasses.get(0);
  newClass->setViaRule(defaultClass->getViaRule());
  newClass->setTraceHalfWidth(defaultClass->getTraceHalfWidth(0));
  newClass->setTraceClearanceClass(defaultClass->getTraceClearanceClass());
  return newClass;
}

NetClass* BoardRules::appendNetClass(const std::string& name) {
  if (NetClass* foundClass = netClasses.get(name)) return foundClass;
  NetClass* newClass = netClasses.append(name, layerStructure_, &clearanceMatrix, false);
  const NetClass* defaultClass = netClasses.get(0);
  newClass->defaultItemClearanceClasses = defaultClass->defaultItemClearanceClasses;
  newClass->setViaRule(defaultClass->getViaRule());
  newClass->setTraceHalfWidth(defaultClass->getTraceHalfWidth(0));
  newClass->setTraceClearanceClass(defaultClass->getTraceClearanceClass());
  return newClass;
}

ViaRulePtr BoardRules::getViaRule(const std::string& name) const {
  for (const auto& r : viaRules) {
    if (r->name == name) return r;
  }
  return nullptr;
}

double BoardRules::getDefaultViaDiameter() const {
  ViaRulePtr defaultViaRule = getDefaultViaRule();
  if (defaultViaRule == nullptr || defaultViaRule->viaCount() <= 0) return 0;
  const core::library::Padstack* viaPadstack = defaultViaRule->getVia(0)->getPadstack();
  double result = viaPadstack->getShape(viaPadstack->fromLayer())->maxWidth();
  return std::max(result, viaPadstack->getShape(viaPadstack->toLayer())->maxWidth());
}

}  // namespace freerouting::rules

namespace freerouting::rules {

std::unique_ptr<BoardRules> BoardRules::deepCopy() const {
  auto result = std::make_unique<BoardRules>(layerStructure_, clearanceMatrix);
  result->clearanceToleranceUm = clearanceToleranceUm;
  result->pinClearanceSources = pinClearanceSources;
  result->traceAngleRestriction_ = traceAngleRestriction_;
  result->ignoreConduction_ = ignoreConduction_;
  result->minTraceHalfWidth_ = minTraceHalfWidth_;
  result->maxTraceHalfWidth_ = maxTraceHalfWidth_;
  result->minAllowedTraceHalfWidth_ = minAllowedTraceHalfWidth_;
  result->pinEdgeToTurnDist_ = pinEdgeToTurnDist_;
  result->useSlowAutorouteAlgorithm_ = useSlowAutorouteAlgorithm_;
  result->holeClearance_ = holeClearance_;
  result->minHoleToHole_ = minHoleToHole_;
  result->exactCopper_ = exactCopper_;
  result->viaInPad_ = viaInPad_;
  result->viaTouchingPad_ = viaTouchingPad_;
  result->defaultMeanderConstraints_ = defaultMeanderConstraints_;
  result->explicitMeanderConstraints_ = explicitMeanderConstraints_;

  // Via infos (the padstacks are shared with the source).
  std::map<const ViaInfo*, ViaInfoPtr> viaInfoMap;
  auto copyViaInfo = [&](const ViaInfoPtr& source) -> ViaInfoPtr {
    if (!source) return nullptr;
    auto found = viaInfoMap.find(source.get());
    if (found != viaInfoMap.end()) return found->second;
    auto copy = std::make_shared<ViaInfo>(source->getName(), source->getPadstack(), source->getClearanceClassIndex(),
                                          source->attachSmdAllowed(), result.get());
    viaInfoMap.emplace(source.get(), copy);
    return copy;
  };
  for (const ViaInfoPtr& viaInfo : viaInfos.all()) {
    result->viaInfos.add(copyViaInfo(viaInfo));
  }
  // Via rules.
  std::map<const ViaRule*, ViaRulePtr> viaRuleMap;
  auto copyViaRule = [&](const ViaRulePtr& source) -> ViaRulePtr {
    if (!source) return nullptr;
    if (source == ViaRule::EMPTY()) return source;
    auto found = viaRuleMap.find(source.get());
    if (found != viaRuleMap.end()) return found->second;
    auto copy = std::make_shared<ViaRule>(source->name);
    for (int i = 0; i < source->viaCount(); i++) copy->appendVia(copyViaInfo(source->getVia(i)));
    viaRuleMap.emplace(source.get(), copy);
    return copy;
  };
  for (const ViaRulePtr& viaRule : viaRules) {
    result->viaRules.push_back(copyViaRule(viaRule));
  }
  // Net classes.
  std::map<const NetClass*, NetClass*> netClassMap;
  for (int i = 0; i < netClasses.count(); i++) {
    const NetClass* source = netClasses.get(i);
    NetClass* copy = result->netClasses.appendCopy(*source);
    copy->rebindForCopy(&result->clearanceMatrix, copyViaRule(source->getViaRule()));
    netClassMap.emplace(source, copy);
  }
  // Nets (numbered 1..max in order, like the source).
  for (int netNumber = 1; netNumber <= nets.maxNetNumber(); netNumber++) {
    const Net* source = nets.get(netNumber);
    Net* copy = result->nets.add(source->name, source->subnetNumber, source->containsPlane());
    auto found = netClassMap.find(source->getNetClass());
    copy->copyStateFrom(*source, found != netClassMap.end() ? found->second : nullptr);
  }
  // Differential pairs.
  for (const DifferentialPair& pair : differentialPairs.all()) {
    Net* positive = pair.positiveNet() != nullptr ? result->nets.get(pair.positiveNet()->netNumber) : nullptr;
    Net* negative = pair.negativeNet() != nullptr ? result->nets.get(pair.negativeNet()->netNumber) : nullptr;
    result->differentialPairs.add(
        DifferentialPair(positive, negative, pair.baseName(), pair.coupledSpacing(), pair.maxSkew()));
  }
  return result;
}

}  // namespace freerouting::rules
