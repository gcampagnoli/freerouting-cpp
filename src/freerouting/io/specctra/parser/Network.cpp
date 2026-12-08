#include "freerouting/io/specctra/parser/Network.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/LogicalPart.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/core/library/Packages.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/PolylineArea.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/io/KiCadNetClassNames.hpp"
#include "freerouting/io/specctra/parser/ComponentPlacement.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/Net.hpp"
#include "freerouting/io/specctra/parser/NetList.hpp"
#include "freerouting/io/specctra/parser/PartLibrary.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/io/specctra/parser/Structure.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/DefaultItemClearanceClasses.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/NetLengthConstraint.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <regex>
#include <set>
#include <vector>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
using board::facade::BasicBoard;
using board::facade::RoutingBoard;
using board::model::structure::FixedState;
using ItemClass = rules::DefaultItemClearanceClasses::ItemClass;
namespace planar = geometry::planar;
namespace library = core::library;

namespace {

const char* const NON_WIRE_ITEM_CLASS_NAMES[] = {"via", "smd", "pin", "area"};

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

std::string removeNumberSuffixes(const std::string& name) {
  static const std::regex pattern(R"(\.\d+)");
  return std::regex_replace(name, pattern, "");
}

/// Java LinkedHashSet<Integer>: insertion ordered, no duplicates.
void addUnique(std::vector<int>& set, int value) {
  if (std::find(set.begin(), set.end(), value) == set.end()) {
    set.push_back(value);
  }
}

std::vector<std::vector<Net::Pin>> createOrderedSubnets(const std::vector<Net::Pin>& pinList) {
  std::vector<std::vector<Net::Pin>> result;
  if (pinList.empty()) {
    return result;
  }
  for (std::size_t i = 1; i < pinList.size(); i++) {
    std::set<Net::Pin> currentSubnetPinList{pinList[i - 1], pinList[i]};
    result.emplace_back(currentSubnetPinList.begin(), currentSubnetPinList.end());
  }
  return result;
}

bool readNetPins(IJFlexScanner& scanner, const std::function<void(Net::Pin)>& addPin) {
  std::string componentName;
  while (!(componentName = scanner.nextString(true, u'-')).empty()) {
    scanner.yybegin(SpecctraDsnStreamReader::SPEC_CHAR);
    scanner.nextToken();
    std::string pinName = scanner.nextString(true);
    addPin(Net::Pin(componentName, pinName));
  }
  Token nextToken = scanner.nextToken();
  if (nextToken.isNull()) {
    logger::warn("Network.read_net_pins: unexpected end of file" + at(scanner));
    return false;
  }
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Network.read_net_pins: expected closed bracket is missing" + at(scanner));
  }
  return true;
}

void createDefaultViaInfos(BasicBoard& board, rules::NetClass* netClass, bool attachAllowed) {
  int clearanceClassIndex = netClass->defaultItemClearanceClasses.get(ItemClass::VIA);
  bool isDefaultClass = netClass == board.rules->getDefaultNetClass();
  for (int i = 0; i < board.library->viaPadstackCount(); i++) {
    library::Padstack* currentPadstack = board.library->getViaPadstack(i);
    bool viaAttachAllowed = attachAllowed && currentPadstack->attachAllowed;
    std::string viaName;
    if (isDefaultClass) {
      viaName = currentPadstack->name;
    } else {
      viaName = currentPadstack->name + DsnFile::CLASS_CLEARANCE_SEPARATOR + netClass->getName();
    }
    auto foundViaInfo = std::make_shared<rules::ViaInfo>(viaName, currentPadstack, clearanceClassIndex,
                                                         viaAttachAllowed, board.rules.get());
    board.rules->viaInfos.add(foundViaInfo);
  }
}

void insertViaInfos(const std::list<rules::ViaInfoPtr>& viaInfos, BasicBoard& board, bool attachAllowed) {
  if (!viaInfos.empty()) {
    for (const rules::ViaInfoPtr& currentInfo : viaInfos) {
      board.rules->viaInfos.add(currentInfo);
    }
  } else {
    createDefaultViaInfos(board, board.rules->getDefaultNetClass(), attachAllowed);
  }
}

void insertViaRules(const std::list<std::list<std::string>>& viaRules, BasicBoard& board) {
  bool ruleFound = false;
  for (const std::list<std::string>& currentList : viaRules) {
    if (currentList.size() < 2) {
      continue;
    }
    if (Network::addViaRule(currentList, board)) {
      ruleFound = true;
    }
  }
  if (!ruleFound) {
    board.rules->createDefaultViaRule(board.rules->getDefaultNetClass(), "default");
  }
  for (int i = 0; i < board.rules->netClasses.count(); i++) {
    board.rules->netClasses.get(i)->setViaRule(board.rules->getDefaultViaRule());
  }
}

int copyClearanceClass(rules::ClearanceMatrix& matrix, const std::string& name, int source) {
  if (!matrix.appendClass(name)) {
    return matrix.getNo(name);
  }
  int result = matrix.getNo(name);
  for (int layer = 0; layer < matrix.getLayerCount(); layer++) {
    for (int other = 1; other < result; other++) {
      int value = matrix.getValue(source, other, layer, false);
      matrix.setValue(result, other, layer, value);
      matrix.setValue(other, result, layer, value);
    }
    matrix.setValue(result, result, layer, matrix.getValue(source, source, layer, false));
  }
  return result;
}

int copyPrivateClearanceClass(rules::ClearanceMatrix& matrix, std::string name, int source) {
  while (matrix.getNo(name) >= 0) {
    name += "_";
  }
  return copyClearanceClass(matrix, name, source);
}

std::optional<ItemClass> itemClassOf(const std::string& itemClassName) {
  if (itemClassName == "via") return ItemClass::VIA;
  if (itemClassName == "pin") return ItemClass::PIN;
  if (itemClassName == "smd") return ItemClass::SMD;
  if (itemClassName == "area") return ItemClass::AREA;
  return std::nullopt;
}

const char* itemClassLowerName(ItemClass type) {
  switch (type) {
    case ItemClass::NONE: return "none";
    case ItemClass::TRACE: return "trace";
    case ItemClass::VIA: return "via";
    case ItemClass::PIN: return "pin";
    case ItemClass::SMD: return "smd";
    case ItemClass::AREA: return "area";
  }
  return "";
}

int getClearanceClass(rules::ClearanceMatrix& clearanceMatrix, rules::NetClass* netClass,
                      const std::string& itemClassName) {
  if (itemClassName == "wire") {
    return netClass->getTraceClearanceClass();
  }
  std::optional<ItemClass> itemClass = itemClassOf(itemClassName);
  std::string name = netClass->getName() + DsnFile::CLASS_CLEARANCE_SEPARATOR + itemClassName;
  int source = !itemClass ? netClass->getTraceClearanceClass()
                          : netClass->defaultItemClearanceClasses.get(*itemClass);
  int result = copyClearanceClass(clearanceMatrix, name, source);
  if (itemClass) {
    netClass->defaultItemClearanceClasses.set(*itemClass, result);
  }
  return result;
}

void createDefaultClearanceClasses(rules::NetClass* netClass, rules::ClearanceMatrix& clearanceMatrix) {
  for (const char* itemClassName : NON_WIRE_ITEM_CLASS_NAMES) {
    getClearanceClass(clearanceMatrix, netClass, itemClassName);
  }
}

void addClearanceRule(rules::BoardRules& rules, rules::NetClass* netClass, const Rule::ClearanceRule& rule,
                      int layerIndex, const CoordinateTransform& coordinateTransform) {
  rules::ClearanceMatrix& clearanceMatrix = rules.clearanceMatrix;
  int currentClearance = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(rule.value)));
  const std::string className = netClass->getName();
  int classNo = clearanceMatrix.getNo(className);
  bool isNewClass = classNo < 0;
  if (isNewClass) {
    clearanceMatrix.appendClass(className);
    classNo = clearanceMatrix.getNo(className);
    netClass->defaultItemClearanceClasses.setAll(classNo);
  }
  netClass->setTraceClearanceClass(classNo);
  if (rule.clearanceClassPairs.empty()) {
    if (layerIndex < 0) {
      clearanceMatrix.setValue(classNo, classNo, currentClearance);
    } else {
      clearanceMatrix.setValue(classNo, classNo, layerIndex, currentClearance);
    }
    std::set<int> netClassClearanceClasses;
    for (int i = 0; i < rules.netClasses.count(); i++) {
      netClassClearanceClasses.insert(rules.netClasses.get(i)->getTraceClearanceClass());
    }
    int startLayer = (layerIndex < 0 || isNewClass) ? 0 : layerIndex;
    int endLayer = (layerIndex < 0 || isNewClass) ? clearanceMatrix.getLayerCount() : layerIndex + 1;
    for (int i = 1; i < clearanceMatrix.getClassCount(); i++) {
      if (i == classNo) {
        continue;
      }
      bool otherNetClass = netClassClearanceClasses.count(i) > 0;
      if (!otherNetClass && !isNewClass) {
        continue;
      }
      for (int j = startLayer; j < endLayer; j++) {
        int ownValue = clearanceMatrix.getValue(classNo, classNo, j, false);
        int otherValue = otherNetClass ? clearanceMatrix.getValue(i, i, j, false)
                                       : clearanceMatrix.getValue(classNo, i, j, false);
        int currentValue = std::max(otherValue, ownValue);
        clearanceMatrix.setValue(classNo, i, j, currentValue);
        clearanceMatrix.setValue(i, classNo, j, currentValue);
      }
    }
    return;
  }
  if (Structure::containsWireClearancePair(rule.clearanceClassPairs)) {
    createDefaultClearanceClasses(netClass, clearanceMatrix);
  }
  for (const std::string& currentString : rule.clearanceClassPairs) {
    std::vector<std::string> currentPair = javaSplit(currentString, '_');
    if (currentPair.size() != 2) {
      continue;
    }
    int firstClassNo = getClearanceClass(clearanceMatrix, netClass, currentPair[0]);
    int secondClassNo = getClearanceClass(clearanceMatrix, netClass, currentPair[1]);
    if (layerIndex < 0) {
      clearanceMatrix.setValue(firstClassNo, secondClassNo, currentClearance);
      clearanceMatrix.setValue(secondClassNo, firstClassNo, currentClearance);
    } else {
      clearanceMatrix.setValue(firstClassNo, secondClassNo, layerIndex, currentClearance);
      clearanceMatrix.setValue(secondClassNo, firstClassNo, layerIndex, currentClearance);
    }
  }
}

void createViaRule(const std::list<std::string>& useVia, rules::NetClass* netClass, BasicBoard& board) {
  auto newViaRule = std::make_shared<rules::ViaRule>(netClass->getName());
  int defaultViaClClass = netClass->defaultItemClearanceClasses.get(ItemClass::VIA);
  for (const std::string& currentViaName : useVia) {
    std::string cleanedViaName = removeNumberSuffixes(currentViaName);
    for (int i = 0; i < board.rules->viaInfos.count(); i++) {
      const rules::ViaInfoPtr& currentViaInfo = board.rules->viaInfos.get(i);
      if (currentViaInfo->getClearanceClassIndex() == defaultViaClClass) {
        const std::string& padstackName = currentViaInfo->getPadstack()->name;
        if (padstackName == currentViaName || padstackName == cleanedViaName) {
          newViaRule->appendVia(currentViaInfo);
        }
      }
    }
  }
  board.rules->viaRules.push_back(newViaRule);
  netClass->setViaRule(newViaRule);
}

void createActiveTraceLayers(const std::list<std::string>& useLayer, const LayerStructure& layerStructure,
                             rules::NetClass* netClass) {
  const int layerCount = static_cast<int>(layerStructure.layers.size());
  for (int i = 0; i < layerCount; i++) {
    netClass->setActiveRoutingLayer(i, false);
  }
  for (const std::string& curLayerName : useLayer) {
    int currentNo = layerStructure.getNo(curLayerName);
    netClass->setActiveRoutingLayer(currentNo, true);
  }
  for (int i = 0; i < layerCount; i++) {
    if (!netClass->isActiveRoutingLayer(i)) {
      netClass->setTraceHalfWidth(i, 0);
    }
  }
}

// ---- class_class ----

struct ClassPairRule {
  rules::NetClass* firstClass;
  rules::NetClass* secondClass;
  const Rule::ClearanceRule* clearance;
  int layerIndex;

  int specificity() const { return (layerIndex < 0 ? 0 : 2) + (clearance->clearanceClassPairs.empty() ? 0 : 1); }
};

void collectClassPairRules(const NetClass::ClassClass& classClass, rules::NetClass* firstClass,
                           rules::NetClass* secondClass, BasicBoard& board, std::vector<ClassPairRule>& rules) {
  for (const RulePtr& currentRule : classClass.rules) {
    if (const auto* clearance = dynamic_cast<const Rule::ClearanceRule*>(currentRule.get())) {
      rules.push_back({firstClass, secondClass, clearance, -1});
    } else {
      logger::warn("Network.insert_class_pair_info: unexpected rule");
    }
  }
  for (const Rule::LayerRule& layerRule : classClass.layerRules) {
    for (const std::string& layerName : layerRule.layerNames) {
      int layerIndex = board.layerStructure->getNo(layerName);
      if (layerIndex < 0) {
        logger::warn("Network.insert_class_pair_info: layer not found at '" + layerName + "'");
        continue;
      }
      for (const RulePtr& currentRule : layerRule.rules) {
        if (const auto* clearance = dynamic_cast<const Rule::ClearanceRule*>(currentRule.get())) {
          rules.push_back({firstClass, secondClass, clearance, layerIndex});
        } else {
          logger::warn("Network.insert_class_pair_info: unexpected layer rule type");
        }
      }
    }
  }
}

/// type nullopt = all item classes (Java null).
std::vector<int> effectiveClearanceClasses(const rules::NetClass* netClass, std::optional<ItemClass> type) {
  std::vector<int> result;
  if (!type) {
    for (ItemClass item : rules::DefaultItemClearanceClasses::kAllItemClasses) {
      if (item != ItemClass::NONE) {
        addUnique(result, netClass->defaultItemClearanceClasses.get(item));
      }
    }
  } else {
    addUnique(result, netClass->defaultItemClearanceClasses.get(*type));
  }
  if ((!type || *type == ItemClass::VIA) && netClass->getViaRule() != nullptr) {
    for (int i = 0; i < netClass->getViaRule()->viaCount(); i++) {
      addUnique(result, netClass->getViaRule()->getVia(i)->getClearanceClassIndex());
    }
  }
  return result;
}

std::vector<int> mixedClearanceClasses(rules::ClearanceMatrix& matrix, rules::NetClass* netClass,
                                       const std::string& itemName) {
  std::optional<ItemClass> type;
  if (itemName == "wire") {
    type = ItemClass::TRACE;
  } else {
    type = itemClassOf(itemName);
  }
  if (!type) {
    return {getClearanceClass(matrix, netClass, itemName)};
  }
  return effectiveClearanceClasses(netClass, type);
}

void setMixedClearance(rules::ClearanceMatrix& matrix, const std::vector<int>& firstClasses,
                       const std::vector<int>& secondClasses, int layer, int value) {
  for (int first : firstClasses) {
    for (int second : secondClasses) {
      if (layer < 0) {
        matrix.setValue(first, second, value);
        matrix.setValue(second, first, value);
      } else {
        matrix.setValue(first, second, layer, value);
        matrix.setValue(second, first, layer, value);
      }
    }
  }
}

void addMixedClearanceRule(rules::ClearanceMatrix& clearanceMatrix, rules::NetClass* firstClass,
                           rules::NetClass* secondClass, const Rule::ClearanceRule& clearanceRule, int layerIndex,
                           const CoordinateTransform& coordinateTransform) {
  int currentClearance = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(clearanceRule.value)));
  if (clearanceRule.clearanceClassPairs.empty()) {
    setMixedClearance(clearanceMatrix, effectiveClearanceClasses(firstClass, std::nullopt),
                      effectiveClearanceClasses(secondClass, std::nullopt), layerIndex, currentClearance);
    return;
  }
  for (const std::string& pairName : clearanceRule.clearanceClassPairs) {
    std::vector<std::string> pair = javaSplit(pairName, '_');
    if (pair.size() != 2) {
      continue;
    }
    // Evaluation order of the arguments matters (getClearanceClass may append classes): Java
    // evaluates left to right.
    std::vector<int> a = mixedClearanceClasses(clearanceMatrix, firstClass, pair[0]);
    std::vector<int> b = mixedClearanceClasses(clearanceMatrix, secondClass, pair[1]);
    setMixedClearance(clearanceMatrix, a, b, layerIndex, currentClearance);
    std::vector<int> c = mixedClearanceClasses(clearanceMatrix, secondClass, pair[0]);
    std::vector<int> d = mixedClearanceClasses(clearanceMatrix, firstClass, pair[1]);
    setMixedClearance(clearanceMatrix, c, d, layerIndex, currentClearance);
  }
}

void prepareClassPairClearances(BasicBoard& board, rules::NetClass* netClass) {
  rules::ClearanceMatrix& matrix = board.rules->clearanceMatrix;
  int oldViaClass = netClass->defaultItemClearanceClasses.get(ItemClass::VIA);
  for (ItemClass type : rules::DefaultItemClearanceClasses::kAllItemClasses) {
    if (type == ItemClass::NONE) {
      continue;
    }
    int source = type == ItemClass::TRACE ? netClass->getTraceClearanceClass()
                                          : netClass->defaultItemClearanceClasses.get(type);
    std::string suffix = type == ItemClass::TRACE ? "wire" : itemClassLowerName(type);
    int localized =
        copyPrivateClearanceClass(matrix, netClass->getName() + DsnFile::CLASS_CLEARANCE_SEPARATOR + suffix, source);
    netClass->defaultItemClearanceClasses.set(type, localized);
    if (type == ItemClass::TRACE) {
      netClass->setTraceClearanceClass(localized);
    }
  }
  rules::ViaRulePtr oldRule = netClass->getViaRule();
  if (oldRule == nullptr) {
    return;
  }
  std::map<int, int> viaClasses;
  viaClasses.emplace(oldViaClass, netClass->defaultItemClearanceClasses.get(ItemClass::VIA));
  std::string ruleName = netClass->getName() + "_class_class";
  while (board.rules->getViaRule(ruleName) != nullptr) {
    ruleName += "_";
  }
  auto newRule = std::make_shared<rules::ViaRule>(ruleName);
  for (int i = 0; i < oldRule->viaCount(); i++) {
    rules::ViaInfoPtr via = oldRule->getVia(i);
    int sourceClass = via->getClearanceClassIndex();
    auto found = viaClasses.find(sourceClass);
    int localized;
    if (found != viaClasses.end()) {
      localized = found->second;
    } else {
      localized = copyPrivateClearanceClass(
          matrix, netClass->getName() + DsnFile::CLASS_CLEARANCE_SEPARATOR + "via", sourceClass);
      viaClasses.emplace(sourceClass, localized);
    }
    std::string viaName = via->getName() + "_" + ruleName;
    while (board.rules->viaInfos.nameExists(viaName)) {
      viaName += "_";
    }
    via = std::make_shared<rules::ViaInfo>(viaName, via->getPadstack(), localized, via->attachSmdAllowed(),
                                           board.rules.get());
    board.rules->viaInfos.add(via);
    newRule->appendVia(via);
  }
  board.rules->viaRules.push_back(newRule);
  netClass->setViaRule(newRule);
}

void insertClassPairs(const std::list<NetClass::ClassClass>& classClasses, ReadScopeParameter& scopeParameter) {
  BasicBoard& routingBoard = *scopeParameter.boardHandling.getRoutingBoard();
  std::set<const rules::NetClass*> preparedClasses;
  for (const NetClass::ClassClass& classClass : classClasses) {
    for (const std::string& name : classClass.classNames) {
      rules::NetClass* netClass = KiCadNetClassNames::resolveNetClass(*routingBoard.rules, name);
      if (netClass != nullptr && preparedClasses.insert(netClass).second) {
        prepareClassPairClearances(routingBoard, netClass);
      }
    }
  }
  std::vector<ClassPairRule> pairRules;
  for (const NetClass::ClassClass& currentClassClass : classClasses) {
    std::vector<rules::NetClass*> classes;
    for (const std::string& name : currentClassClass.classNames) {
      rules::NetClass* netClass = KiCadNetClassNames::resolveNetClass(*routingBoard.rules, name);
      if (netClass != nullptr) {
        classes.push_back(netClass);
      } else {
        logger::warn("Network.insert_class_pairs: class '" + name + "' not found");
      }
    }
    for (std::size_t i = 0; i < classes.size(); i++) {
      for (std::size_t j = i + 1; j < classes.size(); j++) {
        collectClassPairRules(currentClassClass, classes[i], classes[j], routingBoard, pairRules);
      }
    }
  }
  std::stable_sort(pairRules.begin(), pairRules.end(), [](const ClassPairRule& a, const ClassPairRule& b) {
    return a.specificity() < b.specificity();
  });
  if (!pairRules.empty() && !scopeParameter.coordinateTransform) {
    throwJavaNullPointer("Network.insert_class_pairs: coordinate transform");
  }
  for (const ClassPairRule& rule : pairRules) {
    addMixedClearanceRule(routingBoard.rules->clearanceMatrix, rule.firstClass, rule.secondClass, *rule.clearance,
                          rule.layerIndex, *scopeParameter.coordinateTransform);
  }
  for (board::model::items::ConductionArea* plane : scopeParameter.planesWithInheritedClearance) {
    rules::NetClass* netClass = routingBoard.rules->nets.get(plane->getNetNumber(0))->getNetClass();
    plane->changeClearanceClassIndex(netClass->defaultItemClearanceClasses.get(ItemClass::AREA));
  }
}

// ---- components ----

void insertComponent(const ComponentPlacement::ComponentLocation& location, const std::string& libKey,
                     ReadScopeParameter& scopeParameter) {
  RoutingBoard& routingBoard = *scopeParameter.boardHandling.getRoutingBoard();
  const library::Package* currentFrontPackage = routingBoard.library->packages->get(libKey, true);
  const library::Package* currentBackPackage = routingBoard.library->packages->get(libKey, false);
  if (currentFrontPackage == nullptr || currentBackPackage == nullptr) {
    logger::warn("Network.insert_component: component package not found" + at(scopeParameter.scanner));
    return;
  }
  std::optional<planar::FloatPoint> exactLocation;
  if (location.coor) {
    if (!scopeParameter.coordinateTransform) throwJavaNullPointer("Network.insert_component: coordinate transform");
    exactLocation = scopeParameter.coordinateTransform->dsnToBoard(location.coor->data());
  }
  double rotationInDegree = location.rotation;
  board::model::structure::Component* newComponent = routingBoard.components.addPrecise(
      location.name, exactLocation, rotationInDegree, location.isFront, currentFrontPackage, currentBackPackage,
      location.positionFixed, location.partNumber);
  if (!newComponent->isPlaced()) {
    return;
  }
  planar::VectorPtr componentTranslation = newComponent->getLocation()->differenceBy(*planar::Point::ZERO());
  FixedState fixedState = location.positionFixed ? FixedState::SYSTEM_FIXED : FixedState::UNFIXED;
  const library::Package* currentPackage = newComponent->getPackage();
  for (int i = 0; i < currentPackage->pinCount(); i++) {
    const library::Package::Pin* currentPin = currentPackage->getPin(i);
    library::Padstack* currentPadstack = routingBoard.library->padstacks->get(currentPin->padstackId);
    if (currentPadstack == nullptr) {
      logger::warn("Network.insert_component: pin padstack not found" + at(scopeParameter.scanner));
      return;
    }
    std::list<Net*> pinNets = scopeParameter.netlist.getNets(location.name, currentPin->name);
    std::vector<int> netNumberArray;
    for (Net* currentPinNet : pinNets) {
      rules::Net* currentBoardNet = routingBoard.rules->nets.get(currentPinNet->id.name, currentPinNet->id.subnetNumber);
      if (currentBoardNet == nullptr) {
        logger::warn("Network.insert_component: board net not found" + at(scopeParameter.scanner));
      } else {
        netNumberArray.push_back(currentBoardNet->netNumber);
      }
    }
    rules::Net* boardNet = netNumberArray.empty() ? nullptr : routingBoard.rules->nets.get(netNumberArray[0]);
    rules::NetClass* netClass =
        boardNet != nullptr ? boardNet->getNetClass() : routingBoard.rules->getDefaultNetClass();
    int clearanceClass = -1;
    auto pinInfo = location.pinInfos.find(currentPin->name);
    if (pinInfo != location.pinInfos.end()) {
      clearanceClass = routingBoard.rules->clearanceMatrix.getNo(pinInfo->second.clearanceClass);
    }
    if (clearanceClass < 0) {
      if (currentPadstack->fromLayer() == currentPadstack->toLayer()) {
        clearanceClass = netClass->defaultItemClearanceClasses.get(ItemClass::SMD);
      } else {
        clearanceClass = netClass->defaultItemClearanceClasses.get(ItemClass::PIN);
      }
    }
    board::model::items::Pin* newPin =
        routingBoard.insertPin(newComponent->id, i, netNumberArray, clearanceClass, fixedState);
    if (currentPadstack->hasAuxiliaryShapes()) {
      for (int padLayer = 0; padLayer < currentPadstack->boardLayerCount(); padLayer++) {
        const std::vector<planar::ConvexShapePtr>& auxShapes = currentPadstack->getAuxiliaryShapes(padLayer);
        if (auxShapes.empty()) {
          continue;
        }
        int boardLayer;
        if (newComponent->placedOnFront() || currentPadstack->placedAbsolute) {
          boardLayer = padLayer;
        } else {
          boardLayer = currentPadstack->boardLayerCount() - padLayer - 1;
        }
        if (boardLayer < 0 || boardLayer >= routingBoard.getLayerCount()) {
          continue;
        }
        for (const planar::ConvexShapePtr& aux : auxShapes) {
          planar::ShapePtr transformedAux = newPin->transformToBoard(aux);
          planar::AreaPtr auxArea;
          if (auto polyShape = std::dynamic_pointer_cast<const planar::PolylineShape>(transformedAux)) {
            auxArea = planar::PolylineArea::make(polyShape, {});
          } else if (transformedAux != nullptr) {
            auxArea = transformedAux;
          }
          if (auxArea != nullptr && !auxArea->isEmpty()) {
            routingBoard.insertObstacle(auxArea, boardLayer, netNumberArray, clearanceClass, newComponent->id,
                                        currentPin->name + "_aux", fixedState);
          }
        }
      }
    }
  }
  for (int k = 0; k <= 2; k++) {
    const std::vector<library::Package::Keepout>* keepouts;
    const std::map<std::string, ComponentPlacement::ItemClearanceInfo>* currentKeepoutInfos;
    if (k == 0) {
      keepouts = &currentPackage->keepouts;
      currentKeepoutInfos = &location.keepoutInfos;
    } else if (k == 1) {
      keepouts = &currentPackage->viaKeepouts;
      currentKeepoutInfos = &location.viaKeepoutInfos;
    } else {
      keepouts = &currentPackage->placeKeepoutArr;
      currentKeepoutInfos = &location.placeKeepoutInfos;
    }
    for (const library::Package::Keepout& currentKeepout : *keepouts) {
      int layer = currentKeepout.layer;
      if (layer >= routingBoard.getLayerCount()) {
        logger::warn("Network.insert_component: keepout layer is to big" + at(scopeParameter.scanner));
        continue;
      }
      if (layer >= 0 && !location.isFront) {
        layer = routingBoard.getLayerCount() - currentKeepout.layer - 1;
      }
      int clearanceClass = routingBoard.rules->getDefaultNetClass()->defaultItemClearanceClasses.get(ItemClass::AREA);
      auto keepoutInfo = currentKeepoutInfos->find(currentKeepout.name);
      if (keepoutInfo != currentKeepoutInfos->end()) {
        int currentClearanceClass = routingBoard.rules->clearanceMatrix.getNo(keepoutInfo->second.clearanceClass);
        if (currentClearanceClass > 0) {
          clearanceClass = currentClearanceClass;
        }
      }
      auto insert = [&](int targetLayer) {
        if (k == 0) {
          routingBoard.insertObstacle(currentKeepout.area, targetLayer, componentTranslation, rotationInDegree,
                                      !location.isFront, clearanceClass, newComponent->id, currentKeepout.name,
                                      fixedState);
        } else if (k == 1) {
          routingBoard.insertViaObstacle(currentKeepout.area, targetLayer, componentTranslation, rotationInDegree,
                                         !location.isFront, clearanceClass, newComponent->id, currentKeepout.name,
                                         fixedState);
        } else {
          routingBoard.insertComponentObstacle(currentKeepout.area, targetLayer, componentTranslation,
                                               rotationInDegree, !location.isFront, clearanceClass, newComponent->id,
                                               currentKeepout.name, fixedState);
        }
      };
      if (layer >= 0) {
        insert(layer);
      } else {
        for (int j = 0; j < routingBoard.layerStructure->count(); j++) {
          if (routingBoard.layerStructure->layers[j].isSignal) {
            insert(j);
          }
        }
      }
    }
  }
  const std::vector<planar::ShapePtr>& outline = currentPackage->outline;
  int courtyardIdx = -1;
  if (outline.size() > 1) {
    double maxArea = -1;
    for (std::size_t i = 0; i < outline.size(); i++) {
      if (outline[i] != nullptr && outline[i]->boundingBox() != nullptr) {
        double area = outline[i]->boundingBox()->area();
        if (area > maxArea) {
          maxArea = area;
          courtyardIdx = static_cast<int>(i);
        }
      }
    }
  }
  for (std::size_t i = 0; i < outline.size(); i++) {
    bool isCourtyard = static_cast<int>(i) == courtyardIdx;
    if (i < currentPackage->outlineWidths.size() && currentPackage->outlineWidths[i] == 0.0) {
      isCourtyard = true;
    }
    bool isFabrication = false;
    if (!isCourtyard && i < currentPackage->outlineWidths.size() && currentPackage->outlineWidths[i] <= 110.0) {
      isFabrication = true;
    }
    bool isClosed = false;
    if (i < currentPackage->outlineIsClosed.size()) {
      isClosed = currentPackage->outlineIsClosed[i];
    }
    routingBoard.insertComponentOutline(outline[i], location.isFront, componentTranslation, rotationInDegree,
                                        newComponent->id, isCourtyard, isFabrication, isClosed, fixedState);
  }
}

void insertComponents(ReadScopeParameter& scopeParameter) {
  struct PlacedComponent {
    const std::string* libraryName;
    const ComponentPlacement::ComponentLocation* location;
  };
  std::vector<PlacedComponent> components;
  for (const ComponentPlacement& nextLibComponent : scopeParameter.placementList) {
    for (const ComponentPlacement::ComponentLocation& nextComponent : nextLibComponent.locations) {
      components.push_back({&nextLibComponent.libName, &nextComponent});
    }
  }
  if (scopeParameter.canonicalPlacementOrder) {
    std::stable_sort(components.begin(), components.end(), [](const PlacedComponent& a, const PlacedComponent& b) {
      return javaCompareTo(a.location->name, b.location->name) < 0;
    });
  }
  for (const PlacedComponent& component : components) {
    insertComponent(*component.location, *component.libraryName, scopeParameter);
  }
}

const library::Package* searchLibPackage(const std::string& partName,
                                         const std::list<PartLibrary::LogicalPartMapping>& logicalPartMappings,
                                         BasicBoard& board) {
  for (const PartLibrary::LogicalPartMapping& currentMapping : logicalPartMappings) {
    if (currentMapping.name == partName) {
      if (currentMapping.components.empty()) {
        logger::warn("Network.search_lib_package: component list empty at '" + partName + "'");
        return nullptr;
      }
      const std::string& componentName = *currentMapping.components.begin();
      board::model::structure::Component* currentComponent = board.components.get(componentName);
      if (currentComponent == nullptr) {
        logger::warn("Network.search_lib_package: component not found at '" + componentName + "'");
        return nullptr;
      }
      return currentComponent->getPackage();
    }
  }
  logger::warn("Network.search_lib_package: library package '" + partName + "' not found");
  return nullptr;
}

bool insertLogicalParts(ReadScopeParameter& scopeParameter) {
  BasicBoard& routingBoard = *scopeParameter.boardHandling.getRoutingBoard();
  for (const PartLibrary::LogicalPart& nextPart : scopeParameter.logicalParts) {
    const library::Package* libPackage =
        searchLibPackage(nextPart.name, scopeParameter.logicalPartMappings, routingBoard);
    if (libPackage == nullptr) {
      return false;
    }
    std::vector<library::LogicalPart::PartPin> boardPartPins;
    boardPartPins.reserve(nextPart.partPins.size());
    for (const PartLibrary::PartPin& currentPartPin : nextPart.partPins) {
      int pinIndex = libPackage->getPinIndex(currentPartPin.pinName);
      if (pinIndex < 0) {
        logger::warn("Network.insert_logical_parts: package pin not found at '" + currentPartPin.pinName + "'");
        return false;
      }
      boardPartPins.push_back(library::LogicalPart::PartPin{pinIndex, currentPartPin.pinName, currentPartPin.gateName,
                                                            currentPartPin.gateSwapCode, currentPartPin.gatePinName,
                                                            currentPartPin.gatePinSwapCode});
    }
    routingBoard.library->logicalParts.add(nextPart.name, std::move(boardPartPins));
  }
  for (const PartLibrary::LogicalPartMapping& nextMapping : scopeParameter.logicalPartMappings) {
    library::LogicalPart* currentLogicalPart = routingBoard.library->logicalParts.get(nextMapping.name);
    if (currentLogicalPart == nullptr) {
      logger::warn("Network.insert_logical_parts: logical part not found at '" + nextMapping.name + "'");
    }
    for (const std::string& currentCmpName : nextMapping.components) {
      board::model::structure::Component* currentComponent = routingBoard.components.get(currentCmpName);
      if (currentComponent != nullptr) {
        currentComponent->setLogicalPart(currentLogicalPart);
      } else {
        logger::warn("Network.insert_logical_parts: board component not found at '" + currentCmpName + "'");
      }
    }
  }
  return true;
}

// ---- net scope ----

bool readNetScope(IJFlexScanner& scanner, NetList& netList, RoutingBoard& board,
                  const CoordinateTransform* coordinateTransform, const LayerStructure& layerStructure) {
  const std::string netName = scanner.nextString();
  int subnetNumber = 1;
  Token nextToken = scanner.nextToken();
  bool scopeIsEmpty = nextToken.is(Keyword::CLOSED_BRACKET);
  if (nextToken.isInteger()) {
    subnetNumber = nextToken.integer();
  }
  bool pinOrderFound = false;
  std::vector<Net::Pin> pinList;
  std::list<RulePtr> netRules;
  std::optional<Circuit::ReadScopeResult> netCircuit;
  std::vector<std::vector<Net::Pin>> subnetPinLists;
  auto appendToPinList = [&pinList](Net::Pin pin) { pinList.push_back(std::move(pin)); };
  if (!scopeIsEmpty) {
    for (;;) {
      Token prevToken = nextToken;
      nextToken = scanner.nextToken();
      if (nextToken.isNull()) {
        logger::warn("Network.read_net_scope: unexpected end of file" + at(scanner));
        return false;
      }
      if (nextToken.is(Keyword::CLOSED_BRACKET)) {
        break;
      }
      if (prevToken.is(Keyword::OPEN_BRACKET)) {
        if (nextToken.is(Keyword::PINS)) {
          if (!readNetPins(scanner, appendToPinList)) {
            return false;
          }
        } else if (nextToken.is(Keyword::ORDER)) {
          pinOrderFound = true;
          if (!readNetPins(scanner, appendToPinList)) {
            return false;
          }
        } else if (nextToken.is(Keyword::FROMTO)) {
          std::set<Net::Pin> currentSubnetPinList;
          if (!readNetPins(scanner, [&currentSubnetPinList](Net::Pin pin) {
                currentSubnetPinList.insert(std::move(pin));
              })) {
            return false;
          }
          subnetPinLists.emplace_back(currentSubnetPinList.begin(), currentSubnetPinList.end());
        } else if (nextToken.is(Keyword::RULE)) {
          std::optional<std::list<RulePtr>> rules = Rule::readScope(scanner);
          if (!rules) throwJavaNullPointer("Network.read_net_scope: rule");
          netRules.insert(netRules.end(), rules->begin(), rules->end());
        } else if (nextToken.is(Keyword::CIRCUIT)) {
          std::optional<Circuit::ReadScopeResult> circuitResult = Circuit::readScope(scanner);
          if (circuitResult) {
            netCircuit = std::move(circuitResult);
          }
        } else if (nextToken.is(Keyword::LAYER_RULE)) {
          logger::warn("Network.read_net_scope: layer_rule not yet implemented" + at(scanner));
          ScopeKeyword::skipScope(scanner);
        } else {
          ScopeKeyword::skipScope(scanner);
        }
      }
    }
  }
  if (subnetPinLists.empty()) {
    if (pinOrderFound) {
      subnetPinLists = createOrderedSubnets(pinList);
    } else {
      subnetPinLists.push_back(pinList);
    }
  }
  for (const std::vector<Net::Pin>& currentPinList : subnetPinLists) {
    Net::Id netId(netName, subnetNumber);
    if (!netList.contains(netId)) {
      Net* newNet = netList.addNet(netId);
      bool containsPlane = layerStructure.containsPlane(netName);
      if (newNet != nullptr) {
        board.rules->nets.add(newNet->id.name, newNet->id.subnetNumber, containsPlane);
      }
    }
    Net* currentSubnet = netList.getNet(netId);
    if (currentSubnet == nullptr) {
      logger::warn("Network.read_net_scope: net not found in netlist" + at(scanner));
      return false;
    }
    currentSubnet->setPins(currentPinList);
    rules::Net* boardNet = board.rules->nets.get(currentSubnet->id.name, currentSubnet->id.subnetNumber);
    if ((boardNet != nullptr && netCircuit) || !netRules.empty()) {
      if (coordinateTransform == nullptr) throwJavaNullPointer("Network.read_net_scope: coordinate transform");
    }
    if (boardNet != nullptr && netCircuit) {
      double max = netCircuit->maxLength > 0 ? coordinateTransform->dsnToBoard(netCircuit->maxLength) : 0.0;
      double min = netCircuit->minLength > 0 ? coordinateTransform->dsnToBoard(netCircuit->minLength) : 0.0;
      if (max > 0 || min > 0) {
        boardNet->setLengthConstraint(rules::NetLengthConstraint{min, max});
      }
      if (netCircuit->hasMeanderConstraint()) {
        boardNet->setMeanderConstraint(
            netCircuit->toMeanderConstraint(rules::MeanderPatternType::SINGLE_TRACK, coordinateTransform));
      }
    }
    if (!netRules.empty()) {
      if (boardNet == nullptr) {
        logger::warn("Network.read_net_scope: board net not found" + at(scanner));
        return false;
      }
      for (const RulePtr& currentObject : netRules) {
        if (const auto* rule = dynamic_cast<const Rule::WidthRule*>(currentObject.get())) {
          rules::NetClass* defaultNetRule = board.rules->getDefaultNetClass();
          const double wireWidth = rule->value;
          int traceHalfwidth = static_cast<int>(javaRound(coordinateTransform->dsnToBoard(wireWidth) / 2));
          rules::NetClass* netRule = board.rules->netClasses.find(
              traceHalfwidth, defaultNetRule->getTraceClearanceClass(), defaultNetRule->getViaRule().get());
          if (netRule == nullptr) {
            netRule = board.rules->getNewNetClass();
          }
          netRule->setTraceHalfWidth(traceHalfwidth);
          boardNet->setClass(netRule);
        } else if (const auto* lengthRule = dynamic_cast<const Rule::LengthRule*>(currentObject.get())) {
          double max = lengthRule->maxLength > 0 ? coordinateTransform->dsnToBoard(lengthRule->maxLength) : 0.0;
          double min = lengthRule->minLength > 0 ? coordinateTransform->dsnToBoard(lengthRule->minLength) : 0.0;
          if (max > 0 || min > 0) {
            boardNet->setLengthConstraint(rules::NetLengthConstraint{min, max});
          }
        } else if (const auto* meanderRule = dynamic_cast<const Rule::MeanderRule*>(currentObject.get())) {
          rules::NetMeanderConstraint existing = boardNet->getMeanderConstraint();
          boardNet->setMeanderConstraint(meanderRule->applyTo(&existing, coordinateTransform));
        } else {
          logger::warn("Network.read_net_scope: Rule not yet implemented" + at(scanner));
        }
      }
    }
    ++subnetNumber;
  }
  return true;
}

}  // namespace

rules::ViaInfoPtr Network::readViaInfo(IJFlexScanner& scanner, BasicBoard& board) {
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Network.read_via_info: string expected" + at(scanner));
    return nullptr;
  }
  const std::string name = nextToken.string();
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Network.read_via_info: string expected" + at(scanner));
    return nullptr;
  }
  const std::string padstackName = nextToken.string();
  scanner.setScopeIdentifier(padstackName);
  library::Padstack* viaPadstack = board.library->getViaPadstack(padstackName);
  if (viaPadstack == nullptr) {
    viaPadstack = board.library->getViaPadstack(removeNumberSuffixes(padstackName));
  }
  if (viaPadstack == nullptr) {
    viaPadstack = board.library->padstacks->get(padstackName);
    if (viaPadstack == nullptr) {
      viaPadstack = board.library->padstacks->get(removeNumberSuffixes(padstackName));
    }
    if (viaPadstack == nullptr) {
      logger::warn("Network.read_via_info: padstack not found" + at(scanner));
      return nullptr;
    }
    board.library->addViaPadstack(viaPadstack);
  }
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Network.read_via_info: string expected" + at(scanner));
    return nullptr;
  }
  int clearanceClass = board.rules->clearanceMatrix.getNo(nextToken.string());
  if (clearanceClass < 0) {
    clearanceClass = rules::BoardRules::defaultClearanceClass();
  }
  bool attachAllowed = false;
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    if (!nextToken.is(Keyword::ATTACH)) {
      logger::warn("Network.read_via_info: Keyword.ATTACH expected" + at(scanner));
      return nullptr;
    }
    attachAllowed = true;
    nextToken = scanner.nextToken();
    if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
      logger::warn("Network.read_via_info: closing bracket expected" + at(scanner));
      return nullptr;
    }
  }
  return std::make_shared<rules::ViaInfo>(name, viaPadstack, clearanceClass, attachAllowed, board.rules.get());
}

std::optional<std::list<std::string>> Network::readViaRule(IJFlexScanner& scanner) {
  std::list<std::string> result;
  for (;;) {
    scanner.yybegin(SpecctraDsnStreamReader::NAME);
    Token nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (!nextToken.isString()) {
      logger::warn("Network.read_via_rule: string expected" + at(scanner));
      return std::nullopt;
    }
    result.push_back(nextToken.string());
  }
  return result;
}

bool Network::addViaRule(const std::list<std::string>& nameList, BasicBoard& board) {
  auto it = nameList.begin();
  const std::string ruleName = *it++;
  rules::ViaRulePtr existingRule = board.rules->getViaRule(ruleName);
  auto currentRule = std::make_shared<rules::ViaRule>(ruleName);
  bool ruleOk = true;
  for (; it != nameList.end(); ++it) {
    rules::ViaInfoPtr currentVia = board.rules->viaInfos.get(*it);
    if (currentVia != nullptr) {
      currentRule->appendVia(currentVia);
    } else {
      logger::warn("Network.insert_via_rules: viaInfo not found");
      ruleOk = false;
    }
  }
  if (ruleOk) {
    if (existingRule != nullptr) {
      auto& viaRules = board.rules->viaRules;
      auto found = std::find(viaRules.begin(), viaRules.end(), existingRule);
      if (found != viaRules.end()) viaRules.erase(found);
    }
    board.rules->viaRules.push_back(currentRule);
  }
  return ruleOk;
}

void Network::insertNetClass(const NetClass& netClass, const LayerStructure& layerStructure, BasicBoard& board,
                             const CoordinateTransform& coordinateTransform, bool viaAtSmdAllowed) {
  rules::NetClass* boardNetClass = KiCadNetClassNames::isKiCadDefaultNetClassName(netClass.name)
                                       ? board.rules->getDefaultNetClass()
                                       : board.rules->appendNetClass(netClass.name);
  if (netClass.traceClearanceClass) {
    int traceClearanceClass = board.rules->clearanceMatrix.getNo(*netClass.traceClearanceClass);
    if (traceClearanceClass >= 0) {
      boardNetClass->setTraceClearanceClass(traceClearanceClass);
    } else {
      logger::warn("Network.insert_net_class: clearance class not found at '" + boardNetClass->getName() + "'");
    }
  }
  if (netClass.viaRule) {
    rules::ViaRulePtr viaRule = board.rules->getViaRule(*netClass.viaRule);
    if (viaRule != nullptr) {
      boardNetClass->setViaRule(viaRule);
    } else {
      logger::warn("Network.insert_net_class: via rule not found at '" + boardNetClass->getName() + "'");
    }
  }
  if (netClass.maxTraceLength > 0) {
    boardNetClass->setMaximumTraceLength(coordinateTransform.dsnToBoard(netClass.maxTraceLength));
  }
  if (netClass.minTraceLength > 0) {
    boardNetClass->setMinimumTraceLength(coordinateTransform.dsnToBoard(netClass.minTraceLength));
  }
  for (const std::string& currentNetName : netClass.netList) {
    for (rules::Net* currentNet : board.rules->nets.get(currentNetName)) {
      currentNet->setClass(boardNetClass);
    }
  }
  bool clearanceRuleFound = false;
  for (const RulePtr& currentRule : netClass.rules) {
    if (const auto* rule1 = dynamic_cast<const Rule::WidthRule*>(currentRule.get())) {
      int traceHalfwidth = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(rule1->value / 2)));
      boardNetClass->setTraceHalfWidth(traceHalfwidth);
    } else if (const auto* rule = dynamic_cast<const Rule::ClearanceRule*>(currentRule.get())) {
      addClearanceRule(*board.rules, boardNetClass, *rule, -1, coordinateTransform);
      clearanceRuleFound = true;
    } else if (const auto* lengthRule = dynamic_cast<const Rule::LengthRule*>(currentRule.get())) {
      if (lengthRule->maxLength > 0) {
        boardNetClass->setMaximumTraceLength(coordinateTransform.dsnToBoard(lengthRule->maxLength));
      }
      if (lengthRule->minLength > 0) {
        boardNetClass->setMinimumTraceLength(coordinateTransform.dsnToBoard(lengthRule->minLength));
      }
    } else if (const auto* meanderRule = dynamic_cast<const Rule::MeanderRule*>(currentRule.get())) {
      boardNetClass->setMeanderConstraint(
          meanderRule->applyTo(&boardNetClass->getMeanderConstraint(), &coordinateTransform));
    } else {
      logger::warn("Network.insert_net_class: rule type not yet implemented at '" + boardNetClass->getName() + "'");
    }
  }
  for (const Rule::LayerRule& currentLayerRule : netClass.layerRules) {
    for (const std::string& currentLayerName : currentLayerRule.layerNames) {
      int layerIndex = board.layerStructure->getNo(currentLayerName);
      if (layerIndex < 0) {
        logger::warn("Network.insert_net_class: layer not found at '" + boardNetClass->getName() + "'");
        continue;
      }
      for (const RulePtr& currentRule : currentLayerRule.rules) {
        if (const auto* rule1 = dynamic_cast<const Rule::WidthRule*>(currentRule.get())) {
          int traceHalfwidth = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(rule1->value / 2)));
          boardNetClass->setTraceHalfWidth(layerIndex, traceHalfwidth);
        } else if (const auto* rule = dynamic_cast<const Rule::ClearanceRule*>(currentRule.get())) {
          addClearanceRule(*board.rules, boardNetClass, *rule, layerIndex, coordinateTransform);
          clearanceRuleFound = true;
        } else {
          logger::warn("Network.insert_net_class: layer rule type not yet implemented at '" +
                       boardNetClass->getName() + "'");
        }
      }
    }
  }
  boardNetClass->setPullTight(netClass.pullTight);
  boardNetClass->setShoveFixed(netClass.shoveFixed);
  if (netClass.circuit && netClass.circuit->hasMeanderConstraint()) {
    boardNetClass->setMeanderConstraint(
        netClass.circuit->toMeanderConstraint(rules::MeanderPatternType::SINGLE_TRACK, &coordinateTransform));
  }
  bool viaInfosCreated = false;
  if (clearanceRuleFound && boardNetClass != board.rules->getDefaultNetClass()) {
    createDefaultViaInfos(board, boardNetClass, viaAtSmdAllowed);
    viaInfosCreated = true;
  }
  if (!netClass.useVia.empty()) {
    createViaRule(netClass.useVia, boardNetClass, board);
  } else if (viaInfosCreated) {
    board.rules->createDefaultViaRule(boardNetClass, boardNetClass->getName());
  }
  if (!netClass.useLayer.empty()) {
    createActiveTraceLayers(netClass.useLayer, layerStructure, boardNetClass);
  }
}

bool Network::readScope(ReadScopeParameter& scopeParameter) const {
  RoutingBoard* board = scopeParameter.boardHandling.getRoutingBoard();
  if (board == nullptr) throwJavaNullPointer("Network.read_scope: board");
  if (scopeParameter.layerStructure == nullptr) throwJavaNullPointer("Network.read_scope: layer structure");
  const CoordinateTransform* coordinateTransform =
      scopeParameter.coordinateTransform ? &*scopeParameter.coordinateTransform : nullptr;
  std::list<NetClass> classes;
  std::list<NetClass::ClassClass> classClassList;
  std::list<rules::ViaInfoPtr> viaInfos;
  std::list<std::list<std::string>> viaRules;
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Network.read_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(Keyword::NET)) {
        readNetScope(scopeParameter.scanner, scopeParameter.netlist, *board, coordinateTransform,
                     *scopeParameter.layerStructure);
      } else if (nextToken.is(Keyword::VIA)) {
        rules::ViaInfoPtr currentViaInfo = readViaInfo(scopeParameter.scanner, *board);
        if (currentViaInfo == nullptr) {
          return false;
        }
        viaInfos.push_back(currentViaInfo);
      } else if (nextToken.is(Keyword::VIA_RULE)) {
        std::optional<std::list<std::string>> currentViaRule = readViaRule(scopeParameter.scanner);
        if (!currentViaRule) {
          return false;
        }
        viaRules.push_back(std::move(*currentViaRule));
      } else if (nextToken.is(Keyword::CLASS)) {
        std::optional<NetClass> currentClass = NetClass::readScope(scopeParameter.scanner);
        if (!currentClass) {
          return false;
        }
        classes.push_back(std::move(*currentClass));
      } else if (nextToken.is(Keyword::CLASS_CLASS)) {
        std::optional<NetClass::ClassClass> currentClassClass = NetClass::readClassClassScope(scopeParameter.scanner);
        if (!currentClassClass) {
          return false;
        }
        classClassList.push_back(std::move(*currentClassClass));
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
  }
  for (const NetClass& n : classes) {
    if (scopeParameter.viaPadstackNames) {
      scopeParameter.viaPadstackNames->insert(scopeParameter.viaPadstackNames->end(), n.useVia.begin(),
                                              n.useVia.end());
    } else {
      scopeParameter.viaPadstackNames.emplace(n.useVia.begin(), n.useVia.end());
    }
  }
  if (scopeParameter.viaPadstackNames) {
    std::vector<library::Padstack*> viaPadstacks;
    for (const std::string& currentPadstackName : *scopeParameter.viaPadstackNames) {
      library::Padstack* currentPadstack = board->library->padstacks->get(currentPadstackName);
      if (currentPadstack == nullptr) {
        currentPadstack = board->library->padstacks->get(removeNumberSuffixes(currentPadstackName));
      }
      if (currentPadstack != nullptr) {
        viaPadstacks.push_back(currentPadstack);
      } else {
        logger::warn("Library.read_scope: via padstack with name '" + currentPadstackName + " not found" +
                     at(scopeParameter.scanner));
      }
    }
    board->library->setViaPadstacks(std::move(viaPadstacks));
  }
  insertViaInfos(viaInfos, *board, scopeParameter.viaAtSmdAllowed);
  insertViaRules(viaRules, *board);
  if (!classes.empty() && coordinateTransform == nullptr) {
    throwJavaNullPointer("Network.insert_net_classes: coordinate transform");
  }
  for (const NetClass& currentClass : classes) {
    insertNetClass(currentClass, *scopeParameter.layerStructure, *board, *coordinateTransform,
                   scopeParameter.viaAtSmdAllowed);
  }
  insertClassPairs(classClassList, scopeParameter);
  insertComponents(scopeParameter);
  insertLogicalParts(scopeParameter);
  if (auto* outline = board->getOutline()) {
    outline->updateSlicesToTraceWidths();
  }
  return true;
}

}  // namespace freerouting::io::specctra::parser
