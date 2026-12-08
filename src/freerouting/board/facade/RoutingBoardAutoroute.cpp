// Port of the autoroute members of app.freerouting.board.facade.RoutingBoard (initAutoroute,
// finishAutoroute, clearTransientAutorouteState, autoroute, fanout, fanoutFallbackViaRule and
// the additionalUpdateAfterChange override).

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/FailureReason.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/DefaultItemClearanceClasses.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/ViaInfo.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>

namespace freerouting::board::facade {

using autoroute::AutorouteAttemptResult;
using autoroute::AutorouteAttemptState;
using autoroute::FailureReason;
using autoroute::maze::AutorouteControl;
using autoroute::maze::AutorouteEngine;
using model::items::ConductionArea;
using model::items::Item;
using model::items::ItemSet;
using model::items::Pin;
using logger = freerouting::logger::FRLogger;

namespace {

int pullTightAccuracy(const settings::RouterSettings& routerSettings) {
  if (!routerSettings.tracePullTightAccuracy) {
    throwJavaNullPointer("RouterSettings.tracePullTightAccuracy");
  }
  return *routerSettings.tracePullTightAccuracy;
}

}  // namespace

RoutingBoard::~RoutingBoard() { autorouteEngine_.reset(); }

void RoutingBoard::additionalUpdateAfterChange(Item& item) {
  if (autorouteEngine_ == nullptr || !autorouteEngine_->maintainDatabase) {
    return;
  }
  searchtree::ShapeSearchTree& tree = autorouteEngine_->autorouteSearchTree;
  int shapeCount = item.treeShapeCount(tree);
  for (int i = 0; i < shapeCount; i++) {
    geometry::planar::TileShapePtr currentShape = item.getTreeShape(tree, i);
    autorouteEngine_->invalidateDrillPages(*currentShape);
    int currentLayer = item.shapeLayer(i);
    searchtree::ObjectSet overlaps = tree.overlappingObjects(currentShape.get(), currentLayer);
    for (searchtree::SearchTreeObject* currentObject : overlaps) {
      if (auto* room = fastCast<autoroute::expansion::CompleteFreeSpaceExpansionRoom>(currentObject)) {
        autorouteEngine_->removeCompleteExpansionRoom(room);
      }
    }
  }
  item.clearAutorouteInfo();
}

AutorouteEngine* RoutingBoard::initAutoroute(int netNumber, int traceClearanceClassIndex,
                                             const datastructures::Stoppable* stoppableThread,
                                             const datastructures::TimeLimit* timeLimit,
                                             bool retainAutorouteDatabase) {
  if (autorouteEngine_ == nullptr || !retainAutorouteDatabase ||
      autorouteEngine_->autorouteSearchTree.compensatedClearanceClassNo != traceClearanceClassIndex) {
    // Java drops the old engine before the new one becomes reachable; destroy it first so its
    // arena root provider and search tree are released before the new engine registers.
    autorouteEngine_.reset();
    autorouteEngine_ = std::make_unique<AutorouteEngine>(this, traceClearanceClassIndex, retainAutorouteDatabase);
  }
  autorouteEngine_->initConnection(netNumber, stoppableThread, timeLimit);
  return autorouteEngine_.get();
}

void RoutingBoard::finishAutoroute() {
  if (autorouteEngine_ != nullptr) {
    autorouteEngine_->clear();
  }
  autorouteEngine_.reset();
}

void RoutingBoard::clearTransientAutorouteState() {
  finishAutoroute();
  clearAllItemTemporaryAutorouteData();
  changedArea.reset();
  shoveFailingObstacle_ = nullptr;
  shoveFailingLayer_ = -1;
}

void RoutingBoard::setMaintainingAutorouteDatabase(bool value) {
  if (!value) {
    autorouteEngine_.reset();
  }
}

AutorouteAttemptResult RoutingBoard::autoroute(Item& item, settings::RouterSettings& routerSettings, int viaCosts,
                                               datastructures::Stoppable* stoppableThread,
                                               const datastructures::TimeLimit* timeLimit) {
  if (!item.isConnectableType() || item.netCount() == 0) {
    return AutorouteAttemptResult(AutorouteAttemptState::NO_CONNECTIONS,
                                  "The item '" + item.toString() + "' is not connectable.");
  }
  if (item.netCount() > 1) {
    logger::warn("RoutingBoard.autoroute: netCount > 1 not yet implemented");
  }
  int routeNetNo = item.getNetNumber(0);
  AutorouteControl ctrlSettings(*this, routeNetNo, &routerSettings, viaCosts, routerSettings.getTraceCosts());
  ctrlSettings.removeUnconnectedVias = false;
  ItemSet routeStartSet = item.getConnectedSet(routeNetNo);
  rules::Net* routeNet = rules->nets.get(routeNetNo);
  ItemSet routeDestSet = item.getUnconnectedSet(routeNetNo);
  if (routeNet != nullptr && routeNet->containsPlane() &&
      ConductionArea::coversAllPlanesOfNet(routeStartSet, routeDestSet, routeNetNo)) {
    return AutorouteAttemptResult(AutorouteAttemptState::CONNECTED_TO_PLANE,
                                  "The item '" + item.toString() + "' is connected to every plane of its net.");
  }
  if (routeDestSet.empty()) {
    return AutorouteAttemptResult(AutorouteAttemptState::ALREADY_CONNECTED,
                                  "The item '" + item.toString() + "' is already connected.");
  }
  ItemSet rippedItemList;
  AutorouteEngine* currentAutorouteEngine =
      initAutoroute(item.getNetNumber(0), ctrlSettings.traceClearanceClassIndex, stoppableThread, timeLimit, false);
  AutorouteAttemptResult result =
      currentAutorouteEngine->autorouteConnection(routeStartSet, routeDestSet, ctrlSettings, rippedItemList, nullptr);
  if (result.state == AutorouteAttemptState::ROUTED) {
    optChangedArea({routeNetNo}, nullptr, pullTightAccuracy(routerSettings), &ctrlSettings.traceCosts,
                   stoppableThread);
  }
  return result;
}

AutorouteAttemptResult RoutingBoard::fanout(Pin& pin, settings::RouterSettings& routerSettings, int ripupCosts,
                                            datastructures::Stoppable* stoppableThread,
                                            const datastructures::TimeLimit* timeLimit) {
  if (pin.firstLayer() != pin.lastLayer() || pin.netCount() != 1) {
    return AutorouteAttemptResult(AutorouteAttemptState::ALREADY_CONNECTED,
                                  "The pin '" + pin.toString() + "' is already connected.");
  }
  if (pin.hasIgnoredNets()) {
    return AutorouteAttemptResult(AutorouteAttemptState::SKIPPED,
                                  "The pin '" + pin.toString() + "' belongs to an ignored net class.");
  }
  int pinNetNo = pin.getNetNumber(0);
  int pinLayer = pin.firstLayer();
  ItemSet pinConnectedSet = pin.getConnectedSet(pinNetNo);
  for (Item* currentItem : pinConnectedSet) {
    if (currentItem->firstLayer() != pinLayer || currentItem->lastLayer() != pinLayer) {
      return AutorouteAttemptResult(AutorouteAttemptState::ALREADY_CONNECTED,
                                    "The pin '" + pin.toString() + "' is already connected.");
    }
  }
  ItemSet unconnectedSet = pin.getUnconnectedSet(pinNetNo);
  if (unconnectedSet.empty()) {
    return AutorouteAttemptResult(AutorouteAttemptState::NO_UNCONNECTED_NETS,
                                  "The pin '" + pin.toString() + "' is already connected.");
  }
  const geometry::planar::FloatPoint pinCenter = pin.getCenter()->toFloat();
  auto distSq = [&pinCenter](Item* item) {
    geometry::planar::IntBoxPtr box = item->boundingBox();
    double cx = (box->ll->x + box->ur->x) / 2.0;
    double cy = (box->ll->y + box->ur->y) / 2.0;
    double dx = cx - pinCenter.x;
    double dy = cy - pinCenter.y;
    return dx * dx + dy * dy;
  };
  // Java List.sort is a stable merge sort; Double.compare orders like < for finite values.
  std::vector<Item*> sortedUnconnectedList(unconnectedSet.begin(), unconnectedSet.end());
  std::stable_sort(sortedUnconnectedList.begin(), sortedUnconnectedList.end(),
                   [&distSq](Item* a, Item* b) { return distSq(a) < distSq(b); });
  rules::Net* pinNet = rules->nets.get(pinNetNo);
  bool planeNet = pinNet != nullptr && pinNet->containsPlane();
  if (planeNet) {
    std::stable_sort(sortedUnconnectedList.begin(), sortedUnconnectedList.end(), [this](Item* a, Item* b) {
      return isPlaneOnPowerLayer(*a) && !isPlaneOnPowerLayer(*b);
    });
  }
  bool routedFirst = pinNet != nullptr && pinNet->isRoutedFirst();
  int fanoutViaCosts = planeNet ? routerSettings.getPlaneViaCosts()
                                : (routedFirst ? routerSettings.getPriorityViaCosts() : routerSettings.getViaCosts());
  AutorouteControl ctrlSettings(*this, pinNetNo, &routerSettings, fanoutViaCosts, routerSettings.getTraceCosts());
  ctrlSettings.isFanout = true;
  if (routerSettings.fanout && routerSettings.fanout->fallbackToBoardVias.value_or(false) &&
      ctrlSettings.viaRule != nullptr) {
    rules::NetClass* pinNetClass = pinNet != nullptr ? pinNet->getNetClass() : nullptr;
    std::optional<int> netViaClearance;
    if (pinNetClass != nullptr) {
      netViaClearance =
          pinNetClass->defaultItemClearanceClasses.get(rules::DefaultItemClearanceClasses::ItemClass::VIA);
    }
    rules::ViaRulePtr boardDefaultViaRule = rules->viaRules.empty() ? nullptr : rules->viaRules.front();
    ctrlSettings.viaRule =
        fanoutFallbackViaRule(*ctrlSettings.viaRule, boardDefaultViaRule.get(), netViaClearance, *rules);
    ctrlSettings.rebuildViaInfo(*this, fanoutViaCosts, pinNetNo);
  }
  model::structure::Component* pinComponent = components.get(pin.getComponentId());
  if (pinComponent != nullptr && pin.name()) {
    ctrlSettings.fanoutStartPinName = pinComponent->name + "-" + *pin.name();
  } else {
    ctrlSettings.fanoutStartPinName = pin.toString();
  }
  ctrlSettings.fanoutStartPinCenter = pin.getCenter();
  ctrlSettings.fanoutStartPinLayer = pin.firstLayer();
  ctrlSettings.removeUnconnectedVias = false;
  if (ripupCosts >= 0) {
    ctrlSettings.ripupAllowed = true;
    ctrlSettings.ripupCosts = ripupCosts;
  }
  ItemSet rippedItemList;
  AutorouteEngine* currentAutorouteEngine =
      initAutoroute(pinNetNo, ctrlSettings.traceClearanceClassIndex, stoppableThread, timeLimit, false);
  std::optional<AutorouteAttemptResult> result;
  if (planeNet && routerSettings.autorouter && routerSettings.autorouter->planeAsPriority.value_or(false)) {
    ItemSet planes;
    for (Item* target : unconnectedSet) {
      if (isPlaneOnPowerLayer(*target)) {
        planes.insert(target);
      }
    }
    if (!planes.empty()) {
      ItemSet obstacles = planeEscapeObstacles(pin, pinNetNo, pinConnectedSet, planes);
      for (Item* obstacle : obstacles) {
        obstacle->setPlaneEscapeObstacle(true);
      }
      try {
        result = currentAutorouteEngine->autorouteConnection(pinConnectedSet, planes, ctrlSettings, rippedItemList,
                                                             nullptr);
      } catch (...) {
        for (Item* obstacle : obstacles) {
          obstacle->setPlaneEscapeObstacle(false);
        }
        throw;
      }
      for (Item* obstacle : obstacles) {
        obstacle->setPlaneEscapeObstacle(false);
      }
      if (result->state == AutorouteAttemptState::ROUTED) {
        optChangedArea({pinNetNo}, nullptr, pullTightAccuracy(routerSettings), &ctrlSettings.traceCosts,
                       stoppableThread);
        return *result;
      }
      if (result->state == AutorouteAttemptState::ALREADY_CONNECTED) {
        return *result;
      }
      result.reset();
      currentAutorouteEngine =
          initAutoroute(pinNetNo, ctrlSettings.traceClearanceClassIndex, stoppableThread, timeLimit, false);
    }
  }
  if (sortedUnconnectedList.size() <= 4) {
    if (!sortedUnconnectedList.empty()) {
      ItemSet closestTarget{sortedUnconnectedList.front()};
      result = currentAutorouteEngine->autorouteConnection(pinConnectedSet, closestTarget, ctrlSettings,
                                                           rippedItemList, nullptr);
      if (result->state != AutorouteAttemptState::ROUTED && result->state != AutorouteAttemptState::ALREADY_CONNECTED &&
          sortedUnconnectedList.size() > 1) {
        result = currentAutorouteEngine->autorouteConnection(pinConnectedSet, unconnectedSet, ctrlSettings,
                                                             rippedItemList, nullptr);
      }
    }
  } else {
    result = currentAutorouteEngine->autorouteConnection(pinConnectedSet, unconnectedSet, ctrlSettings,
                                                         rippedItemList, nullptr);
  }
  if (result && result->state == AutorouteAttemptState::FAILED && routerSettings.fanout &&
      routerSettings.fanout->retryWithoutEscapeWindow.value_or(false)) {
    ctrlSettings.ignoreEscapeWindow = true;
    result = currentAutorouteEngine->autorouteConnection(pinConnectedSet, unconnectedSet, ctrlSettings,
                                                         rippedItemList, nullptr);
  }
  if (!result) {
    result = AutorouteAttemptResult(
        AutorouteAttemptState::FAILED, "No target items to route connection.",
        FailureReason(FailureReason::FailureType::NO_VALID_DESTINATION_ITEMS,
                      "No target items to route connection (net #" + std::to_string(pinNetNo) + ")."));
  }
  if (result->state == AutorouteAttemptState::ROUTED) {
    optChangedArea({pinNetNo}, nullptr, pullTightAccuracy(routerSettings), &ctrlSettings.traceCosts,
                   stoppableThread);
  }
  return *result;
}

rules::ViaRulePtr RoutingBoard::fanoutFallbackViaRule(const rules::ViaRule& netRule, const rules::ViaRule* boardRule,
                                                      std::optional<int> netViaClearance,
                                                      const rules::BoardRules& rules) {
  auto combined = std::make_shared<rules::ViaRule>(netRule.name + "_fallback");
  for (int i = 0; i < netRule.viaCount(); i++) {
    combined->appendVia(netRule.getVia(i));
  }
  if (boardRule == nullptr) {
    return combined;
  }
  for (int i = 0; i < boardRule->viaCount(); i++) {
    const rules::ViaInfoPtr& boardVia = boardRule->getVia(i);
    if (netViaClearance && *netViaClearance != boardVia->getClearanceClassIndex()) {
      bool present = false;
      for (int j = 0; j < combined->viaCount(); j++) {
        const rules::ViaInfoPtr& existing = combined->getVia(j);
        if (existing->getPadstack() == boardVia->getPadstack() &&
            existing->getClearanceClassIndex() == *netViaClearance) {
          present = true;
          break;
        }
      }
      if (!present) {
        combined->appendVia(std::make_shared<rules::ViaInfo>(boardVia->getName(), boardVia->getPadstack(),
                                                             *netViaClearance, boardVia->attachSmdAllowed(), &rules));
      }
    } else if (!combined->contains(boardVia.get())) {
      combined->appendVia(boardVia);
    }
  }
  return combined;
}

}  // namespace freerouting::board::facade
