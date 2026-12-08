#include "freerouting/autoroute/DesignBlocks.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>
#include <set>

namespace freerouting::autoroute {

using board::model::items::ConductionArea;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;

bool DesignBlocks::isBlocked(Pin& pin) {
  if (isRuleBlocked(pin)) return true;
  auto blockers = blockingItems(pin);
  return blockers && !blockers->empty();
}

bool DesignBlocks::isRuleBlocked(const Pin& pin) {
  return pin.board != nullptr && pin.board->ruleBlockedPins && pin.board->ruleBlockedPins->count(pin.getId()) > 0;
}

std::optional<std::vector<Item*>> DesignBlocks::blockingItems(Pin& pin) {
  std::set<int> pinLayers;
  for (int i = 0; i < pin.tileShapeCount(); i++) {
    pinLayers.insert(pin.shapeLayer(i));
  }
  if (pinLayers.empty()) {
    return std::nullopt;
  }
  std::set<int> blockedLayers;
  std::vector<Item*> blockers;
  for (const drc::ClearanceViolation& v : pin.clearanceViolations()) {
    Item* other = v.firstItem == &pin ? v.secondItem : v.firstItem;
    if (v.actualClearance > 0 || other->isRoutable() || !isCopper(*other) || other->sharesNet(pin) ||
        !coversCentre(pin, *other, v.layer, v.expectedClearance)) {
      continue;
    }
    blockedLayers.insert(v.layer);
    if (std::find(blockers.begin(), blockers.end(), other) == blockers.end()) {
      blockers.push_back(other);
    }
  }
  bool containsAll = std::includes(blockedLayers.begin(), blockedLayers.end(), pinLayers.begin(), pinLayers.end());
  return containsAll ? std::optional<std::vector<Item*>>(blockers) : std::nullopt;
}

bool DesignBlocks::isBlockedSet(const ItemSet& connectedSet) {
  if (connectedSet.empty()) {
    return false;
  }
  for (Item* item : connectedSet) {
    auto* pin = dynamic_cast<Pin*>(item);
    if (pin == nullptr || !isBlocked(*pin)) {
      return false;
    }
  }
  return true;
}

bool DesignBlocks::connectionsBlocked(board::facade::BasicBoard& board, Item& item, int netNumber) {
  ItemSet ownSet = item.getConnectedSet(netNumber);
  if (isBlockedSet(ownSet)) {
    return true;
  }
  ItemSet seen(ownSet);
  bool sawOtherSet = false;
  for (Item* netItem : board.getConnectableItems(netNumber)) {
    if (seen.count(netItem) > 0) {
      continue;
    }
    ItemSet otherSet = netItem->getConnectedSet(netNumber);
    seen.insert(otherSet.begin(), otherSet.end());
    if (!isBlockedSet(otherSet)) {
      return false;
    }
    sawOtherSet = true;
  }
  return sawOtherSet;
}

std::vector<drc::AirLine> DesignBlocks::blockedAirlines(const std::vector<drc::AirLine>& airlines) {
  std::vector<drc::AirLine> result;
  for (const drc::AirLine& a : airlines) {
    if (a.net != nullptr && (endBlocked(a.fromItem, a.net->netNumber) || endBlocked(a.toItem, a.net->netNumber))) {
      result.push_back(a);
    }
  }
  return result;
}

bool DesignBlocks::endBlocked(Item* item, int netNumber) {
  auto* pin = dynamic_cast<Pin*>(item);
  return pin != nullptr && isBlocked(*pin) && isBlockedSet(item->getConnectedSet(netNumber));
}

bool DesignBlocks::coversCentre(Pin& pin, Item& other, int layer, double clearance) {
  geometry::planar::FloatPoint centre = pin.getCenter()->toFloat();
  int halfWidth = 0;
  if (pin.netCount() > 0 && pin.board != nullptr && pin.board->rules->nets.get(pin.getNetNumber(0)) != nullptr) {
    rules::Net* net = pin.board->rules->nets.get(pin.getNetNumber(0));
    halfWidth = net->getNetClass()->getTraceHalfWidth(layer);
  }
  for (int i = 0; i < other.tileShapeCount(); i++) {
    if (other.shapeLayer(i) == layer && other.getTileShape(i) != nullptr) {
      geometry::planar::TileShapePtr shape = other.getTileShape(i);
      if (shape->distance(centre) < clearance + halfWidth) {
        return true;
      }
    }
  }
  return false;
}

bool DesignBlocks::isCopper(const Item& item) {
  return dynamic_cast<const Pin*>(&item) != nullptr || dynamic_cast<const Trace*>(&item) != nullptr ||
         dynamic_cast<const Via*>(&item) != nullptr || dynamic_cast<const ConductionArea*>(&item) != nullptr;
}

}  // namespace freerouting::autoroute
