// Port of app.freerouting.drc.NetRoutingLedger

#include "freerouting/drc/NetRoutingLedger.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/drc/NetIncompletes.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::drc {

using board::model::items::ConductionArea;
using board::model::items::Item;
using board::model::items::Pin;
using Lock = std::lock_guard<std::recursive_mutex>;

void NetRoutingLedger::invalidate() {
  Lock lock(mutex_);
  built_ = false;
  conductionAreas_.clear();
  dirtyNets_.clear();
  itemNets_.clear();
  itemsByNet_.clear();
  incompleteByNet_.clear();
  incompleteTotal_ = 0;
  maximumConnections_ = 0;
}

void NetRoutingLedger::noteInserted(Item& item) {
  Lock lock(mutex_);
  if (!built_ || !item.isConnectableType()) return;
  itemNets_[&item] = item.netNumbers;
  addItem(item);
}

void NetRoutingLedger::noteRemoved(Item& item) {
  Lock lock(mutex_);
  if (!built_ || !item.isConnectableType()) return;
  removeItem(item);
}

int NetRoutingLedger::incompleteCount() {
  Lock lock(mutex_);
  ensureBuilt();
  flushDirty();
  return incompleteTotal_;
}

int NetRoutingLedger::maximumConnections() {
  Lock lock(mutex_);
  ensureBuilt();
  return maximumConnections_;
}

int NetRoutingLedger::incompleteCount(int netNumber) {
  Lock lock(mutex_);
  ensureBuilt();
  flushDirty();
  return netNumber >= 1 && netNumber < static_cast<int>(incompleteByNet_.size())
             ? incompleteByNet_[static_cast<size_t>(netNumber)]
             : 0;
}

std::optional<NetRoutingLedger::Counts> NetRoutingLedger::counts() {
  Lock lock(mutex_);
  if (!built_) return std::nullopt;
  flushDirty();
  return Counts{incompleteByNet_, incompleteTotal_, maximumConnections_};
}

void NetRoutingLedger::seed(const std::optional<Counts>& counts) {
  Lock lock(mutex_);
  if (!counts ||
      static_cast<int>(counts->incompleteByNet.size()) != board_->rules->nets.maxNetNumber() + 1) {
    return;
  }
  buildItemLists();
  incompleteByNet_ = counts->incompleteByNet;
  incompleteTotal_ = counts->incompleteTotal;
  maximumConnections_ = counts->maximumConnections;
  built_ = true;
}

std::set<int> NetRoutingLedger::incompleteNetNumbers() {
  Lock lock(mutex_);
  ensureBuilt();
  flushDirty();
  std::set<int> result;
  for (size_t netNumber = 1; netNumber < incompleteByNet_.size(); netNumber++) {
    if (incompleteByNet_[netNumber] > 0) result.insert(static_cast<int>(netNumber));
  }
  return result;
}

void NetRoutingLedger::ensureBuilt() {
  if (built_) return;
  int maxNet = buildItemLists();
  incompleteByNet_.assign(static_cast<size_t>(maxNet + 1), 0);
  maximumConnections_ = countMaximumConnections();
  incompleteTotal_ = 0;
  for (int netNumber = 1; netNumber <= maxNet; netNumber++) {
    int count = countNet(netNumber);
    incompleteByNet_[static_cast<size_t>(netNumber)] = count;
    incompleteTotal_ += count;
  }
  dirtyNets_.clear();
  built_ = true;
}

int NetRoutingLedger::buildItemLists() {
  int maxNet = board_->rules->nets.maxNetNumber();
  itemsByNet_.assign(static_cast<size_t>(maxNet + 1), {});
  dirtyNets_.clear();
  itemNets_.clear();
  conductionAreas_.clear();
  for (Item* item : board_->getItems()) {
    if (item->isConnectableType()) {
      addItemToLists(*item);
      itemNets_[item] = item->netNumbers;
    }
    if (auto* ca = dynamic_cast<ConductionArea*>(item)) conductionAreas_.push_back(ca);
  }
  return maxNet;
}

void NetRoutingLedger::flushDirty() {
  if (dirtyNets_.empty()) return;
  std::vector<int> nets(dirtyNets_.begin(), dirtyNets_.end());
  for (int netNumber : nets) {
    int count = countNet(netNumber);
    incompleteTotal_ += count - incompleteByNet_[static_cast<size_t>(netNumber)];
    incompleteByNet_[static_cast<size_t>(netNumber)] = count;
  }
  dirtyNets_.clear();
  maximumConnections_ = countMaximumConnections();
}

int NetRoutingLedger::countNet(int netNumber) {
  if (netNumber < 1 || netNumber >= static_cast<int>(itemsByNet_.size())) return 0;
  std::vector<Item*> items = itemsByNet_[static_cast<size_t>(netNumber)];
  return NetIncompletes(netNumber, items, *board_).count();
}

int NetRoutingLedger::countMaximumConnections() {
  int maximum = 0;
  for (size_t netNumber = 1; netNumber < itemsByNet_.size(); netNumber++) {
    long long endpoints = 0;
    for (Item* item : itemsByNet_[netNumber]) {
      if (dynamic_cast<Pin*>(item) != nullptr || dynamic_cast<ConductionArea*>(item) != nullptr) {
        endpoints++;
      }
    }
    maximum += static_cast<int>(std::max(0LL, endpoints - 1));
  }
  return maximum;
}

void NetRoutingLedger::addItem(Item& item) {
  addItemToLists(item);
  if (auto* ca = dynamic_cast<ConductionArea*>(&item)) {
    if (std::find(conductionAreas_.begin(), conductionAreas_.end(), ca) == conductionAreas_.end()) {
      conductionAreas_.push_back(ca);
    }
  }
  markNets(item);
}

void NetRoutingLedger::removeItem(Item& item) {
  auto eraseFrom = [&item](std::vector<Item*>& list) {
    auto it = std::find(list.begin(), list.end(), &item);
    if (it != list.end()) list.erase(it);
  };
  auto registered = itemNets_.find(&item);
  if (registered != itemNets_.end()) {
    for (int netNumber : registered->second) {
      if (netNumber >= 1 && netNumber < static_cast<int>(itemsByNet_.size())) {
        eraseFrom(itemsByNet_[static_cast<size_t>(netNumber)]);
        dirtyNets_.insert(netNumber);
      }
    }
    itemNets_.erase(registered);
  }
  for (int i = 0; i < item.netCount(); i++) {
    int netNumber = item.getNetNumber(i);
    if (netNumber >= 1 && netNumber < static_cast<int>(itemsByNet_.size())) {
      eraseFrom(itemsByNet_[static_cast<size_t>(netNumber)]);
    }
  }
  if (auto* ca = dynamic_cast<ConductionArea*>(&item)) {
    auto it = std::find(conductionAreas_.begin(), conductionAreas_.end(), ca);
    if (it != conductionAreas_.end()) conductionAreas_.erase(it);
  }
  markNets(item);
}

void NetRoutingLedger::addItemToLists(Item& item) {
  for (int i = 0; i < item.netCount(); i++) {
    int netNumber = item.getNetNumber(i);
    if (netNumber >= 1 && netNumber < static_cast<int>(itemsByNet_.size())) {
      auto& list = itemsByNet_[static_cast<size_t>(netNumber)];
      if (std::find(list.begin(), list.end(), &item) == list.end()) list.push_back(&item);
    }
  }
}

void NetRoutingLedger::markNets(Item& item) {
  for (int i = 0; i < item.netCount(); i++) {
    int netNumber = item.getNetNumber(i);
    if (netNumber >= 1 && netNumber < static_cast<int>(itemsByNet_.size())) {
      dirtyNets_.insert(netNumber);
    }
  }
  geometry::planar::IntBoxPtr itemBox = item.boundingBox();
  for (ConductionArea* ca : conductionAreas_) {
    if (ca->getLayer() < item.firstLayer() || ca->getLayer() > item.lastLayer()) continue;
    geometry::planar::IntBoxPtr caBox = ca->boundingBox();
    double maxClearance = 0.0;
    if (board_ != nullptr && board_->rules) {
      maxClearance = board_->rules->clearanceMatrix.maxValue(ca->clearanceClassIndex(), ca->getLayer());
    }
    if (maxClearance <= 0.0) maxClearance = 1000.0;
    int cl = static_cast<int>(std::ceil(maxClearance));
    geometry::planar::IntBox inflatedItemBox(itemBox->ll->x - cl, itemBox->ll->y - cl,
                                             itemBox->ur->x + cl, itemBox->ur->y + cl);
    if (caBox->intersects(inflatedItemBox)) {
      for (int i = 0; i < ca->netCount(); i++) {
        int netNumber = ca->getNetNumber(i);
        if (netNumber >= 1 && netNumber < static_cast<int>(itemsByNet_.size())) {
          dirtyNets_.insert(netNumber);
        }
      }
    }
  }
}

}  // namespace freerouting::drc
