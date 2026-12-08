// Port of app.freerouting.drc.DesignRulesChecker (see the header for the ported part).

#include "freerouting/drc/DesignRulesChecker.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <string>
#include <unordered_set>

namespace freerouting::drc {

using board::model::items::Item;

std::vector<ClearanceViolation> DesignRulesChecker::getAllClearanceViolations() {
  std::vector<ClearanceViolation> allViolations;
  std::unordered_set<std::string> seenViolations;
  for (Item* item : board_.getItems()) {
    if (item == nullptr) {
      continue;
    }
    for (ClearanceViolation& violation : item->clearanceViolations()) {
      int id1 = violation.firstItem->getId();
      int id2 = violation.secondItem->getId();
      std::string key = (id1 < id2 ? std::to_string(id1) + "-" + std::to_string(id2)
                                   : std::to_string(id2) + "-" + std::to_string(id1)) +
                        "-" + std::to_string(violation.layer) + (violation.holeToHole ? "-h" : "");
      if (seenViolations.insert(key).second) {
        allViolations.push_back(std::move(violation));
      }
    }
  }
  return allViolations;
}

void DesignRulesChecker::calculateAllIncompletes() {
  int maxNetNo = board_.rules->nets.maxNetNumber();
  std::vector<std::vector<Item*>> netItemLists(static_cast<size_t>(std::max(maxNetNo, 0)));
  for (Item* currentItem : board_.getItems()) {
    if (currentItem->isConnectableType()) {
      for (int i = 0; i < currentItem->netCount(); i++) {
        netItemLists.at(static_cast<size_t>(currentItem->getNetNumber(i) - 1)).push_back(currentItem);
      }
    }
  }
  maxConnections = 0;
  for (const auto& list : netItemLists) {
    if (list.empty()) {
      continue;
    }
    long long endpointCount = std::count_if(list.begin(), list.end(), [](Item* item) {
      return dynamic_cast<board::model::items::Pin*>(item) != nullptr ||
             dynamic_cast<board::model::items::ConductionArea*>(item) != nullptr;
    });
    maxConnections += static_cast<int>(std::max<long long>(0, endpointCount - 1));
  }
  netIncompletes_.clear();
  for (size_t i = 0; i < netItemLists.size(); i++) {
    netIncompletes_.push_back(std::make_unique<NetIncompletes>(static_cast<int>(i) + 1, netItemLists[i], board_));
  }
  calculated_ = true;
}

void DesignRulesChecker::recalculateNetIncompletes(int netNumber) {
  if (!calculated_) {
    calculateAllIncompletes();
    return;
  }
  if (netNumber >= 1 && netNumber <= static_cast<int>(netIncompletes_.size())) {
    std::vector<Item*> itemList = board_.getConnectableItems(netNumber);
    netIncompletes_[static_cast<size_t>(netNumber - 1)] = std::make_unique<NetIncompletes>(netNumber, itemList, board_);
  }
}

void DesignRulesChecker::recalculateNetIncompletes(int netNumber, const std::vector<Item*>& itemList) {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  if (netNumber >= 1 && netNumber <= static_cast<int>(netIncompletes_.size())) {
    netIncompletes_[static_cast<size_t>(netNumber - 1)] = std::make_unique<NetIncompletes>(netNumber, itemList, board_);
  }
}

int DesignRulesChecker::getIncompleteCount() {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  int result = 0;
  for (const auto& incompletes : netIncompletes_) {
    result += incompletes->count();
  }
  return result;
}

std::set<int> DesignRulesChecker::incompleteNetNumbers() {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  std::set<int> result;
  for (size_t i = 0; i < netIncompletes_.size(); i++) {
    if (netIncompletes_[i]->count() > 0) {
      result.insert(static_cast<int>(i) + 1);
    }
  }
  return result;
}

int DesignRulesChecker::getIncompleteCount(int netNumber) {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  if (netNumber <= 0 || netNumber > static_cast<int>(netIncompletes_.size())) {
    return 0;
  }
  return netIncompletes_[static_cast<size_t>(netNumber - 1)]->count();
}

int DesignRulesChecker::getLengthViolationCount() {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  int result = 0;
  for (const auto& incompletes : netIncompletes_) {
    if (incompletes->getLengthViolation() != 0) {
      ++result;
    }
  }
  return result;
}

double DesignRulesChecker::getLengthViolation(int netNumber) {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  if (netNumber <= 0 || netNumber > static_cast<int>(netIncompletes_.size())) {
    return 0;
  }
  return netIncompletes_[static_cast<size_t>(netNumber - 1)]->getLengthViolation();
}

bool DesignRulesChecker::recalculateLengthViolations() {
  if (!calculated_) {
    calculateAllIncompletes();
    return true;
  }
  bool result = false;
  for (const auto& incompletes : netIncompletes_) {
    if (incompletes->calcLengthViolation()) {
      result = true;
    }
  }
  return result;
}

std::vector<AirLine> DesignRulesChecker::getAllAirlines() {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  std::vector<AirLine> result;
  for (const auto& incompletes : netIncompletes_) {
    const auto& currentList = incompletes->getIncompletes();
    result.insert(result.end(), currentList.begin(), currentList.end());
  }
  return result;
}

NetIncompletes* DesignRulesChecker::getNetIncompletes(int netNumber) {
  if (!calculated_) {
    calculateAllIncompletes();
  }
  if (netNumber <= 0 || netNumber > static_cast<int>(netIncompletes_.size())) {
    return nullptr;
  }
  return netIncompletes_[static_cast<size_t>(netNumber - 1)].get();
}

}  // namespace freerouting::drc
