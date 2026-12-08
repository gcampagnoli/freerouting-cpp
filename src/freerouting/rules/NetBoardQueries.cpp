// Port of the board queries of app.freerouting.rules.Net (getTerminalItems, getPins, getItems,
// getTraceLength, getViaCount). They live in their own file because they need the board package.

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/rules/Net.hpp"

namespace freerouting::rules {

using board::model::items::Item;
using board::model::items::Pin;

std::vector<Item*> Net::getTerminalItems() const {
  std::vector<Item*> result;
  for (Item* currentItem : netList->getBoard()->getItems()) {
    if (currentItem->isConnectableType() && currentItem->containsNet(netNumber) &&
        !currentItem->isRoutable()) {
      result.push_back(currentItem);
    }
  }
  return result;
}

std::vector<Pin*> Net::getPins() const {
  std::vector<Pin*> result;
  for (Item* currentItem : netList->getBoard()->getItems()) {
    auto* pin = dynamic_cast<Pin*>(currentItem);
    if (pin != nullptr && currentItem->containsNet(netNumber)) result.push_back(pin);
  }
  return result;
}

std::vector<Item*> Net::getItems() const {
  std::vector<Item*> result;
  for (Item* currentItem : netList->getBoard()->getItems()) {
    if (currentItem->containsNet(netNumber)) result.push_back(currentItem);
  }
  return result;
}

double Net::getTraceLength() const {
  double cumulativeTraceLength = 0;
  for (Item* currentItem : netList->getBoard()->getConnectableItems(netNumber)) {
    if (auto* trace = dynamic_cast<board::model::items::Trace*>(currentItem)) {
      cumulativeTraceLength += trace->getLength();
    }
  }
  return cumulativeTraceLength;
}

int Net::getViaCount() const {
  int result = 0;
  for (Item* currentItem : netList->getBoard()->getConnectableItems(netNumber)) {
    if (dynamic_cast<board::model::items::Via*>(currentItem) != nullptr) ++result;
  }
  return result;
}

}  // namespace freerouting::rules
