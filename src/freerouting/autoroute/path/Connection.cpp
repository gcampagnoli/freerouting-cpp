// Port of app.freerouting.autoroute.path.Connection

#include "freerouting/autoroute/path/Connection.hpp"

#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"

#include <climits>

namespace freerouting::autoroute::path {

using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Trace;
namespace planar = geometry::planar;

namespace {
bool isTraceWithInteriorContacts(Item& item) {
  auto* trace = dynamic_cast<Trace*>(&item);
  return trace != nullptr && trace->hasInteriorContacts();
}
}  // namespace

std::shared_ptr<Connection> Connection::get(Item& item) {
  if (!item.isRoutable() || isTraceWithInteriorContacts(item)) {
    return nullptr;
  }
  std::shared_ptr<Connection> precalculatedConnection = item.getAutorouteInfo().getPrecalculatedConnection();
  if (precalculatedConnection != nullptr) {
    return precalculatedConnection;
  }
  ItemSet contacts = item.getNormalContacts();
  ItemSet connectionItems;
  connectionItems.insert(&item);
  planar::PointPtr startPoint;
  int startLayer = 0;
  planar::PointPtr endPoint;
  int endLayer = 0;
  for (Item* contact : contacts) {
    Item* currentItem = contact;
    planar::PointPtr prevContactPoint = item.normalContactPoint(*currentItem);
    if (prevContactPoint == nullptr) {
      continue;
    }
    int prevContactLayer = item.firstCommonLayer(*currentItem);
    bool forkFound = false;
    if (auto* startTrace = dynamic_cast<Trace*>(&item)) {
      ItemSet checkContacts = startTrace->getNormalContacts(prevContactPoint, false);
      if (checkContacts.size() != 1) {
        forkFound = true;
      }
    }
    // Brent's cycle detection (Java fork): stops on ring connections.
    Item* ringItem = currentItem;
    planar::PointPtr ringPoint = prevContactPoint;
    int ringLayer = prevContactLayer;
    long long ringSteps = 0;
    long long ringMark = 1;
    for (;;) {
      if (++ringSteps > 1 && currentItem == ringItem && prevContactLayer == ringLayer &&
          prevContactPoint->equals(*ringPoint)) {
        break;
      }
      if (ringSteps == ringMark) {
        ringItem = currentItem;
        ringPoint = prevContactPoint;
        ringLayer = prevContactLayer;
        ringMark *= 2;
      }
      if (!currentItem->isRoutable() || forkFound || isTraceWithInteriorContacts(*currentItem)) {
        if (startPoint == nullptr) {
          startPoint = prevContactPoint;
          startLayer = prevContactLayer;
        } else if (!prevContactPoint->equals(*startPoint)) {
          endPoint = prevContactPoint;
          endLayer = prevContactLayer;
        }
        break;
      }
      connectionItems.insert(currentItem);
      ItemSet currentItemContacts = currentItem->getNormalContacts();
      planar::PointPtr nextContactPoint;
      int nextContactLayer = -1;
      Item* nextContact = nullptr;
      for (Item* tmpContact : currentItemContacts) {
        int tmpContactLayer = currentItem->firstCommonLayer(*tmpContact);
        if (tmpContactLayer >= 0) {
          planar::PointPtr tmpContactPoint = currentItem->normalContactPoint(*tmpContact);
          if (tmpContactPoint == nullptr) {
            forkFound = true;
            break;
          }
          if (prevContactLayer != tmpContactLayer || !prevContactPoint->equals(*tmpContactPoint)) {
            nextContactPoint = tmpContactPoint;
            nextContactLayer = tmpContactLayer;
            if (nextContact != nullptr) {
              forkFound = true;
              break;
            }
            nextContact = tmpContact;
          }
        }
      }
      if (nextContact == nullptr) {
        break;
      }
      currentItem = nextContact;
      prevContactPoint = nextContactPoint;
      prevContactLayer = nextContactLayer;
    }
  }
  auto result = std::make_shared<Connection>(startPoint, startLayer, endPoint, endLayer, connectionItems);
  for (Item* currentItem : result->itemList) {
    currentItem->getAutorouteInfo().setPrecalculatedConnection(result);
  }
  return result;
}

double Connection::traceLength() const {
  double result = 0;
  for (Item* currentItem : itemList) {
    if (auto* trace = dynamic_cast<Trace*>(currentItem)) {
      result += trace->getLength();
    }
  }
  return result;
}

double Connection::getDetour() const {
  if (startPoint == nullptr || endPoint == nullptr) {
    return INT_MAX;
  }
  double minTraceLength = startPoint->toFloat().distance(endPoint->toFloat());
  return (traceLength() + DETOUR_ADD) / (minTraceLength + DETOUR_ADD) +
         DETOUR_ITEM_COST * (static_cast<double>(itemList.size()) - 1);
}

}  // namespace freerouting::autoroute::path
