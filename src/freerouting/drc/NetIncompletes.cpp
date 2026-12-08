// Port of app.freerouting.drc.NetIncompletes and app.freerouting.drc.AirLine
//
// The Java trace logging of the intermediate counts is omitted.

#include "freerouting/drc/NetIncompletes.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/datastructures/PlanarDelaunayTriangulation.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/Net.hpp"

#include <memory>
#include <set>

namespace freerouting::drc {

using board::model::items::ConductionArea;
using board::model::items::DrillItem;
using board::model::items::Item;
using board::model::items::ItemSet;
using geometry::planar::FloatPoint;
using logger = freerouting::logger::FRLogger;

int AirLine::compareTo(const AirLine& other) const {
  return javaCompareTo(net->name, other.net->name);
}

namespace {

/// An item with its connected set (shared between the items of one connected group).
class NetItem : public datastructures::PlanarDelaunayTriangulation::Storable {
 public:
  NetItem(Item* item, std::shared_ptr<ItemSet> connectedSet)
      : item(item), connectedSet(std::move(connectedSet)) {}
  std::vector<geometry::planar::PointPtr> getTriangulationCorners() const override {
    return item->getRatsnestCorners();
  }
  Item* item;
  std::shared_ptr<ItemSet> connectedSet;
};

struct Edge {
  NetItem* fromItem;
  FloatPoint fromCorner;
  NetItem* toItem;
  FloatPoint toCorner;
  double lengthSquare;
};

int signumAsInt(double value) { return value > 0 ? 1 : (value < 0 ? -1 : 0); }

struct EdgeLess {
  bool operator()(const Edge& a, const Edge& b) const {
    double result = a.lengthSquare - b.lengthSquare;
    if (result == 0) {
      result = a.fromCorner.x - b.fromCorner.x;
      if (result == 0) result = a.fromCorner.y - b.fromCorner.y;
      if (result == 0) result = a.toCorner.x - b.toCorner.x;
      if (result == 0) result = a.toCorner.y - b.toCorner.y;
    }
    return signumAsInt(result) < 0;
  }
};

std::vector<std::unique_ptr<NetItem>> calculateNetItems(const std::vector<Item*>& itemList,
                                                        int netNumber) {
  std::vector<std::unique_ptr<NetItem>> result;
  ItemSet uniqueItems(itemList.begin(), itemList.end());
  size_t uniqueItemsCount = uniqueItems.size();
  while (!uniqueItems.empty()) {
    Item* startItem = *uniqueItems.begin();
    auto currentConnectedSet = std::make_shared<ItemSet>(startItem->getConnectedSet(netNumber));
    std::vector<Item*> itemsInComponent;
    for (Item* itemInSet : *currentConnectedSet) {
      if (uniqueItems.count(itemInSet) > 0) itemsInComponent.push_back(itemInSet);
    }
    for (Item* currentItem : itemsInComponent) {
      result.push_back(std::make_unique<NetItem>(currentItem, currentConnectedSet));
    }
    for (Item* currentItem : itemsInComponent) uniqueItems.erase(currentItem);
    // Guard against a start item missing from its own connected set (Java would loop forever).
    if (itemsInComponent.empty()) uniqueItems.erase(startItem);
  }
  if (result.size() > uniqueItemsCount) {
    logger::warn("NetIncompletes.calculate_net_items: too many items");
  } else if (result.size() < uniqueItemsCount) {
    logger::warn("NetIncompletes.calculate_net_items: too few items");
  }
  return result;
}

void joinConnectedSets(std::vector<std::unique_ptr<NetItem>>& netItems,
                       const std::shared_ptr<ItemSet>& fromConnectedSet,
                       const std::shared_ptr<ItemSet>& toConnectedSet) {
  for (auto& currentItem : netItems) {
    if (currentItem->connectedSet == fromConnectedSet) {
      toConnectedSet->insert(currentItem->item);
      currentItem->connectedSet = toConnectedSet;
    }
  }
}

}  // namespace

NetIncompletes::NetIncompletes(int netNumber, const std::vector<Item*>& netItems,
                               board::facade::BasicBoard& board)
    : net_(board.rules->nets.get(netNumber)),
      drawMarkerRadius_(board.rules->getMinTraceHalfWidth() * 2) {
  std::vector<Item*> filteredItems;
  for (Item* item : netItems) {
    if (item->isTail()) continue;
    bool unconnected;
    if (auto* area = dynamic_cast<ConductionArea*>(item)) {
      unconnected = area->isDeadCopper() || area->isFloatingFragment(netNumber);
    } else {
      unconnected = dynamic_cast<DrillItem*>(item) == nullptr && item->getNormalContacts().empty();
    }
    if (unconnected) continue;
    filteredItems.push_back(item);
  }
  std::vector<std::unique_ptr<NetItem>> groupedNetItems =
      calculateNetItems(filteredItems, net_->netNumber);
  std::set<const ItemSet*> uniqueConnectedSets;
  for (const auto& netItem : groupedNetItems) uniqueConnectedSets.insert(netItem->connectedSet.get());
  connectedGroupCount_ = static_cast<int>(uniqueConnectedSets.size());
  if (connectedGroupCount_ <= 1) {
    calcLengthViolation();
    return;
  }
  std::vector<const datastructures::PlanarDelaunayTriangulation::Storable*> triangulationObjects;
  for (const auto& netItem : groupedNetItems) triangulationObjects.push_back(netItem.get());
  datastructures::PlanarDelaunayTriangulation triangulation(triangulationObjects);
  std::set<Edge, EdgeLess> sortedEdges;
  for (const auto& currentLine : triangulation.getEdgeLines()) {
    auto* fromItem = const_cast<NetItem*>(static_cast<const NetItem*>(currentLine.startObject));
    auto* toItem = const_cast<NetItem*>(static_cast<const NetItem*>(currentLine.endObject));
    FloatPoint fromCorner = currentLine.startPoint->toFloat();
    FloatPoint toCorner = currentLine.endPoint->toFloat();
    sortedEdges.insert(Edge{fromItem, fromCorner, toItem, toCorner,
                            toCorner.distanceSquare(fromCorner)});
  }
  rules::Net* currentNet = board.rules->nets.get(netNumber);
  for (const Edge& currentEdge : sortedEdges) {
    if (currentEdge.fromItem->connectedSet == currentEdge.toItem->connectedSet) continue;
    incompletes_.push_back(AirLine{currentNet, currentEdge.fromItem->item, currentEdge.fromCorner,
                                   currentEdge.toItem->item, currentEdge.toCorner});
    // Copies: joinConnectedSets reassigns the members.
    std::shared_ptr<ItemSet> fromSet = currentEdge.fromItem->connectedSet;
    std::shared_ptr<ItemSet> toSet = currentEdge.toItem->connectedSet;
    joinConnectedSets(groupedNetItems, fromSet, toSet);
  }
  calcLengthViolation();
}

bool NetIncompletes::calcLengthViolation() {
  double maxLength = net_->getMaximumTraceLength();
  double minLength = net_->getMinimumTraceLength();
  if (maxLength <= 0 && minLength <= 0) {
    lengthViolation_ = 0;
    return false;
  }
  double newViolation = 0;
  double traceLength = net_->getTraceLength();
  if (maxLength > 0 && traceLength > maxLength) newViolation = traceLength - maxLength;
  if (minLength > 0 && traceLength < minLength && incompletes_.empty()) {
    bool trivial = traceLength <= 0 && connectedGroupCount_ <= 1 &&
                   net_->getTerminalItems().size() < 2;
    if (!trivial) newViolation = traceLength - minLength;
  }
  double oldViolation = lengthViolation_;
  lengthViolation_ = newViolation;
  return std::abs(newViolation - oldViolation) > 0.1;
}

}  // namespace freerouting::drc
