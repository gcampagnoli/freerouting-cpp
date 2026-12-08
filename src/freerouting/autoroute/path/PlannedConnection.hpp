#pragma once
// Port of app.freerouting.autoroute.path.PlannedConnection

#include "freerouting/autoroute/path/FoundConnectionLocator.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <optional>
#include <vector>

namespace freerouting::autoroute::path {

/// An immutable, board independent description of a found connection (the corners per layer).
class PlannedConnection {
 public:
  struct Segment {
    std::vector<geometry::planar::IntPointPtr> corners;
    int layer;
  };

  int netNumber;
  int startItemId;
  int targetItemId;
  int startLayer;
  int targetLayer;
  std::vector<int> rippedItemIds;
  std::vector<Segment> segments;

  /// nullopt (Java null) if connection is incomplete.
  template <class ItemCollection>
  static std::optional<PlannedConnection> from(int netNumber, const FoundConnectionLocator* connection,
                                               const ItemCollection* rippedItems) {
    if (connection == nullptr || !connection->connectionItems || connection->startItem == nullptr ||
        connection->targetItem == nullptr) {
      return std::nullopt;
    }
    PlannedConnection result;
    result.netNumber = netNumber;
    result.startItemId = connection->startItem->getId();
    result.targetItemId = connection->targetItem->getId();
    result.startLayer = connection->startLayer;
    result.targetLayer = connection->targetLayer;
    for (const auto& item : *connection->connectionItems) {
      result.segments.push_back(Segment{item.corners, item.layer});
    }
    if (rippedItems != nullptr) {
      for (board::model::items::Item* rippedItem : *rippedItems) {
        result.rippedItemIds.push_back(rippedItem->getId());
      }
    }
    return result;
  }
};

}  // namespace freerouting::autoroute::path
