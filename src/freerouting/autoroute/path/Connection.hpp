#pragma once
// Port of app.freerouting.autoroute.path.Connection

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>

namespace freerouting::autoroute::path {

/// A connection between 2 items of the board without forks (a chain of traces and vias).
class Connection {
 public:
  Connection(geometry::planar::PointPtr startPoint, int startLayer, geometry::planar::PointPtr endPoint,
             int endLayer, board::model::items::ItemSet itemList)
      : startPoint(std::move(startPoint)),
        startLayer(startLayer),
        endPoint(std::move(endPoint)),
        endLayer(endLayer),
        itemList(std::move(itemList)) {}

  /// The connection containing item; nullptr if item is not routable or a trace with interior
  /// contacts. The result is cached in the autoroute info of the items.
  static std::shared_ptr<Connection> get(board::model::items::Item& item);

  double traceLength() const;
  /// The detour factor of the connection (Integer.MAX_VALUE if an end point is missing).
  double getDetour() const;

  const geometry::planar::PointPtr startPoint;  // nullable
  const int startLayer;
  const geometry::planar::PointPtr endPoint;  // nullable
  const int endLayer;
  const board::model::items::ItemSet itemList;

 private:
  static constexpr double DETOUR_ADD = 100;
  static constexpr double DETOUR_ITEM_COST = 0.1;
};

}  // namespace freerouting::autoroute::path
