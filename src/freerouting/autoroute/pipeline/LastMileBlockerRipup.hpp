#pragma once
// Port of app.freerouting.autoroute.pipeline.LastMileBlockerRipup: removes foreign traces and
// vias lying in the corridors of the last few open connections.

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::autoroute::pipeline {

class RipupMemory;

class LastMileBlockerRipup {
 public:
  static constexpr int MAX_ITEMS = 24;
  LastMileBlockerRipup() = delete;

  /// memory may be nullptr.
  static int ripBlockers(board::facade::RoutingBoard& board, const RipupMemory* memory = nullptr);
  static bool isRemovableBlocker(board::model::items::Item& item, int airlineNetNumber,
                                 const RipupMemory* memory = nullptr);
  static geometry::planar::IntBoxPtr corridor(const geometry::planar::FloatPoint& from,
                                              const geometry::planar::FloatPoint& to);
};

}  // namespace freerouting::autoroute::pipeline
