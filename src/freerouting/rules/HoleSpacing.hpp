#pragma once
// Port of app.freerouting.rules.HoleSpacing

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <set>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
class DrillItem;
}  // namespace freerouting::board::model::items
namespace freerouting::core::library {
class Padstack;
}

namespace freerouting::rules {

/// Minimum hole to hole spacing checks.
class HoleSpacing {
 public:
  struct TooCloseItem {
    board::model::items::DrillItem* item;
    double gap;
  };

  HoleSpacing() = delete;

  static bool hasHole(const core::library::Padstack* padstack);
  static double gap(const geometry::planar::FloatPoint& center1, double radius1,
                    const geometry::planar::FloatPoint& center2, double radius2) {
    return center1.distance(center2) - radius1 - radius2;
  }
  /// True if a hole of padstack at location keeps the minimum hole to hole distance.
  static bool clear(board::facade::BasicBoard* board, const core::library::Padstack* padstack,
                    const geometry::planar::Point& location,
                    const board::model::items::Item* self = nullptr,
                    const std::set<const board::model::items::Item*>* ignore = nullptr);
  static std::vector<TooCloseItem> tooClose(board::facade::BasicBoard* board,
                                            const geometry::planar::FloatPoint& center,
                                            double radius, int fromLayer, int toLayer,
                                            double minimum,
                                            const board::model::items::Item* self);
};

}  // namespace freerouting::rules
