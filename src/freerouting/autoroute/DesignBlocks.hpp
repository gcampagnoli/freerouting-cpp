#pragma once
// Port of app.freerouting.autoroute.DesignBlocks: pins whose pad is covered by foreign copper
// (or blocked by rules), so their connections cannot be routed.

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/drc/NetIncompletes.hpp"

#include <optional>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Pin;
}

namespace freerouting::autoroute {

class DesignBlocks {
 public:
  DesignBlocks() = delete;

  static bool isBlocked(board::model::items::Pin& pin);
  static bool isRuleBlocked(const board::model::items::Pin& pin);
  /// nullopt (Java null) if some layer of the pin is not blocked.
  static std::optional<std::vector<board::model::items::Item*>> blockingItems(board::model::items::Pin& pin);
  static bool isBlockedSet(const board::model::items::ItemSet& connectedSet);
  static bool connectionsBlocked(board::facade::BasicBoard& board, board::model::items::Item& item, int netNumber);
  static std::vector<drc::AirLine> blockedAirlines(const std::vector<drc::AirLine>& airlines);

 private:
  static bool endBlocked(board::model::items::Item* item, int netNumber);
  static bool coversCentre(board::model::items::Pin& pin, board::model::items::Item& other, int layer,
                           double clearance);
  static bool isCopper(const board::model::items::Item& item);
};

}  // namespace freerouting::autoroute
