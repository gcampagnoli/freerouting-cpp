#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/pipeline/LastMileBlockerRipup.hpp"

#include "freerouting/autoroute/pipeline/RipupMemory.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <vector>

namespace freerouting::autoroute::pipeline {

using board::model::items::Item;

int LastMileBlockerRipup::ripBlockers(board::facade::RoutingBoard& board, const RipupMemory* memory) {
  drc::DesignRulesChecker drc(board);
  std::vector<drc::AirLine> airlines = drc.getAllAirlines();
  if (airlines.empty()) {
    return 0;
  }
  // Java LinkedHashSet: insertion order, no duplicates.
  std::vector<Item*> blockers;
  for (const drc::AirLine& airline : airlines) {
    if (airline.net == nullptr) {
      continue;
    }
    geometry::planar::IntBoxPtr box = corridor(airline.fromCorner, airline.toCorner);
    board::facade::BasicBoard::ObjectSet overlapping = board.overlappingObjects(*box, -1);
    for (auto* object : overlapping) {
      auto* item = fastCast<Item>(object);
      if (item == nullptr) {
        continue;
      }
      if (static_cast<int>(blockers.size()) >= MAX_ITEMS) {
        break;
      }
      if (isRemovableBlocker(*item, airline.net->netNumber, memory) &&
          std::find(blockers.begin(), blockers.end(), item) == blockers.end()) {
        blockers.push_back(item);
      }
    }
    if (static_cast<int>(blockers.size()) >= MAX_ITEMS) {
      break;
    }
  }
  if (blockers.empty()) {
    return 0;
  }
  board.removeItems(blockers);
  return static_cast<int>(blockers.size());
}

bool LastMileBlockerRipup::isRemovableBlocker(Item& item, int airlineNetNumber, const RipupMemory* memory) {
  if (dynamic_cast<board::model::items::Trace*>(&item) == nullptr &&
      dynamic_cast<board::model::items::Via*>(&item) == nullptr) {
    return false;
  }
  if (item.isDeletionForbidden() || item.isUserFixed()) {
    return false;
  }
  for (int i = 0; i < item.netCount(); i++) {
    if (item.getNetNumber(i) == airlineNetNumber) {
      return false;
    }
  }
  rules::Net* airlineNet = item.board != nullptr ? item.board->rules->nets.get(airlineNetNumber) : nullptr;
  if (item.board != nullptr && (airlineNet == nullptr || !airlineNet->isRoutedFirst())) {
    for (int i = 0; i < item.netCount(); i++) {
      rules::Net* net = item.board->rules->nets.get(item.getNetNumber(i));
      if (net != nullptr && net->isRoutedFirst()) {
        return false;
      }
    }
  }
  if (memory != nullptr) {
    std::set<int> keptAwayFrom = memory->netsNotToRip(airlineNetNumber);
    if (!keptAwayFrom.empty()) {
      for (int i = 0; i < item.netCount(); i++) {
        if (keptAwayFrom.count(item.getNetNumber(i)) > 0) {
          return false;
        }
      }
    }
  }
  return item.netCount() > 0;
}

geometry::planar::IntBoxPtr LastMileBlockerRipup::corridor(const geometry::planar::FloatPoint& from,
                                                           const geometry::planar::FloatPoint& to) {
  int x1 = static_cast<int>(javaRound(from.x));
  int y1 = static_cast<int>(javaRound(from.y));
  int x2 = static_cast<int>(javaRound(to.x));
  int y2 = static_cast<int>(javaRound(to.y));
  int minX = std::min(x1, x2);
  int maxX = std::max(x1, x2);
  int minY = std::min(y1, y2);
  int maxY = std::max(y1, y2);
  int span = std::max(maxX - minX, maxY - minY);
  int margin = std::max(span / 4, 1);
  return geometry::planar::IntBox::make(minX - margin, minY - margin, maxX + margin, maxY + margin);
}

}  // namespace freerouting::autoroute::pipeline
