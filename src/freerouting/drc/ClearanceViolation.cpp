// Port of app.freerouting.drc.ClearanceViolation

#include "freerouting/drc/ClearanceViolation.hpp"

#include "freerouting/board/model/items/ComponentOutline.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"

#include <algorithm>
#include <cfloat>

namespace freerouting::drc {

using namespace board::model::items;
using board::model::structure::BoardOutline;

namespace {

bool isOutlineOrKeepout(const Item* item) {
  return dynamic_cast<const BoardOutline*>(item) != nullptr ||
         dynamic_cast<const ComponentOutline*>(item) != nullptr ||
         dynamic_cast<const ObstacleArea*>(item) != nullptr;
}

bool isRoute(const Item* item) {
  return dynamic_cast<const Trace*>(item) != nullptr || dynamic_cast<const Via*>(item) != nullptr;
}

}  // namespace

bool ClearanceViolation::isUnfixable() const {
  return (firstItem == nullptr || !firstItem->isRoutable()) &&
         (secondItem == nullptr || !secondItem->isRoutable());
}

ClearanceViolation::Category ClearanceViolation::getCategory() const {
  if (!isUnfixable()) return Category::POTENTIALLY_FIXABLE;
  bool firstIsPin = dynamic_cast<const Pin*>(firstItem) != nullptr;
  bool secondIsPin = dynamic_cast<const Pin*>(secondItem) != nullptr;
  if (firstIsPin && secondIsPin) return Category::PIN_TO_PIN;
  bool firstIsOutlineOrKeepout = isOutlineOrKeepout(firstItem);
  bool secondIsOutlineOrKeepout = isOutlineOrKeepout(secondItem);
  if ((firstIsPin && secondIsOutlineOrKeepout) || (secondIsPin && firstIsOutlineOrKeepout)) {
    return Category::PIN_TO_OUTLINE_OR_KEEPOUT;
  }
  if (isRoute(firstItem) || isRoute(secondItem)) return Category::FIXED_ROUTE;
  return Category::OTHER_UNFIXABLE;
}

std::vector<ClearanceViolation> ClearanceViolation::aggregateSortedBySeverity(
    const std::vector<Item*>& items) {
  std::vector<ClearanceViolation> violations;
  for (Item* item : items) {
    for (auto& violation : item->clearanceViolations()) violations.push_back(std::move(violation));
  }
  // Java List.sort is stable; descending by clearance deficit.
  std::stable_sort(violations.begin(), violations.end(),
                   [](const ClearanceViolation& o1, const ClearanceViolation& o2) {
                     return o1.expectedClearance - o1.actualClearance >
                            o2.expectedClearance - o2.actualClearance;
                   });
  return violations;
}

double ClearanceViolation::smallestClearance(const std::vector<Item*>& items) {
  double smallest = DBL_MAX;
  for (Item* item : items) {
    if (item->smallestClearance >= 0 && item->smallestClearance < smallest) {
      smallest = item->smallestClearance;
    }
  }
  return smallest;
}

}  // namespace freerouting::drc
