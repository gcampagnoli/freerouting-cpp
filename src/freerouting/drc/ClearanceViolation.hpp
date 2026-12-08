#pragma once
// Port of app.freerouting.drc.ClearanceViolation (printInfo is GUI-only and not ported).

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <vector>

namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::drc {

/// Information of a clearance violation between two items.
class ClearanceViolation {
 public:
  enum class Category {
    PIN_TO_PIN,
    PIN_TO_OUTLINE_OR_KEEPOUT,
    FIXED_ROUTE,
    OTHER_UNFIXABLE,
    POTENTIALLY_FIXABLE
  };

  ClearanceViolation(board::model::items::Item* firstItem, board::model::items::Item* secondItem,
                     geometry::planar::ConvexShapePtr shape, int layer, double expectedClearance,
                     double actualClearance, bool holeToHole = false)
      : firstItem(firstItem),
        secondItem(secondItem),
        shape(std::move(shape)),
        layer(layer),
        expectedClearance(expectedClearance),
        actualClearance(actualClearance),
        holeToHole(holeToHole) {}

  board::model::items::Item* firstItem;
  board::model::items::Item* secondItem;
  /// The shape of the violation.
  geometry::planar::ConvexShapePtr shape;
  int layer;
  double expectedClearance;
  double actualClearance;
  bool holeToHole;

  /// True if neither item can be changed by the router.
  bool isUnfixable() const;
  Category getCategory() const;

  /// The violations of all items, worst (largest clearance deficit) first.
  static std::vector<ClearanceViolation> aggregateSortedBySeverity(
      const std::vector<board::model::items::Item*>& items);
  /// Smallest non-negative smallestClearance of the items; DBL_MAX if none.
  static double smallestClearance(const std::vector<board::model::items::Item*>& items);
};

}  // namespace freerouting::drc
