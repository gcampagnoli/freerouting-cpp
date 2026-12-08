// Port of app.freerouting.rules.HoleSpacing

#include "freerouting/rules/HoleSpacing.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"

#include <cmath>
#include <functional>

namespace freerouting::rules {

using board::model::items::DrillItem;
using board::model::items::Item;
using geometry::planar::FloatPoint;

namespace {

/// report returns false to stop the visit.
void visit(board::facade::BasicBoard* board, const FloatPoint& center, double radius,
           int fromLayer, int toLayer, double minimum, const Item* self,
           const std::set<const Item*>* ignore,
           const std::function<bool(DrillItem*, double)>& report) {
  double maxOtherDrill = (board != nullptr && board->library && board->library->padstacks)
                             ? board->library->padstacks->getMaxDrillRadius()
                             : 0.0;
  int reach = static_cast<int>(std::ceil(radius + minimum + maxOtherDrill)) + 1;
  geometry::planar::IntPointPtr c = center.round();
  geometry::planar::IntBox box(c->x - reach, c->y - reach, c->x + reach, c->y + reach);
  std::vector<datastructures::ShapeTree::TreeEntry> entries;
  board->searchTreeManager->getDefaultTree().overlappingTreeEntries(&box, -1, entries);
  std::set<DrillItem*> reported;
  for (const auto& entry : entries) {
    auto* other = dynamic_cast<DrillItem*>(entry.object);
    if (other == nullptr || other == self || other->lastLayer() < fromLayer ||
        other->firstLayer() > toLayer) {
      continue;
    }
    const core::library::Padstack* otherPadstack = other->getPadstack();
    if (otherPadstack == nullptr || !HoleSpacing::hasHole(otherPadstack)) continue;
    if (ignore != nullptr && ignore->count(other) > 0) continue;
    double gap = HoleSpacing::gap(center, radius, other->getCenter()->toFloat(),
                                  otherPadstack->getDrillRadius());
    if (gap >= minimum) continue;
    if (reported.count(other) > 0) continue;
    reported.insert(other);
    if (!report(other, gap)) return;
  }
}

}  // namespace

bool HoleSpacing::hasHole(const core::library::Padstack* padstack) {
  return padstack != nullptr &&
         (padstack->holeOnly || padstack->fromLayer() < padstack->toLayer()) &&
         padstack->getDrillRadius() > 0;
}

bool HoleSpacing::clear(board::facade::BasicBoard* board, const core::library::Padstack* padstack,
                        const geometry::planar::Point& location, const Item* self,
                        const std::set<const Item*>* ignore) {
  if (board == nullptr || !board->rules) return true;
  int minimum = board->rules->getMinHoleToHole();
  if (minimum <= 0 || !hasHole(padstack)) return true;
  DrillItem* found = nullptr;
  visit(board, location.toFloat(), padstack->getDrillRadius(), padstack->fromLayer(),
        padstack->toLayer(), minimum, self, ignore, [&found](DrillItem* item, double) {
          found = item;
          return false;
        });
  return found == nullptr;
}

std::vector<HoleSpacing::TooCloseItem> HoleSpacing::tooClose(board::facade::BasicBoard* board,
                                                             const FloatPoint& center,
                                                             double radius, int fromLayer,
                                                             int toLayer, double minimum,
                                                             const Item* self) {
  std::vector<TooCloseItem> result;
  visit(board, center, radius, fromLayer, toLayer, minimum, self, nullptr,
        [&result](DrillItem* item, double gap) {
          result.push_back({item, gap});
          return true;
        });
  return result;
}

}  // namespace freerouting::rules
