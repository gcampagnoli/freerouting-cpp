#include "freerouting/drc/ClearanceBaseline.hpp"

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"

#include <algorithm>
#include <map>
#include <typeinfo>

namespace freerouting::drc {

using board::model::items::Item;

namespace {

ClearanceBaseline::ItemGeometry makeGeometry(Item& item) {
  ClearanceBaseline::ItemGeometry g;
  g.type = typeid(item).name();
  for (int i = 0; i < item.netCount(); i++) {
    g.nets.push_back(item.getNetNumber(i));
  }
  std::sort(g.nets.begin(), g.nets.end());
  int count = item.tileShapeCount();
  for (int i = 0; i < count; i++) {
    ClearanceBaseline::ShapeGeometry s;
    s.layer = item.shapeLayer(i);
    auto shape = item.getTileShape(i);
    s.hasShape = shape != nullptr;
    if (shape) {
      int lines = shape->borderLineCount();
      for (int k = 0; k < lines; k++) {
        auto border = shape->borderLine(k);
        s.corners.push_back(border->a);
        s.corners.push_back(border->b);
      }
      // Arrays.sort is stable for objects; equal points are interchangeable here anyway.
      std::stable_sort(s.corners.begin(), s.corners.end(),
                       [](const auto& p, const auto& q) { return p->compareXY(*q) < 0; });
    }
    g.shapes.push_back(std::move(s));
  }
  return g;
}

}  // namespace

bool ClearanceBaseline::ShapeGeometry::matches(const ShapeGeometry& other) const {
  if (layer != other.layer) return false;
  if (!hasShape) return !other.hasShape;
  if (!other.hasShape || corners.size() != other.corners.size()) return false;
  for (size_t i = 0; i < corners.size(); i++) {
    if (!corners[i]->equals(*other.corners[i])) return false;
  }
  return true;
}

bool ClearanceBaseline::ItemGeometry::matches(const ItemGeometry* other) const {
  if (other == nullptr) return false;
  if (type != other->type || nets != other->nets) return false;
  if (shapes.size() != other->shapes.size()) return false;
  for (size_t i = 0; i < shapes.size(); i++) {
    if (!shapes[i].matches(other->shapes[i])) return false;
  }
  return true;
}

static bool matchesItems(const ClearanceBaseline::ItemGeometry* a, const ClearanceBaseline::ItemGeometry* b) {
  if (a == nullptr) return b == nullptr;
  return a->matches(b);
}

bool ClearanceBaseline::Entry::matches(const Entry& other) const {
  if (layer != other.layer || javaDoubleCompare(expected, other.expected) != 0 ||
      javaDoubleCompare(actual, other.actual) != 0) {
    return false;
  }
  return (matchesItems(first, other.first) && matchesItems(second, other.second)) ||
         (matchesItems(first, other.second) && matchesItems(second, other.first));
}

void ClearanceBaseline::capture(const std::vector<ClearanceViolation>& violations,
                                std::vector<std::shared_ptr<ItemGeometry>>& store, std::vector<Entry>& entries) {
  std::map<Item*, const ItemGeometry*> cache;
  auto geometryOf = [&](Item* item) -> const ItemGeometry* {
    if (item == nullptr) return nullptr;
    auto it = cache.find(item);
    if (it != cache.end()) return it->second;
    store.push_back(std::make_shared<ItemGeometry>(makeGeometry(*item)));
    cache[item] = store.back().get();
    return store.back().get();
  };
  entries.reserve(violations.size());
  for (const ClearanceViolation& v : violations) {
    const ItemGeometry* first = geometryOf(v.firstItem);
    const ItemGeometry* second = geometryOf(v.secondItem);
    entries.push_back(Entry{first, second, v.layer, v.expectedClearance, v.actualClearance});
  }
}

ClearanceBaseline::ClearanceBaseline(const std::vector<ClearanceViolation>& violations) {
  capture(violations, geometries_, entries_);
}

int ClearanceBaseline::countNewOrChanged(const std::vector<ClearanceViolation>& violations) const {
  if (entries_.empty()) return static_cast<int>(violations.size());
  return static_cast<int>(getNewOrChanged(violations).size());
}

std::vector<ClearanceViolation> ClearanceBaseline::getNewOrChanged(
    const std::vector<ClearanceViolation>& violations) const {
  std::vector<ClearanceViolation> result;
  if (entries_.empty()) {
    result = violations;
    return result;
  }
  std::vector<std::shared_ptr<ItemGeometry>> store;
  std::vector<Entry> current;
  capture(violations, store, current);
  std::vector<bool> used(entries_.size(), false);
  for (size_t n = 0; n < current.size(); n++) {
    int match = -1;
    for (size_t i = 0; i < entries_.size(); i++) {
      if (!used[i] && entries_[i].matches(current[n])) {
        match = static_cast<int>(i);
        break;
      }
    }
    if (match < 0) {
      result.push_back(violations[n]);
    } else {
      used[match] = true;
    }
  }
  return result;
}

}  // namespace freerouting::drc
