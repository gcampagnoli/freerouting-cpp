// Port of app.freerouting.board.model.items.Trace
//
// printInfo / getHoverInfo (GUI) are not ported.

#include "freerouting/FastCast.hpp"
#include "freerouting/board/model/items/Trace.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;

namespace {

std::string joinIds(const ItemSet& items) {
  std::string result;
  for (Item* item : items) {
    if (!result.empty()) result += ",";
    result += std::to_string(item->getId());
  }
  return result;
}

std::string pointString(const PointPtr& p) { return p ? p->toString() : "null"; }

}  // namespace

Trace::Trace(int layer, int halfWidth, std::vector<int> netNumbers, int clearanceClassIndex,
             int id, int groupId, FixedState fixedState, facade::BasicBoard* board)
    : Item(std::move(netNumbers), clearanceClassIndex, id, groupId, fixedState, board),
      halfWidth_(halfWidth) {
  layer = std::max(layer, 0);
  if (board != nullptr) layer = std::min(layer, board->getLayerCount() - 1);
  layer_ = layer;
}

int Trace::getCompensatedHalfWidth(const searchtree::ShapeSearchTree& searchTree) const {
  return halfWidth_ + searchTree.clearanceCompensationValue(clearanceClassIndex(), layer_);
}

bool Trace::isObstacle(const Item& other) const {
  if (&other == this || dynamic_cast<const ViaObstacleArea*>(&other) != nullptr ||
      dynamic_cast<const ComponentObstacleArea*>(&other) != nullptr) {
    return false;
  }
  if (auto* area = dynamic_cast<const ConductionArea*>(&other)) {
    if (!area->getIsObstacle()) return false;
  }
  return !other.sharesNet(*this);
}

bool Trace::isPreservedRoute() const { return structure::isPreservedRoute(getFixedState()); }

bool Trace::isConnectionPoint(const PointPtr& point) const {
  if (!point) return false;
  return pointEquals(point, firstCorner()) || pointEquals(point, lastCorner()) ||
         centreLineContains(*point);
}

std::vector<PointPtr> Trace::interiorJunctions() {
  std::vector<PointPtr> result;
  for (Item* contact : getNormalContacts()) {
    PointPtr point = normalContactPoint(*contact);
    if (point && !pointEquals(point, firstCorner()) && !pointEquals(point, lastCorner()) &&
        std::none_of(result.begin(), result.end(),
                     [&](const PointPtr& p) { return p->equals(*point); })) {
      result.push_back(point);
    }
  }
  return result;
}

std::vector<Trace*> Trace::splitAtReturningPieces(const std::vector<PointPtr>& points) {
  std::vector<Trace*> pieces{this};
  for (const PointPtr& point : points) {
    int index = -1;
    for (size_t i = 0; i < pieces.size(); i++) {
      Trace* piece = pieces[i];
      if (piece->isOnTheBoard() && !pointEquals(point, piece->firstCorner()) &&
          !pointEquals(point, piece->lastCorner()) && piece->centreLineContains(*point)) {
        index = static_cast<int>(i);
        break;
      }
    }
    if (index < 0) continue;
    Trace* target = pieces[static_cast<size_t>(index)];
    std::vector<Trace*> split = target->split(*point);
    if (split.empty()) continue;
    pieces.erase(pieces.begin() + index);
    pieces.insert(pieces.end(), split.begin(), split.end());
  }
  return pieces;
}

PointPtr Trace::normalContactPoint(Item& other) { return other.normalContactPointWith(*this); }

PointPtr Trace::normalContactPointWith(DrillItem& drillItem) {
  return drillItem.normalContactPointWith(*this);
}

PointPtr Trace::normalContactPointWith(Trace& other) {
  if (layer_ != other.layer_) return nullptr;
  PointPtr p1 = firstCorner();
  PointPtr p2 = lastCorner();
  PointPtr op1 = other.firstCorner();
  PointPtr op2 = other.lastCorner();
  bool thisFirstOnOther = p1 && other.isConnectionPoint(p1);
  bool thisLastOnOther = p2 && other.isConnectionPoint(p2);
  bool otherFirstOnThis = op1 && isConnectionPoint(op1);
  bool otherLastOnThis = op2 && isConnectionPoint(op2);
  PointPtr uniquePoint;
  int count = 0;
  if (thisFirstOnOther) {
    uniquePoint = p1;
    count++;
  }
  if (thisLastOnOther && (!uniquePoint || !uniquePoint->equals(*p2))) {
    uniquePoint = p2;
    count++;
  }
  if (otherFirstOnThis && (!uniquePoint || !uniquePoint->equals(*op1))) {
    uniquePoint = op1;
    count++;
  }
  if (otherLastOnThis && (!uniquePoint || !uniquePoint->equals(*op2))) {
    uniquePoint = op2;
    count++;
  }
  return count == 1 ? uniquePoint : nullptr;
}

ItemSet Trace::getNormalContacts() {
  ItemSet result;
  PointPtr startCorner = firstCorner();
  if (startCorner) {
    ItemSet contacts = getNormalContacts(startCorner, false);
    result.insert(contacts.begin(), contacts.end());
  }
  PointPtr endCorner = lastCorner();
  if (endCorner) {
    ItemSet contacts = getNormalContacts(endCorner, false);
    result.insert(contacts.begin(), contacts.end());
  }
  if (board != nullptr) {
    TileShapePtr contactBounds;
    if (auto* polylineTrace = dynamic_cast<trace::PolylineTrace*>(this)) {
      contactBounds = polylineTrace->polyline()
                          ->boundingOctagon(0, polylineTrace->cornerCount() - 1)
                          ->offset(getHalfWidth());
    } else {
      contactBounds = boundingBox();
    }
    for (searchtree::SearchTreeObject* obj : board->overlappingObjects(*contactBounds, layer_)) {
      auto* item = fastCast<Item>(obj);
      if (item == nullptr || item == this || !item->sharesNet(*this) || !item->sharesLayer(*this)) {
        continue;
      }
      if (auto* otherTrace = dynamic_cast<Trace*>(item)) {
        PointPtr p1 = otherTrace->firstCorner();
        PointPtr p2 = otherTrace->lastCorner();
        if ((p1 && centreLineContains(*p1)) || (p2 && centreLineContains(*p2))) {
          result.insert(item);
        }
      } else if (auto* drillItem = dynamic_cast<DrillItem*>(item)) {
        PointPtr center = drillItem->getCenter();
        if (center && centreLineContains(*center)) result.insert(item);
      }
    }
  }
  return result;
}

ItemSet Trace::getNormalContacts(const PointPtr& point, bool ignoreNet) {
  if (!point || !(pointEquals(point, firstCorner()) || pointEquals(point, lastCorner()))) {
    return {};
  }
  IntBoxPtr searchShape = TileShape::getInstance(*point);
  ItemSet result;
  for (searchtree::SearchTreeObject* currentObject :
       board->overlappingObjects(*searchShape, layer_)) {
    auto* currentItem = fastCast<Item>(currentObject);
    if (currentItem == nullptr) continue;
    if (currentItem != this && currentItem->sharesLayer(*this) &&
        (ignoreNet || currentItem->sharesNet(*this))) {
      if (auto* currentTrace = dynamic_cast<Trace*>(currentItem)) {
        if (currentTrace->isConnectionPoint(point)) result.insert(currentItem);
      } else if (auto* currentDrillItem = dynamic_cast<DrillItem*>(currentItem)) {
        if (pointEquals(point, currentDrillItem->getCenter())) result.insert(currentItem);
      } else if (auto* currentArea = dynamic_cast<ConductionArea*>(currentItem)) {
        if (currentArea->getArea()->contains(*point)) result.insert(currentItem);
      }
    }
  }
  return result;
}

bool Trace::isTail() { return !hasContactAt(true) || !hasContactAt(false); }

bool Trace::hasContactAt(bool first) {
  for (Item* contact : first ? getStartContacts() : getEndContacts()) {
    auto* area = dynamic_cast<ConductionArea*>(contact);
    if (area == nullptr || area->touchesEndOf(*this, first)) return true;
  }
  return false;
}

bool Trace::hasInteriorContacts() {
  for (Item* contact : getNormalContacts()) {
    if (auto* trace = dynamic_cast<Trace*>(contact)) {
      if (isInteriorPoint(trace->firstCorner()) || isInteriorPoint(trace->lastCorner())) return true;
    } else if (auto* drill = dynamic_cast<DrillItem*>(contact)) {
      if (isInteriorPoint(drill->getCenter())) return true;
    }
  }
  return false;
}

bool Trace::isInteriorPoint(const PointPtr& point) const {
  return point && !pointEquals(point, firstCorner()) && !pointEquals(point, lastCorner()) &&
         contains(*point);
}

bool Trace::isOverlap() {
  ItemSet startContacts = getStartContacts();
  for (Item* contact : getEndContacts()) {
    if (startContacts.count(contact) == 0) continue;
    auto* area = dynamic_cast<ConductionArea*>(contact);
    if (!(area != nullptr && !area->joinsEndsOf(*this))) return true;
  }
  return false;
}

bool Trace::isShoveFixed() const {
  if (Item::isShoveFixed()) return true;
  const rules::Nets& nets = board->rules->nets;
  for (int currentNetNumber : netNumbers) {
    if (rules::Nets::isNormalNetNumber(currentNetNumber) &&
        nets.get(currentNetNumber)->getNetClass()->isShoveFixed()) {
      return true;
    }
  }
  return false;
}

PointPtr Trace::nearestEndPoint(const Point& fromPoint) const {
  PointPtr p1 = firstCorner();
  PointPtr p2 = lastCorner();
  FloatPoint fromPointFloat = fromPoint.toFloat();
  double d1 = fromPointFloat.distance(p1->toFloat());
  double d2 = fromPointFloat.distance(p2->toFloat());
  return d1 < d2 ? p1 : p2;
}

bool Trace::isCycle() {
  bool debugNet49 = !netNumbers.empty() && netNumbers[0] == 49;
  if (isOverlap()) {
    if (debugNet49) {
      logger::trace("compare_trace_is_cycle_overlap net=49, id=" + std::to_string(getId()) +
                    ", first=" + pointString(firstCorner()) + ", last=" +
                    pointString(lastCorner()) + ", startContacts=" + joinIds(getStartContacts()) +
                    ", endContacts=" + joinIds(getEndContacts()));
    }
    return true;
  }
  ItemSet startContacts = getStartContacts();
  ItemSet visitedItems = startContacts;
  bool ignoreAreas = false;
  if (!netNumbers.empty()) {
    rules::Net* currentNet = board->rules->nets.get(netNumbers[0]);
    if (currentNet != nullptr && currentNet->getNetClass() != nullptr) {
      ignoreAreas = currentNet->getNetClass()->getIgnoreCyclesWithAreas();
    }
  }
  for (Item* currentContact : startContacts) {
    if (currentContact->isCycleRecu(visitedItems, this, this, ignoreAreas)) {
      if (debugNet49) {
        logger::trace("compare_trace_is_cycle_dfs net=49, id=" + std::to_string(getId()) +
                      ", first=" + pointString(firstCorner()) + ", last=" +
                      pointString(lastCorner()) + ", startContacts=" + joinIds(startContacts) +
                      ", found_via=" + std::to_string(currentContact->getId()));
      }
      return true;
    }
  }
  return false;
}

std::vector<PointPtr> Trace::getRatsnestCorners() {
  std::vector<PointPtr> result;
  if (getStartContacts().empty()) result.push_back(firstCorner());
  if (getEndContacts().empty()) result.push_back(lastCorner());
  for (const PointPtr& p : result) {
    if (!p) return {};
  }
  return result;
}

bool Trace::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::TRACES);
}

std::set<Pin*, datastructures::ComparableLess> Trace::touchingPinsAtEndCorners() {
  std::set<Pin*, datastructures::ComparableLess> result;
  if (board == nullptr) return result;
  PointPtr currentEndPoint = firstCorner();
  for (int i = 0; i < 2; i++) {
    IntOctagonPtr currentOct = currentEndPoint->surroundingOctagon();
    currentOct = currentOct->enlarge(
        getCompensatedHalfWidth(board->searchTreeManager->getDefaultTree()));
    ItemSet currentOverlaps =
        board->overlappingItemsWithClearance(*currentOct, layer_, {}, clearanceClassIndex());
    for (Item* currentItem : currentOverlaps) {
      auto* pin = dynamic_cast<Pin*>(currentItem);
      if (pin != nullptr && currentItem->sharesNet(*this)) result.insert(pin);
    }
    currentEndPoint = lastCorner();
  }
  return result;
}

bool Trace::validate() {
  bool result = Item::validate();
  if (firstCorner()->equals(*lastCorner())) {
    logger::warn("Trace.validate: first and last corner are equal");
    result = false;
  }
  return result;
}

}  // namespace freerouting::board::model::items
