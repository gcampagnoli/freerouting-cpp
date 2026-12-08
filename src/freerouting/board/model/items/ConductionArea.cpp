// Port of app.freerouting.board.model.items.ConductionArea
//
// printInfo (GUI) and Java serialization are not ported, nor fractureMemoForCopy /
// adoptFractureMemo (they need the real FastPlaneConnectivityGrid.FractureMemo; see PORTING.md).
// getDetailedFillArea returns the empty area where Java would return null (area not filled and
// no cached fill yet).

#include "freerouting/FastCast.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"

#include "freerouting/autoroute/plane/PlaneOutlineSmoothing.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using structure::Unit;
using logger = freerouting::logger::FRLogger;

namespace {

bool listContains(const std::vector<Item*>& items, const Item* item) {
  return std::find(items.begin(), items.end(), item) != items.end();
}

}  // namespace

ConductionArea::ConductionArea(AreaPtr area, int layer, VectorPtr translation,
                               double rotationInDegree, bool sideChanged,
                               std::vector<int> netNumbers, int clearanceClassIndex, int id,
                               int groupId, std::string name, bool isObstacle,
                               FixedState fixedState, facade::BasicBoard* board)
    : ObstacleArea(std::move(area), layer, std::move(translation), rotationInDegree, sideChanged,
                   std::move(netNumbers), clearanceClassIndex, id, groupId, std::move(name),
                   fixedState, board),
      isObstacle_(isObstacle) {}

void ConductionArea::setFillRules(int clearance, int minWidth) {
  fillClearance_ = std::max(0, clearance);
  fillMinWidth_ = std::max(0, minWidth);
  clearDerivedData();
}

void ConductionArea::setPadConnectionRules(std::optional<PadPlaneConnection::Mode> padConnection,
                                           int thermalGap, int thermalSpokeWidth) {
  padConnection_ = padConnection;
  thermalGap_ = std::max(0, thermalGap);
  thermalSpokeWidth_ = std::max(0, thermalSpokeWidth);
  clearDerivedData();
}

void ConductionArea::setFillEdgeClearance(int edgeClearance) {
  fillEdgeClearance_ = std::max(0, edgeClearance);
  clearDerivedData();
}

void ConductionArea::setFillCornerSmoothing(bool fillets, int distance) {
  cornerFillets_ = fillets;
  cornerSmoothing_ = std::max(0, distance);
  smoothedArea_.reset();
  clearDerivedData();
}

AreaPtr ConductionArea::getFillOutline() {
  AreaPtr area = getArea();
  if (cornerSmoothing_ <= 0 || !area) return area;
  if (!smoothedArea_) {
    smoothedArea_ = autoroute::plane::PlaneOutlineSmoothing::smooth(area, cornerFillets_,
                                                                    cornerSmoothing_);
  }
  return smoothedArea_;
}

double ConductionArea::fillKeepout(double clearance) const {
  return std::max(clearance, static_cast<double>(fillClearance_)) + fillMinWidth_ / 2.0;
}

void ConductionArea::setIsFilled(bool value) {
  isFilled_ = value;
  clearDerivedData();
}

void ConductionArea::clearDerivedData() {
  ObstacleArea::clearDerivedData();
  cachedBoardRevision_ = -1;
  cachedBoardFillArea_.reset();
  cachedFractureRevision_ = -1;
  cachedNetAssignmentStamp_ = -1;
  cachedFractureResult_.reset();
  fractureMemo_.reset();
}

void ConductionArea::warmDetailedFillCache() {
  if (!isFilled_) return;
  int layerIndex = getLayer();
  double maxClearanceLookupBoard = 2000.0 * board->communication->getResolution(Unit::UM);
  if (board->rules) {
    double maxMatrixClearance = board->rules->clearanceMatrix.maxValue(clearanceClassIndex(), layerIndex);
    maxClearanceLookupBoard =
        std::max(maxClearanceLookupBoard,
                 maxMatrixClearance + 100.0 * board->communication->getResolution(Unit::UM));
  }
  ensureDetailedFillCache(maxClearanceLookupBoard, layerIndex);
}

const PlanarArea& ConductionArea::getDetailedFillArea() {
  warmDetailedFillCache();
  return cachedBoardFillArea_ ? *cachedBoardFillArea_ : PlanarArea::empty();
}

const PlanarArea& ConductionArea::getDetailedFillArea(double maxClearanceLookupBoard,
                                                      int layerIndex) {
  ensureDetailedFillCache(maxClearanceLookupBoard, layerIndex);
  return *cachedBoardFillArea_;
}

void ConductionArea::ensureDetailedFillCache(double maxClearanceLookupBoard, int layerIndex) {
  bool boardChanged = board->getRevision() != cachedBoardRevision_;
  if (cachedBoardFillArea_ && !boardChanged) return;
  AreaPtr area = getArea();
  PlanarArea fillArea = PlanarArea::fromArea(area.get());
  if (!fillArea.isEmpty()) {
    IntBoxPtr bbox = boundingBox();
    double spokeWidth = 400.0 * board->communication->getResolution(Unit::UM);
    // Java Math.round.
    int maxCl = static_cast<int>(std::floor(maxClearanceLookupBoard + 0.5));
    IntBox inflatedBbox(bbox->ll->x - maxCl, bbox->ll->y - maxCl, bbox->ur->x + maxCl,
                        bbox->ur->y + maxCl);
    std::vector<PlanarArea> foreignClearances;
    std::vector<PlanarArea> sameNetClearances;
    for (searchtree::SearchTreeObject* ob : board->overlappingObjects(inflatedBbox, layerIndex)) {
      auto* currentItem = fastCast<Item>(ob);
      if (currentItem == nullptr || currentItem == this) continue;
      if (!currentItem->sharesLayer(*this)) continue;
      if ((dynamic_cast<Trace*>(currentItem) != nullptr ||
           dynamic_cast<ConductionArea*>(currentItem) != nullptr) &&
          currentItem->sharesNet(*this)) {
        continue;
      }
      double clearanceDist =
          board->clearanceValue(clearanceClassIndex(), currentItem->clearanceClassIndex(), layerIndex);
      if (currentItem->sharesNet(*this)) {
        auto* drillItem = dynamic_cast<DrillItem*>(currentItem);
        if (drillItem == nullptr) continue;
        FloatPoint center = drillItem->getCenter()->toFloat();
        ShapePtr shape = drillItem->getShapeOnLayer(layerIndex);
        if (!shape) continue;
        ShapePtr enlargedShape = shape->enlarge(clearanceDist);
        PlanarArea clearanceArea = PlanarArea::fromShape(enlargedShape.get());
        if (clearanceArea.isEmpty()) continue;
        IntBoxPtr itemBbox = drillItem->boundingBox();
        double expansionRadiusBoard =
            std::hypot(itemBbox->width() / 2.0, itemBbox->height() / 2.0) + clearanceDist +
            spokeWidth;
        double spokeLength = 2 * expansionRadiusBoard;
        PlanarArea spoke1 = PlanarArea::createRotatedSpoke(center.x, center.y, spokeWidth,
                                                           spokeLength, std::numbers::pi / 4.0);
        PlanarArea spoke2 = PlanarArea::createRotatedSpoke(center.x, center.y, spokeWidth,
                                                           spokeLength, -std::numbers::pi / 4.0);
        PlanarArea spokes = spoke1.unionWith(spoke2);
        PlanarArea thermalCutout = clearanceArea.difference(spokes);
        if (!thermalCutout.isEmpty()) sameNetClearances.push_back(std::move(thermalCutout));
      } else if (auto* drillItem = dynamic_cast<DrillItem*>(currentItem)) {
        ShapePtr shape = drillItem->getShapeOnLayer(layerIndex);
        if (shape) {
          ShapePtr enlargedShape = shape->enlarge(clearanceDist);
          PlanarArea clearanceArea = PlanarArea::fromShape(enlargedShape.get());
          if (!clearanceArea.isEmpty()) foreignClearances.push_back(std::move(clearanceArea));
        }
      } else {
        int shapeCount = currentItem->tileShapeCount();
        for (int i = 0; i < shapeCount; i++) {
          if (currentItem->shapeLayer(i) != layerIndex) continue;
          TileShapePtr tileShape = currentItem->getTileShape(i);
          if (!tileShape) continue;
          ShapePtr enlargedShape = tileShape->enlarge(clearanceDist);
          PlanarArea clearanceArea = PlanarArea::fromShape(enlargedShape.get());
          if (!clearanceArea.isEmpty()) foreignClearances.push_back(std::move(clearanceArea));
        }
      }
    }
    fillArea = fillArea.subtractAll(foreignClearances);
    fillArea = fillArea.subtractAll(sameNetClearances);
  }
  cachedBoardFillArea_ = std::move(fillArea);
  cachedBoardRevision_ = board->getRevision();
}

ItemPtr ConductionArea::copy(int id) const {
  auto result = std::make_shared<ConductionArea>(
      getRelativeArea(), getLayer(), getTranslation(), getRotationInDegree(), getSideChanged(),
      netNumbers, clearanceClassIndex(), id, getComponentId(), name, isObstacle_, getFixedState(),
      board);
  result->fillClearance_ = fillClearance_;
  result->fillMinWidth_ = fillMinWidth_;
  result->padConnection_ = padConnection_;
  result->thermalGap_ = thermalGap_;
  result->thermalSpokeWidth_ = thermalSpokeWidth_;
  result->fillEdgeClearance_ = fillEdgeClearance_;
  result->cornerFillets_ = cornerFillets_;
  result->cornerSmoothing_ = cornerSmoothing_;
  return result;
}

bool ConductionArea::isDeadCopper() {
  if (board == nullptr) return false;
  return getNormalContacts().empty();
}

ItemSet ConductionArea::getNormalContacts() {
  searchtree::ShapeSearchTree& defaultTree = board->searchTreeManager->getDefaultTree();
  std::optional<searchtree::ObjectSet> overlaps = defaultTree.overlappingObjectsWithPointIn(
      *this, getLayer(),
      [this](searchtree::SearchTreeObject* object) { return contactPoints(object); },
      [this](searchtree::SearchTreeObject* object) { return isPinCandidate(object); });
  ItemSet result;
  if (!overlaps) {
    for (int i = 0; i < tileShapeCount(); i++) {
      TileShapePtr tile = getTileShape(i);
      for (searchtree::SearchTreeObject* currentObject : board->overlappingObjects(*tile, getLayer())) {
        if (isContactInTile(currentObject, *tile)) result.insert(fastCast<Item>(currentObject));
      }
    }
    return result;
  }
  for (searchtree::SearchTreeObject* currentObject : *overlaps) {
    result.insert(fastCast<Item>(currentObject));
  }
  return result;
}

std::optional<std::vector<PointPtr>> ConductionArea::contactPoints(
    searchtree::SearchTreeObject* object) {
  auto* item = fastCast<Item>(object);
  if (item == nullptr || item == this || !item->sharesNet(*this) || !item->sharesLayer(*this)) {
    return std::nullopt;
  }
  if (auto* trace = dynamic_cast<Trace*>(item)) {
    return std::vector<PointPtr>{trace->firstCorner(), trace->lastCorner()};
  }
  if (auto* via = dynamic_cast<Via*>(item)) return std::vector<PointPtr>{via->getCenter()};
  return std::nullopt;
}

bool ConductionArea::isPinCandidate(searchtree::SearchTreeObject* object) const {
  auto* pin = dynamic_cast<Pin*>(object);
  return pin != nullptr && pin->sharesNet(*this) && pin->sharesLayer(*this);
}

bool ConductionArea::isContactInTile(searchtree::SearchTreeObject* object, const TileShape& tile) {
  if (isPinCandidate(object)) return overlapsTile(*dynamic_cast<Pin*>(object), tile);
  std::optional<std::vector<PointPtr>> points = contactPoints(object);
  if (points) {
    for (const PointPtr& point : *points) {
      if (tile.contains(*point)) return true;
    }
  }
  return false;
}

bool ConductionArea::overlapsTile(DrillItem& drillItem, const TileShape& tile) {
  TileShapePtr drillShape =
      drillItem.getTreeShapeOnLayer(board->searchTreeManager->getDefaultTree(), getLayer());
  return drillShape && tile.intersection(*drillShape)->dimension() == 2;
}

bool ConductionArea::overlapsCopperOf(DrillItem& drillItem) {
  if (!isPinCandidate(&drillItem)) return false;
  searchtree::ShapeSearchTree& defaultTree = board->searchTreeManager->getDefaultTree();
  TileShapePtr drillShape = drillItem.getTreeShapeOnLayer(defaultTree, getLayer());
  if (!drillShape) return false;
  if (getSearchTreeEntries(defaultTree) == nullptr) {
    for (int i = 0; i < tileShapeCount(); i++) {
      if (getTileShape(i)->intersection(*drillShape)->dimension() == 2) return true;
    }
    return false;
  }
  std::vector<datastructures::ShapeTree::TreeEntry> entries;
  defaultTree.overlappingTreeEntries(drillShape.get(), getLayer(), entries);
  for (const datastructures::ShapeTree::TreeEntry& entry : entries) {
    if (entry.object == static_cast<datastructures::ShapeTree::Storable*>(this) &&
        getTreeShape(defaultTree, entry.shapeIndexInObject)->intersection(*drillShape)->dimension() ==
            2) {
      return true;
    }
  }
  return false;
}

bool ConductionArea::coversAllPlanesOfNet(const ItemSet& connectedSet,
                                          const ItemSet& unconnectedSet, int netNo) {
  bool onPlane = false;
  bool hasPin = false;
  for (Item* item : connectedSet) {
    auto* ca = dynamic_cast<ConductionArea*>(item);
    if (ca != nullptr && !ca->isFractured()) {
      onPlane = true;
    } else if (dynamic_cast<Pin*>(item) != nullptr) {
      hasPin = true;
    }
  }
  if (!onPlane) return false;
  if (!hasPin) return true;
  for (Item* item : unconnectedSet) {
    auto* ca = dynamic_cast<ConductionArea*>(item);
    if (ca != nullptr && !ca->isFloatingFragment(netNo)) return false;
  }
  for (Item* item : connectedSet) {
    auto* ca = dynamic_cast<ConductionArea*>(item);
    if (ca != nullptr && ca->hasUnreachedPinIsland(connectedSet)) return false;
  }
  return true;
}

bool ConductionArea::isFloatingFragment(int netNo) {
  if (isFractured()) return !hasPinOnAnyIsland(netNo);
  return !reachesPinOfNet(netNo);
}

bool ConductionArea::hasPinOnAnyIsland(int netNo) {
  Grid::PlaneFractureResultPtr res = getFractureResult();
  if (!res || !res->isFractured) return false;
  for (const auto& [islandId, island] : res->islandItems) {
    for (Item* item : island) {
      if (dynamic_cast<Pin*>(item) != nullptr && (netNo <= 0 || item->containsNet(netNo))) {
        return true;
      }
    }
  }
  return false;
}

bool ConductionArea::hasUnreachedPinIsland(const ItemSet& connectedSet) {
  Grid::PlaneFractureResultPtr res = getFractureResult();
  if (!res || !res->isFractured) return false;
  for (const auto& [islandId, island] : res->islandItems) {
    for (Item* item : island) {
      if (dynamic_cast<Pin*>(item) != nullptr && connectedSet.count(item) == 0) return true;
    }
  }
  return false;
}

bool ConductionArea::reachesPinOfNet(int netNo) {
  for (Item* item : getConnectedSet(netNo)) {
    if (dynamic_cast<Pin*>(item) != nullptr) return true;
  }
  return false;
}

void ConductionArea::collectPinsOnFracturedIslands(std::list<Pin*>& out) {
  Grid::PlaneFractureResultPtr res = getFractureResult();
  if (!res || !res->isFractured) return;
  for (const auto& [islandId, island] : res->islandItems) {
    for (Item* item : island) {
      if (auto* pin = dynamic_cast<Pin*>(item)) {
        out.push_back(pin);
        break;
      }
    }
  }
}

bool ConductionArea::isFractured() {
  Grid::PlaneFractureResultPtr res = getFractureResult();
  return res && res->isFractured;
}

ConductionArea::Grid::PlaneFractureResultPtr ConductionArea::getFractureResult() {
  if (board == nullptr) return nullptr;
  int currentRevision = board->getRevision();
  long long currentNetAssignmentStamp = board->getNetAssignmentChangeCount();
  if (cachedFractureResult_ && cachedNetAssignmentStamp_ == currentNetAssignmentStamp) {
    if (cachedFractureRevision_ == currentRevision) return cachedFractureResult_;
    const IntBoxPtr& dependencyBox = cachedFractureResult_->dependencyBox;
    if (dependencyBox && !board->changedSince(cachedFractureRevision_, getLayer(), *dependencyBox)) {
      cachedFractureRevision_ = currentRevision;
      return cachedFractureResult_;
    }
  }
  if (!fractureMemo_) fractureMemo_ = std::make_shared<Grid::FractureMemo>();
  Grid connectivityGrid;
  ItemSet contacts = getNormalContacts();
  std::vector<Item*> contactList(contacts.begin(), contacts.end());
  cachedFractureResult_ =
      connectivityGrid.evaluateFracture(*this, *board, contactList, fractureMemo_.get());
  cachedFractureRevision_ = currentRevision;
  cachedNetAssignmentStamp_ = currentNetAssignmentStamp;
  return cachedFractureResult_;
}

void ConductionArea::getConnectedSetRecu(ItemSet& result, int netNumber, bool stopAtPlane) {
  if (board == nullptr) {
    ObstacleArea::getConnectedSetRecu(result, netNumber, stopAtPlane);
    return;
  }
  Grid::PlaneFractureResultPtr fractureResult = getFractureResult();
  if (!fractureResult || !fractureResult->isFractured) {
    ObstacleArea::getConnectedSetRecu(result, netNumber, stopAtPlane);
    return;
  }
  // Java HashSet<Integer>: small non-negative keys iterate in ascending order.
  std::set<int> reachedIslands;
  for (Item* resItem : result) {
    if (resItem != this && resItem->sharesNet(*this) && resItem->sharesLayer(*this)) {
      for (const auto& [islandId, members] : fractureResult->islandItems) {
        if (listContains(members, resItem)) reachedIslands.insert(islandId);
      }
    }
  }
  if (reachedIslands.empty()) reachedIslands.insert(0);
  for (int islandId : reachedIslands) {
    auto it = fractureResult->islandItems.find(islandId);
    if (it == fractureResult->islandItems.end()) continue;
    for (Item* item : it->second) {
      if (item != this && (netNumber <= 0 || item->containsNet(netNumber))) {
        if (result.insert(item).second) item->getConnectedSetRecu(result, netNumber, stopAtPlane);
      }
    }
  }
}

bool ConductionArea::touchesEndOf(Trace& trace, bool first) {
  Grid::PlaneFractureResultPtr fractureResult = getFractureResult();
  if (!fractureResult) return true;
  std::optional<std::vector<int>> islands = fractureResult->endIslands(&trace, first);
  return !islands || !islands->empty();
}

bool ConductionArea::joinsEndsOf(Trace& trace) {
  Grid::PlaneFractureResultPtr fractureResult = getFractureResult();
  if (!fractureResult || !fractureResult->isFractured) return true;
  std::optional<std::vector<int>> first = fractureResult->endIslands(&trace, true);
  std::optional<std::vector<int>> last = fractureResult->endIslands(&trace, false);
  if (!first || !last) return true;
  for (int a : *first) {
    for (int b : *last) {
      if (a == b) return true;
    }
  }
  return false;
}

void ConductionArea::addLaterReachedIslands(ItemSet& result, int netNumber, bool stopAtPlane) {
  bool changed = true;
  while (changed) {
    changed = false;
    std::vector<ConductionArea*> fractured;
    for (Item* item : result) {
      auto* ca = dynamic_cast<ConductionArea*>(item);
      if (ca != nullptr && ca->board != nullptr && ca->isFractured()) fractured.push_back(ca);
    }
    for (ConductionArea* ca : fractured) {
      Grid::PlaneFractureResultPtr fractureResult = ca->getFractureResult();
      for (const auto& [islandId, island] : fractureResult->islandItems) {
        bool reached = false;
        for (Item* item : island) {
          if (item != ca && result.count(item) > 0) {
            reached = true;
            break;
          }
        }
        if (!reached) continue;
        for (Item* item : island) {
          if (item != ca && (netNumber <= 0 || item->containsNet(netNumber)) &&
              result.insert(item).second) {
            item->getConnectedSetRecu(result, netNumber, stopAtPlane);
            changed = true;
          }
        }
      }
    }
  }
}

bool ConductionArea::isCycleRecu(ItemSet& visitedItems, Item* searchItem, Item* comeFromItem,
                                 bool ignoreAreas) {
  if (ignoreAreas) return false;
  if (board == nullptr) {
    return ObstacleArea::isCycleRecu(visitedItems, searchItem, comeFromItem, ignoreAreas);
  }
  Grid::PlaneFractureResultPtr fractureResult = getFractureResult();
  if (!fractureResult || !fractureResult->isFractured) {
    return ObstacleArea::isCycleRecu(visitedItems, searchItem, comeFromItem, ignoreAreas);
  }
  std::optional<std::set<int>> fromIslands;
  if (comeFromItem != nullptr) {
    std::optional<std::vector<int>> startIslands;
    if (comeFromItem == searchItem) startIslands = fractureResult->endIslands(comeFromItem, true);
    if (startIslands) {
      fromIslands = std::set<int>(startIslands->begin(), startIslands->end());
      for (int island : fractureResult->endIslands(comeFromItem, false).value_or(std::vector<int>{})) {
        if (fromIslands->count(island) > 0) return true;
      }
    } else {
      for (const auto& [islandId, members] : fractureResult->islandItems) {
        if (listContains(members, comeFromItem)) {
          if (!fromIslands) fromIslands = std::set<int>();
          fromIslands->insert(islandId);
        }
      }
      if (!fromIslands && fractureResult->traceEndIslands.count(comeFromItem) > 0) return false;
    }
  }
  ItemSet contactList = getNormalContacts();
  for (Item* currentContact : contactList) {
    if (currentContact == comeFromItem) continue;
    if (fromIslands) {
      bool onSameIsland = false;
      for (int island : *fromIslands) {
        auto it = fractureResult->islandItems.find(island);
        if (it != fractureResult->islandItems.end() && listContains(it->second, currentContact)) {
          onSameIsland = true;
          break;
        }
      }
      if (!onSameIsland) continue;
    }
    if (currentContact == searchItem) return true;
    if (visitedItems.insert(currentContact).second &&
        currentContact->isCycleRecu(visitedItems, searchItem, this, ignoreAreas)) {
      return true;
    }
  }
  return false;
}

TileShapePtr ConductionArea::getTraceConnectionShape(const searchtree::ShapeSearchTree& tree,
                                                     int index) {
  if (index < 0 || index >= treeShapeCount(tree)) {
    logger::warn("ConductionArea.get_trace_connection_shape index out of range");
    return nullptr;
  }
  return getTreeShape(tree, index);
}

std::vector<PointPtr> ConductionArea::getRatsnestCorners() {
  std::vector<FloatPoint> corners = getArea()->cornerApproxArr();
  std::vector<PointPtr> result;
  result.reserve(corners.size());
  for (const FloatPoint& corner : corners) result.push_back(corner.round());
  return result;
}

bool ConductionArea::isObstacle(const Item& other) const {
  return isObstacle_ && ObstacleArea::isObstacle(other);
}

void ConductionArea::setIsObstacle(bool value) {
  if (isObstacle_ != value) {
    isObstacle_ = value;
    clearDerivedData();
  }
}

bool ConductionArea::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::CONDUCTION);
}

}  // namespace freerouting::board::model::items
