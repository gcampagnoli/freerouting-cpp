// Port of app.freerouting.board.searchtree.ShapeSearchTree (+ 45 / 90 degree subclasses)

#include "freerouting/FastCast.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::board::searchtree {

using namespace geometry::planar;
using datastructures::ReentrantReadWriteLock;
using model::items::DrillItem;
using model::items::Item;
using model::items::ObstacleArea;
using model::items::Pin;
using model::structure::AngleRestriction;
using model::structure::BoardOutline;
using model::trace::PolylineTrace;
using logger = freerouting::logger::FRLogger;

namespace {

void sortLeaves(std::vector<datastructures::ShapeTree::Leaf*>& leaves, size_t count) {
  std::stable_sort(leaves.begin(), leaves.begin() + static_cast<std::ptrdiff_t>(count),
                   [](const auto* a, const auto* b) { return a->compareTo(*b) < 0; });
}

SearchTreeObject* asObject(datastructures::ShapeTree::Storable* storable) {
  return fastCast<SearchTreeObject>(storable);
}

IntOctagonPtr boundingOctagonOf(const ConvexShape* shape) {
  auto* tile = fastCast<const TileShape>(shape);
  return tile != nullptr ? tile->boundingOctagon() : nullptr;
}

TileShapePtr enlargeTile(const TileShape& shape, double offset) {
  return as<TileShape>(shape.enlarge(offset));
}

}  // namespace

ShapeSearchTree::ShapeSearchTree(const ShapeBoundingDirections& directions,
                                 facade::BasicBoard* board, int compensatedClearanceClassNo)
    : MinAreaTree(directions),
      compensatedClearanceClassNo(compensatedClearanceClassNo),
      board(board) {
  key = getKey(*this, directions, compensatedClearanceClassNo);
}

std::string ShapeSearchTree::getKey(const ShapeSearchTree& searchTree,
                                    const ShapeBoundingDirections& directions, int clearanceClass) {
  std::string dirName =
      dynamic_cast<const OrthogonalBoundingDirections*>(&directions) != nullptr
          ? "Orthogonal"
          : "FortyfiveDegree";
  return searchTree.className() + "_" + dirName + "_cc" + std::to_string(clearanceClass);
}

int ShapeSearchTree::clearanceCompensationValue(int clearanceClassIndex, int layer) const {
  if (clearanceClassIndex <= 0) return 0;
  int result = board->rules->clearanceMatrix.getValue(clearanceClassIndex,
                                                      compensatedClearanceClassNo, layer, false) -
               board->rules->clearanceMatrix.clearanceCompensationValue(
                   compensatedClearanceClassNo, layer);
  return std::max(result, 0);
}

int ShapeSearchTree::additionalClearance(int firstClass, int secondClass, int layer) const {
  if (!isClearanceCompensationUsed()) return board->clearanceValue(firstClass, secondClass, layer);
  int clearance = board->rules->clearanceMatrix.getValue(firstClass, secondClass, layer, false);
  return std::max(0, clearance - clearanceCompensationValue(firstClass, layer) -
                         clearanceCompensationValue(secondClass, layer));
}

// ------------------------------------------------------------------------------------------
// entry maintenance
// ------------------------------------------------------------------------------------------

void ShapeSearchTree::changeEntries(PolylineTrace& obj, const Polyline& newPolyline,
                                    int keepAtStartCount, int keepAtEndCount) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  int compensatedHalfWidth =
      obj.getHalfWidth() + clearanceCompensationValue(obj.clearanceClassIndex(), obj.getLayer());
  TileShapes changedShapes =
      offsetShapes(newPolyline, compensatedHalfWidth, keepAtStartCount,
                   static_cast<int>(newPolyline.lines.size()) - 1 - keepAtEndCount);
  int oldShapeCount = obj.treeShapeCount(*this);
  int newShapeCount = static_cast<int>(changedShapes.size()) + keepAtStartCount + keepAtEndCount;
  std::vector<LeafPtr> newLeafArr(static_cast<size_t>(newShapeCount));
  TileShapes newPrecalculatedTreeShapes(static_cast<size_t>(newShapeCount));
  std::vector<LeafPtr> oldEntries = *obj.getSearchTreeEntries(*this);
  for (int i = 0; i < keepAtStartCount; i++) {
    newLeafArr[static_cast<size_t>(i)] = oldEntries[static_cast<size_t>(i)];
    newPrecalculatedTreeShapes[static_cast<size_t>(i)] = obj.getTreeShape(*this, i);
  }
  for (int i = keepAtStartCount; i < oldShapeCount - keepAtEndCount; i++) {
    removeLeaf(oldEntries[static_cast<size_t>(i)].get());
  }
  for (int i = 0; i < keepAtEndCount; i++) {
    int newIndex = newShapeCount - keepAtEndCount + i;
    int oldIndex = oldShapeCount - keepAtEndCount + i;
    newLeafArr[static_cast<size_t>(newIndex)] = oldEntries[static_cast<size_t>(oldIndex)];
    newLeafArr[static_cast<size_t>(newIndex)]->shapeIndexInObject = newIndex;
    newPrecalculatedTreeShapes[static_cast<size_t>(newIndex)] = obj.getTreeShape(*this, oldIndex);
  }
  std::copy(changedShapes.begin(), changedShapes.end(),
            newPrecalculatedTreeShapes.begin() + keepAtStartCount);
  obj.setPrecalculatedTreeShapes(std::move(newPrecalculatedTreeShapes), *this);
  for (int i = keepAtStartCount; i < newShapeCount - keepAtEndCount; i++) {
    newLeafArr[static_cast<size_t>(i)] = insert(obj, i);
  }
  obj.setSearchTreeEntries(std::move(newLeafArr), *this);
}

void ShapeSearchTree::mergeEntriesInFront(PolylineTrace& fromTrace, PolylineTrace& toTrace,
                                          const Polyline& joinedPolyline, int fromEntryNo,
                                          int toEntryNo) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  bool changeOrder = fromTrace.firstCorner()->equals(*toTrace.firstCorner());
  int fromShapeCountMinus1 = fromTrace.tileShapeCount() - 1;
  int removeNo = changeOrder ? 0 : fromShapeCountMinus1;
  std::vector<LeafPtr> fromTraceEntries = *fromTrace.getSearchTreeEntries(*this);
  std::vector<LeafPtr> toTraceEntries = *toTrace.getSearchTreeEntries(*this);
  removeLeaf(fromTraceEntries[static_cast<size_t>(removeNo)].get());
  removeLeaf(toTraceEntries[0].get());
  TileShapes linkShapes = offsetShapes(
      joinedPolyline,
      toTrace.getHalfWidth() +
          clearanceCompensationValue(toTrace.clearanceClassIndex(), toTrace.getLayer()),
      fromEntryNo, toEntryNo);
  int linkCount = static_cast<int>(linkShapes.size());
  int newShapeCount =
      static_cast<int>(fromTraceEntries.size()) + linkCount + static_cast<int>(toTraceEntries.size()) - 2;
  std::vector<LeafPtr> newLeafArr(static_cast<size_t>(newShapeCount));
  int oldToShapeCount = static_cast<int>(toTraceEntries.size());
  TileShapes newPrecalculatedTreeShapes(static_cast<size_t>(newShapeCount));
  for (int i = 0; i < fromShapeCountMinus1; i++) {
    int fromNo = changeOrder ? fromShapeCountMinus1 - i : i;
    newPrecalculatedTreeShapes[static_cast<size_t>(i)] = fromTrace.getTreeShape(*this, fromNo);
    newLeafArr[static_cast<size_t>(i)] = fromTraceEntries[static_cast<size_t>(fromNo)];
    newLeafArr[static_cast<size_t>(i)]->object = &toTrace;
    newLeafArr[static_cast<size_t>(i)]->shapeIndexInObject = i;
  }
  for (int i = 1; i < oldToShapeCount; i++) {
    int currentInd = fromShapeCountMinus1 + linkCount + i - 1;
    newPrecalculatedTreeShapes[static_cast<size_t>(currentInd)] = toTrace.getTreeShape(*this, i);
    newLeafArr[static_cast<size_t>(currentInd)] = toTraceEntries[static_cast<size_t>(i)];
    newLeafArr[static_cast<size_t>(currentInd)]->shapeIndexInObject = currentInd;
  }
  for (int i = 0; i < linkCount; i++) {
    newPrecalculatedTreeShapes[static_cast<size_t>(fromShapeCountMinus1 + i)] =
        linkShapes[static_cast<size_t>(i)];
  }
  toTrace.setPrecalculatedTreeShapes(std::move(newPrecalculatedTreeShapes), *this);
  for (int i = 0; i < linkCount; i++) {
    int currentInd = fromShapeCountMinus1 + i;
    newLeafArr[static_cast<size_t>(currentInd)] = insert(toTrace, currentInd);
  }
  toTrace.setSearchTreeEntries(std::move(newLeafArr), *this);
}

void ShapeSearchTree::mergeEntriesAtEnd(PolylineTrace& fromTrace, PolylineTrace& toTrace,
                                        const Polyline& joinedPolyline, int fromEntryNo,
                                        int toEntryNo) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  bool changeOrder = fromTrace.lastCorner()->equals(*toTrace.lastCorner());
  std::vector<LeafPtr> fromTraceEntries = *fromTrace.getSearchTreeEntries(*this);
  std::vector<LeafPtr> toTraceEntries = *toTrace.getSearchTreeEntries(*this);
  int toShapeCountMinus1 = toTrace.tileShapeCount() - 1;
  removeLeaf(toTraceEntries[static_cast<size_t>(toShapeCountMinus1)].get());
  int removeNo = changeOrder ? fromTrace.tileShapeCount() - 1 : 0;
  removeLeaf(fromTraceEntries[static_cast<size_t>(removeNo)].get());
  TileShapes linkShapes = offsetShapes(
      joinedPolyline,
      toTrace.getHalfWidth() +
          clearanceCompensationValue(toTrace.clearanceClassIndex(), toTrace.getLayer()),
      fromEntryNo, toEntryNo);
  int linkCount = static_cast<int>(linkShapes.size());
  int fromCount = static_cast<int>(fromTraceEntries.size());
  int newShapeCount = fromCount + linkCount + static_cast<int>(toTraceEntries.size()) - 2;
  std::vector<LeafPtr> newLeafArr(static_cast<size_t>(newShapeCount));
  TileShapes newPrecalculatedTreeShapes(static_cast<size_t>(newShapeCount));
  for (int i = 0; i < toShapeCountMinus1; i++) {
    newPrecalculatedTreeShapes[static_cast<size_t>(i)] = toTrace.getTreeShape(*this, i);
    newLeafArr[static_cast<size_t>(i)] = toTraceEntries[static_cast<size_t>(i)];
  }
  for (int i = 1; i < fromCount; i++) {
    int currentInd = toShapeCountMinus1 + linkCount + i - 1;
    int fromNo = changeOrder ? fromCount - i - 1 : i;
    newPrecalculatedTreeShapes[static_cast<size_t>(currentInd)] =
        fromTrace.getTreeShape(*this, fromNo);
    newLeafArr[static_cast<size_t>(currentInd)] = fromTraceEntries[static_cast<size_t>(fromNo)];
    newLeafArr[static_cast<size_t>(currentInd)]->object = &toTrace;
    newLeafArr[static_cast<size_t>(currentInd)]->shapeIndexInObject = currentInd;
  }
  for (int i = 0; i < linkCount; i++) {
    newPrecalculatedTreeShapes[static_cast<size_t>(toShapeCountMinus1 + i)] =
        linkShapes[static_cast<size_t>(i)];
  }
  toTrace.setPrecalculatedTreeShapes(std::move(newPrecalculatedTreeShapes), *this);
  for (int i = 0; i < linkCount; i++) {
    int currentInd = toShapeCountMinus1 + i;
    newLeafArr[static_cast<size_t>(currentInd)] = insert(toTrace, currentInd);
  }
  toTrace.setSearchTreeEntries(std::move(newLeafArr), *this);
}

void ShapeSearchTree::reuseEntriesAfterCutout(PolylineTrace& fromTrace, PolylineTrace& startPiece,
                                              PolylineTrace& endPiece) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  std::vector<LeafPtr> startPieceLeafArr(startPiece.polyline()->lines.size() - 2);
  std::vector<LeafPtr>& fromTraceEntries = *fromTrace.getSearchTreeEntries(*this);
  int startCount = static_cast<int>(startPieceLeafArr.size());
  for (int i = 0; i < startCount - 1; i++) {
    startPieceLeafArr[static_cast<size_t>(i)] = fromTraceEntries[static_cast<size_t>(i)];
    startPieceLeafArr[static_cast<size_t>(i)]->object = &startPiece;
    startPieceLeafArr[static_cast<size_t>(i)]->shapeIndexInObject = i;
    fromTraceEntries[static_cast<size_t>(i)] = nullptr;
  }
  startPieceLeafArr[static_cast<size_t>(startCount - 1)] = insert(startPiece, startCount - 1);
  std::vector<LeafPtr> endPieceLeafArr(endPiece.polyline()->lines.size() - 2);
  int endCount = static_cast<int>(endPieceLeafArr.size());
  endPieceLeafArr[0] = insert(endPiece, 0);
  for (int i = 1; i < endCount; i++) {
    int fromIndex = static_cast<int>(fromTraceEntries.size()) - endCount + i;
    endPieceLeafArr[static_cast<size_t>(i)] = fromTraceEntries[static_cast<size_t>(fromIndex)];
    endPieceLeafArr[static_cast<size_t>(i)]->object = &endPiece;
    endPieceLeafArr[static_cast<size_t>(i)]->shapeIndexInObject = i;
    fromTraceEntries[static_cast<size_t>(fromIndex)] = nullptr;
  }
  startPiece.setSearchTreeEntries(std::move(startPieceLeafArr), *this);
  endPiece.setSearchTreeEntries(std::move(endPieceLeafArr), *this);
}

// ------------------------------------------------------------------------------------------
// overlap queries
// ------------------------------------------------------------------------------------------

void ShapeSearchTree::overlappingObjects(const ConvexShape* shape, int layer,
                                         const std::vector<int>& ignoreNetNos,
                                         ObjectSet* obstacles) const {
  std::vector<TreeEntry> treeEntries;
  {
    ReentrantReadWriteLock::ReadGuard lock(treeLock());
    // The target is an ordered set: leaf order does not matter.
    overlappingTreeEntriesUnlocked(shape, layer, ignoreNetNos, treeEntries, nullptr, false);
  }
  if (obstacles != nullptr) {
    for (const auto& entry : treeEntries) obstacles->insert(asObject(entry.object));
  }
}

ObjectSet ShapeSearchTree::overlappingObjects(
    const ConvexShape* shape, int layer,
    const std::function<bool(SearchTreeObject*)>& accept) const {
  ObjectSet result;
  RegularTileShapePtr bounds = shape == nullptr ? nullptr : shape->boundingShape(boundingDirections_);
  if (!bounds) {
    logger::warn("ShapeSearchTree.overlaps: shape not bounded");
    return result;
  }
  bool is45Degree = fastCast<const IntOctagon>(shape) != nullptr;
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  std::vector<Leaf*> leaves;
  collectOverlapsUnlocked(*bounds, leaves, layerBit(layer));  // same leaves after the layer test
  for (Leaf* currentLeaf : leaves) {
    SearchTreeObject* currentObject = asObject(currentLeaf->object);
    int shapeIndex = currentLeaf->shapeIndexInObject;
    if ((layer >= 0 && currentObject->shapeLayer(shapeIndex) != layer) ||
        result.count(currentObject) > 0 || !accept(currentObject)) {
      continue;
    }
    TileShapePtr currentShape = currentObject->getTreeShape(*this, shapeIndex);
    if ((is45Degree && fastCast<const IntOctagon>(currentShape.get()) != nullptr) ||
        currentShape->intersects(*shape)) {
      result.insert(currentObject);
    }
  }
  return result;
}

ObjectSet ShapeSearchTree::overlappingObjects(const ConvexShape* shape, int layer) const {
  ObjectSet result;
  overlappingObjects(shape, layer, {}, &result);
  return result;
}

std::optional<ObjectSet> ShapeSearchTree::overlappingObjectsWithPointIn(
    Item& area, int layer,
    const std::function<std::optional<std::vector<PointPtr>>(SearchTreeObject*)>& points,
    const std::function<bool(SearchTreeObject*)>& byShape) {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  std::vector<LeafPtr>* areaLeaves = area.getSearchTreeEntries(*this);
  if (areaLeaves == nullptr) return std::nullopt;
  RegularTileShapePtr areaBounds;
  for (const auto& areaLeaf : *areaLeaves) {
    if (areaLeaf) {
      areaBounds = !areaBounds ? areaLeaf->boundingShape
                               : areaBounds->unionWith(*areaLeaf->boundingShape);
    }
  }
  ObjectSet result;
  if (!areaBounds) return result;
  std::vector<Leaf*> leaves;
  std::vector<Leaf*> pointLeaves;
  collectOverlapsUnlocked(*areaBounds, leaves);
  SearchTreeObject* areaObject = &area;
  for (Leaf* currentLeaf : leaves) {
    SearchTreeObject* currentObject = asObject(currentLeaf->object);
    int shapeIndex = currentLeaf->shapeIndexInObject;
    if ((layer >= 0 && currentObject->shapeLayer(shapeIndex) != layer) ||
        result.count(currentObject) > 0) {
      continue;
    }
    if (byShape(currentObject)) {
      TileShapePtr objectShape = currentObject->getTreeShape(*this, shapeIndex);
      pointLeaves.clear();
      collectOverlapsUnlocked(*currentLeaf->boundingShape, pointLeaves);
      for (Leaf* areaLeaf : pointLeaves) {
        if (asObject(areaLeaf->object) == areaObject &&
            area.getTreeShape(*this, areaLeaf->shapeIndexInObject)
                    ->intersection(*objectShape)
                    ->dimension() == 2) {
          result.insert(currentObject);
          break;
        }
      }
      continue;
    }
    std::optional<std::vector<PointPtr>> objectPoints = points(currentObject);
    if (!objectPoints) continue;
    TileShapePtr leafShape;
    bool found = false;
    for (const PointPtr& point : *objectPoints) {
      pointLeaves.clear();
      collectOverlapsUnlocked(*point->surroundingBox()->boundingShape(boundingDirections_),
                              pointLeaves);
      for (Leaf* areaLeaf : pointLeaves) {
        if (asObject(areaLeaf->object) != areaObject ||
            !currentLeaf->boundingShape->intersects(*areaLeaf->boundingShape)) {
          continue;
        }
        TileShapePtr areaShape = area.getTreeShape(*this, areaLeaf->shapeIndexInObject);
        if (!areaShape->contains(*point)) continue;
        if (!leafShape) leafShape = currentObject->getTreeShape(*this, shapeIndex);
        if ((fastCast<const IntOctagon>(areaShape.get()) != nullptr &&
             fastCast<const IntOctagon>(leafShape.get()) != nullptr) ||
            leafShape->intersects(*areaShape)) {
          result.insert(currentObject);
          found = true;
          break;
        }
      }
      if (found) break;
    }
  }
  return result;
}

void ShapeSearchTree::overlappingTreeEntries(const ConvexShape* shape, int layer,
                                             std::vector<TreeEntry>& treeEntries) const {
  overlappingTreeEntries(shape, layer, {}, treeEntries);
}

void ShapeSearchTree::overlappingTreeEntries(const ConvexShape* shape, int layer,
                                             const std::vector<int>& ignoreNetNos,
                                             std::vector<TreeEntry>& treeEntries) const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  overlappingTreeEntriesUnlocked(shape, layer, ignoreNetNos, treeEntries, nullptr, true);
}

void ShapeSearchTree::overlappingTreeEntriesUnlocked(const ConvexShape* shape, int layer,
                                                     const std::vector<int>& ignoreNetNos,
                                                     std::vector<TreeEntry>& treeEntries,
                                                     const Item* obstaclesOf,
                                                     bool inLeafOrder) const {
  if (shape == nullptr) return;
  RegularTileShapePtr bounds = shape->boundingShape(boundingDirections_);
  if (!bounds) {
    logger::warn("ShapeSearchTree.overlaps: shape not bounded");
    return;
  }
  std::vector<Leaf*> tmpList;
  bool is45Degree = fastCast<const IntOctagon>(shape) != nullptr;
  collectOverlapsUnlocked(*bounds, tmpList, layerBit(layer));  // same leaves after the layer test
  size_t keptCount = 0;
  for (size_t leafIndex = 0; leafIndex < tmpList.size(); leafIndex++) {
    Leaf* currentLeaf = tmpList[leafIndex];
    SearchTreeObject* currentObject = asObject(currentLeaf->object);
    int shapeIndex = currentLeaf->shapeIndexInObject;
    bool ignoreObject = layer >= 0 && currentObject->shapeLayer(shapeIndex) != layer;
    if (!ignoreObject) {
      for (int netNo : ignoreNetNos) {
        if (!currentObject->isObstacle(netNo)) ignoreObject = true;
      }
    }
    if (!ignoreObject && obstaclesOf != nullptr) {
      auto* currentItem = fastCast<Item>(currentObject);
      if (currentItem == nullptr || currentItem == obstaclesOf ||
          !currentItem->isObstacle(*obstaclesOf)) {
        ignoreObject = true;
      }
    }
    if (!ignoreObject) {
      TileShapePtr currentShape = currentObject->getTreeShape(*this, shapeIndex);
      bool addItem;
      if (is45Degree && fastCast<const IntOctagon>(currentShape.get()) != nullptr) {
        addItem = true;
      } else {
        addItem = currentShape->intersects(*shape);
      }
      if (addItem) tmpList[keptCount++] = currentLeaf;
    }
  }
  if (inLeafOrder) sortLeaves(tmpList, keptCount);
  for (size_t i = 0; i < keptCount; i++) {
    treeEntries.push_back(TreeEntry{tmpList[i]->object, tmpList[i]->shapeIndexInObject});
  }
}

void ShapeSearchTree::overlappingTreeEntriesWithClearanceExact(
    const ConvexShape* shape, int layer, const std::vector<int>& ignoreNetNos,
    int clearanceClassIndex, std::vector<TreeEntry>& obstacleEntries,
    const Shape* exactShape) const {
  overlappingTreeEntriesWithClearance(shape, layer, ignoreNetNos, clearanceClassIndex,
                                      obstacleEntries, nullptr, ExactCopper::of(exactShape));
}

void ShapeSearchTree::overlappingTreeEntriesWithClearance(
    const ConvexShape* shape, int layer, const std::vector<int>& ignoreNetNos,
    int clearanceClassIndex, std::vector<TreeEntry>& obstacleEntries, const Item* obstaclesOf,
    ExactCopperPtr exactQuery) const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  if (isClearanceCompensationUsed() && clearanceClassIndex == compensatedClearanceClassNo) {
    overlappingTreeEntriesUnlocked(shape, layer, ignoreNetNos, obstacleEntries, obstaclesOf, true);
  } else {
    overlappingTreeEntriesWithClearanceUnlocked(shape, layer, ignoreNetNos, clearanceClassIndex,
                                                obstacleEntries, obstaclesOf, exactQuery);
  }
}

void ShapeSearchTree::overlappingTreeEntriesWithClearanceUnlocked(
    const ConvexShape* shape, int layer, const std::vector<int>& ignoreNetNos,
    int clearanceClassIndex, std::vector<TreeEntry>& obstacleEntries, const Item* obstaclesOf,
    const ExactCopperPtr& exactQuery) const {
  if (shape == nullptr) return;
  if (layer < 0) {
    for (int currentLayer = 0; currentLayer < board->layerStructure->count(); currentLayer++) {
      overlappingTreeEntriesWithClearanceUnlocked(shape, currentLayer, ignoreNetNos,
                                                  clearanceClassIndex, obstacleEntries,
                                                  obstaclesOf, exactQuery);
    }
    return;
  }
  const rules::ClearanceMatrix& clMatrix = board->rules->clearanceMatrix;
  RegularTileShapePtr bounds = shape->boundingShape(boundingDirections_);
  if (!bounds) {
    logger::warn("ShapeSearchTree.overlaps_with_clearance: shape is not bounded");
    bounds = board->getBoundingBox();
  }
  int maxClearance = static_cast<int>(1.2 * clMatrix.maxValue(clearanceClassIndex, layer));
  RegularTileShapePtr offsetBounds = as<RegularTileShape>(bounds->offset(maxClearance));

  struct EntrySortedByClearance {
    Leaf* leaf;
    int clearance;
  };
  std::vector<Leaf*> tmpList;
  std::vector<EntrySortedByClearance> sortedItems;
  collectOverlapsUnlocked(*offsetBounds, tmpList, layerBit(layer));  // same leaves after the layer test
  size_t keptCount = 0;
  for (size_t leafIndex = 0; leafIndex < tmpList.size(); leafIndex++) {
    Leaf* currentLeaf = tmpList[leafIndex];
    SearchTreeObject* currentObject = asObject(currentLeaf->object);
    int shapeIndex = currentLeaf->shapeIndexInObject;
    bool ignoreItem = layer >= 0 && currentObject->shapeLayer(shapeIndex) != layer;
    if (!ignoreItem) {
      for (int netNo : ignoreNetNos) {
        if (!currentObject->isObstacle(netNo)) ignoreItem = true;
      }
    }
    if (ignoreItem) continue;
    if (auto* currentItem = fastCast<Item>(currentObject)) {
      if (obstaclesOf != nullptr &&
          (currentItem == obstaclesOf || !currentItem->isObstacle(*obstaclesOf))) {
        continue;
      }
      int currentClearance =
          additionalClearance(clearanceClassIndex, currentItem->clearanceClassIndex(), layer);
      sortedItems.push_back({currentLeaf, currentClearance});
    } else if (obstaclesOf == nullptr &&
               currentObject->getTreeShape(*this, shapeIndex)->intersects(*shape)) {
      tmpList[keptCount++] = currentLeaf;
    }
  }
  sortLeaves(tmpList, keptCount);
  for (size_t i = 0; i < keptCount; i++) {
    obstacleEntries.push_back(TreeEntry{tmpList[i]->object, tmpList[i]->shapeIndexInObject});
  }
  std::stable_sort(sortedItems.begin(), sortedItems.end(),
                   [](const EntrySortedByClearance& a, const EntrySortedByClearance& b) {
                     if (a.clearance != b.clearance) return a.clearance < b.clearance;
                     return a.leaf->compareTo(*b.leaf) < 0;
                   });
  bool exactCopper = board != nullptr && board->rules && board->rules->isExactCopper();
  ExactCopperPtr queryCopper = exactQuery;
  bool queryCopperKnown = exactQuery != nullptr;
  int currentHalfClearance = 0;
  ConvexShapePtr ownedOffsetShape;
  const ConvexShape* currentOffsetShape = shape;
  IntOctagonPtr currentOffsetOctagon = boundingOctagonOf(currentOffsetShape);
  for (const auto& tmpEntry : sortedItems) {
    int tmpHalfClearance =
        isClearanceCompensationUsed() ? (tmpEntry.clearance + 1) / 2 : tmpEntry.clearance / 2;
    if (tmpHalfClearance != currentHalfClearance) {
      currentHalfClearance = tmpHalfClearance;
      ownedOffsetShape = as<ConvexShape>(shape->enlarge(currentHalfClearance));
      currentOffsetShape = ownedOffsetShape.get();
      currentOffsetOctagon = boundingOctagonOf(currentOffsetShape);
    }
    TileShapePtr tmpShape =
        tmpEntry.leaf->object->getTreeShape(*this, tmpEntry.leaf->shapeIndexInObject);
    if (enlargedSimplexApart(currentOffsetOctagon.get(), *tmpShape, currentHalfClearance)) {
      continue;
    }
    ConvexShapePtr tmpOffsetShape = as<ConvexShape>(tmpShape->enlarge(currentHalfClearance));
    if (!boundingOctagonsApart(*currentOffsetShape, *tmpOffsetShape) &&
        currentOffsetShape->intersects(*tmpOffsetShape) &&
        !(exactCopper &&
          copperApart(shape, exactQuery != nullptr, queryCopper, queryCopperKnown,
                      tmpEntry.leaf->object, tmpEntry.leaf->shapeIndexInObject, tmpShape,
                      tmpEntry.clearance))) {
      obstacleEntries.push_back(
          TreeEntry{tmpEntry.leaf->object, tmpEntry.leaf->shapeIndexInObject});
    }
  }
}

bool ShapeSearchTree::copperApart(const ConvexShape* queryShape, bool queryIsCopper,
                                  ExactCopperPtr& queryCopper, bool& queryCopperKnown,
                                  datastructures::ShapeTree::Storable* entryObject,
                                  int entryIndex, const TileShapePtr& entryTile,
                                  int clearance) const {
  SearchTreeObject* treeObject = asObject(entryObject);
  ExactCopperPtr entry = treeObject != nullptr ? exactCopperOf(treeObject, entryIndex) : nullptr;
  if (!entry) {
    if (!queryIsCopper) return false;
    entry = ExactCopper::of(entryTile.get());
  }
  if (!queryCopperKnown) {
    queryCopper = ExactCopper::of(queryShape);
    queryCopperKnown = true;
  }
  if (!entry || !queryCopper) return false;
  return ExactCopper::distance(*queryCopper, *entry) >= std::max(clearance, 1);
}

ExactCopperPtr ShapeSearchTree::exactCopperOf(SearchTreeObject* treeObject, int index) const {
  auto* drillItem = dynamic_cast<DrillItem*>(treeObject);
  if (drillItem == nullptr || board == nullptr || index < 0 ||
      index >= drillItem->tileShapeCount()) {
    return nullptr;
  }
  TileShapePtr treeShape = drillItem->getTreeShape(*this, index);
  auto& cache = drillItem->exactCopperCache;
  if (treeShape && static_cast<size_t>(index) < cache.size() &&
      cache[static_cast<size_t>(index)].has_value() &&
      cache[static_cast<size_t>(index)]->treeShape == treeShape) {
    return cache[static_cast<size_t>(index)]->copper;
  }
  ShapePtr originalShape = drillItem->getShape(index);
  ShapePtr shape = originalShape;
  if (!shape) shape = drillHoleObstacle(*drillItem);
  ExactCopperPtr result;
  if (shape) {
    int layer = drillItem->shapeLayer(index);
    int grow = clearanceCompensationValue(drillItem->clearanceClassIndex(), layer) +
               drillHoleClearanceDelta(*drillItem, shape.get(), layer);
    std::optional<core::library::PadOval> oval;
    if (auto* pin = dynamic_cast<Pin*>(drillItem); pin != nullptr && shape == originalShape) {
      oval = pin->getPlacedOval(index);
    }
    result = oval ? ExactCopper::ofOval(*oval, grow) : ExactCopper::of(shape.get(), grow);
  }
  if (treeShape) {
    if (cache.size() != static_cast<size_t>(drillItem->tileShapeCount())) {
      cache.assign(static_cast<size_t>(drillItem->tileShapeCount()), std::nullopt);
    }
    cache[static_cast<size_t>(index)] = DrillItem::ExactCopperEntry{treeShape, result};
  }
  return result;
}

bool ShapeSearchTree::enlargedSimplexApart(const IntOctagon* queryOctagon,
                                           const TileShape& entryShape, int halfClearance) {
  auto* entrySimplex = fastCast<const Simplex>(&entryShape);
  if (queryOctagon == nullptr || entrySimplex == nullptr) return false;
  IntOctagonPtr entryOctagon = entrySimplex->boundingOctagon();
  return entryOctagon &&
         !entryOctagon->offset(halfClearance + ENLARGED_OCTAGON_MARGIN)->intersects(*queryOctagon);
}

bool ShapeSearchTree::boundingOctagonsApart(const ConvexShape& a, const ConvexShape& b) {
  if (fastCast<const Simplex>(&a) == nullptr && fastCast<const Simplex>(&b) == nullptr) {
    return false;
  }
  auto* tileA = fastCast<const TileShape>(&a);
  auto* tileB = fastCast<const TileShape>(&b);
  if (tileA == nullptr || tileB == nullptr) return false;
  IntOctagonPtr octagonA = tileA->boundingOctagon();
  IntOctagonPtr octagonB = tileB->boundingOctagon();
  return octagonA && octagonB && !octagonA->intersects(*octagonB);
}

std::vector<ShapeSearchTree::TreeEntry> ShapeSearchTree::overlappingTreeEntriesWithClearance(
    const ConvexShape* shape, int layer, const std::vector<int>& ignoreNetNos,
    int clearanceClassIndex, const Item* obstaclesOf, ExactCopperPtr exactQuery) const {
  std::vector<TreeEntry> result;
  overlappingTreeEntriesWithClearance(shape, layer, ignoreNetNos, clearanceClassIndex, result,
                                      obstaclesOf, std::move(exactQuery));
  return result;
}

void ShapeSearchTree::overlappingObjectsWithClearance(const ConvexShape* shape, int layer,
                                                      const std::vector<int>& ignoreNetNos,
                                                      int clearanceClassIndex,
                                                      ObjectSet& obstacles) const {
  std::vector<TreeEntry> treeEntries;
  overlappingTreeEntriesWithClearance(shape, layer, ignoreNetNos, clearanceClassIndex,
                                      treeEntries);
  for (const auto& entry : treeEntries) obstacles.insert(asObject(entry.object));
}

void ShapeSearchTree::overlappingItemsWithClearance(const ConvexShape* shape, int layer,
                                                    const std::vector<int>& ignoreNetNos,
                                                    int clearanceClassIndex, ItemSet& obstacles,
                                                    const Shape* exactShape) const {
  std::vector<TreeEntry> treeEntries;
  overlappingTreeEntriesWithClearanceExact(shape, layer, ignoreNetNos, clearanceClassIndex,
                                           treeEntries, exactShape);
  for (const auto& entry : treeEntries) {
    if (auto* item = fastCast<Item>(entry.object)) obstacles.insert(item);
  }
}

ShapeSearchTree::ItemSet ShapeSearchTree::overlappingItemsWithClearance(
    const ConvexShape* shape, int layer, const std::vector<int>& ignoreNetNos,
    int clearanceClassIndex, const Shape* exactShape) const {
  ItemSet result;
  overlappingItemsWithClearance(shape, layer, ignoreNetNos, clearanceClassIndex, result,
                                exactShape);
  return result;
}

// ------------------------------------------------------------------------------------------
// shape changes
// ------------------------------------------------------------------------------------------

void ShapeSearchTree::reduceTraceShapeAtTiePin(Pin& tiePin, PolylineTrace& trace) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  TileShapePtr pinShape = tiePin.getTreeShapeOnLayer(*this, trace.getLayer());
  FloatPoint compareCorner;
  int traceShapeNo;
  PointPtr center = tiePin.getCenter();
  if (trace.firstCorner()->equals(*center)) {
    traceShapeNo = 0;
    compareCorner = trace.polyline()->cornerApprox(1);
  } else if (trace.lastCorner()->equals(*center)) {
    traceShapeNo = trace.cornerCount() - 2;
    compareCorner = trace.polyline()->cornerApprox(trace.cornerCount() - 2);
  } else {
    return;
  }
  TileShapePtr traceShape = trace.getTreeShape(*this, traceShapeNo);
  TileShapePtr intersection = traceShape->intersection(*pinShape);
  if (intersection->dimension() < 2) return;
  std::vector<TileShapePtr> shapePieces = traceShape->cutout(*pinShape);
  TileShapePtr newTraceShape = Simplex::EMPTY();
  bool isEmpty = true;
  for (const auto& piece : shapePieces) {
    if (piece->dimension() == 2) {
      if (isEmpty || piece->contains(compareCorner)) {
        newTraceShape = piece;
        isEmpty = false;
      }
    }
  }
  changeItemShapeUnlocked(trace, traceShapeNo, newTraceShape);
}

void ShapeSearchTree::changeItemShape(Item& item, int shapeIndex, TileShapePtr newShape) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  changeItemShapeUnlocked(item, shapeIndex, std::move(newShape));
}

void ShapeSearchTree::changeItemShapeUnlocked(Item& item, int shapeIndex, TileShapePtr newShape) {
  std::vector<LeafPtr> oldEntries = *item.getSearchTreeEntries(*this);
  std::vector<LeafPtr> newLeafArr(oldEntries.size());
  TileShapes newPrecalculatedTreeShapes(oldEntries.size());
  removeLeaf(oldEntries[static_cast<size_t>(shapeIndex)].get());
  for (size_t i = 0; i < newPrecalculatedTreeShapes.size(); i++) {
    if (static_cast<int>(i) == shapeIndex) {
      newPrecalculatedTreeShapes[i] = newShape;
    } else {
      newPrecalculatedTreeShapes[i] = item.getTreeShape(*this, static_cast<int>(i));
      newLeafArr[i] = oldEntries[i];
    }
  }
  item.setPrecalculatedTreeShapes(std::move(newPrecalculatedTreeShapes), *this);
  newLeafArr[static_cast<size_t>(shapeIndex)] = insert(item, shapeIndex);
  item.setSearchTreeEntries(std::move(newLeafArr), *this);
}

// ------------------------------------------------------------------------------------------
// tree shapes
// ------------------------------------------------------------------------------------------

ShapeSearchTree::TileShapes ShapeSearchTree::calculateTreeShapes(DrillItem& drillItem) {
  if (board == nullptr) return {};
  TileShapes result(static_cast<size_t>(drillItem.tileShapeCount()));
  for (size_t i = 0; i < result.size(); i++) {
    int index = static_cast<int>(i);
    ShapePtr currentShape = drillItem.getShape(index);
    if (!currentShape) currentShape = drillHoleObstacle(drillItem);
    if (!currentShape) {
      result[i] = nullptr;
      continue;
    }
    TileShapePtr currentTileShape;
    AngleRestriction restriction = board->rules->getTraceAngleRestriction();
    if (restriction == AngleRestriction::NINETY_DEGREE) {
      currentTileShape = currentShape->boundingBox();
    } else if (restriction == AngleRestriction::FORTYFIVE_DEGREE) {
      currentTileShape = currentShape->boundingOctagon();
    } else {
      currentTileShape = currentShape->boundingTile();
    }
    int layer = drillItem.shapeLayer(index);
    int offsetWidth = clearanceCompensationValue(drillItem.clearanceClassIndex(), layer);
    offsetWidth += drillHoleClearanceDelta(drillItem, currentShape.get(), layer);
    if (!currentTileShape) {
      logger::warn("ShapeSearchTree.calculate_tree_shapes: shape is null");
    } else {
      currentTileShape = enlargeTile(*currentTileShape, offsetWidth);
    }
    result[i] = currentTileShape;
  }
  return result;
}

ShapeSearchTree::TileShapes ShapeSearchTree::calculateTreeShapes(ObstacleArea& obstacleArea) {
  if (board == nullptr) return {};
  std::optional<std::vector<TileShapePtr>> convexShapes = obstacleArea.splitToConvex();
  if (!convexShapes) return {};
  double maxTreeShapeWidth = 50000;
  if (board->communication->hostCadExists()) {
    maxTreeShapeWidth = std::min(
        500 * board->communication->getResolution(model::structure::Unit::MIL), maxTreeShapeWidth);
  }
  TileShapes treeShapeList;
  for (const auto& convexShape : *convexShapes) {
    int offsetWidth =
        clearanceCompensationValue(obstacleArea.clearanceClassIndex(), obstacleArea.getLayer());
    TileShapePtr currentConvexShape = enlargeTile(*convexShape, offsetWidth);
    for (auto& section : currentConvexShape->divideIntoSections(maxTreeShapeWidth)) {
      treeShapeList.push_back(std::move(section));
    }
  }
  return treeShapeList;
}

ShapeSearchTree::TileShapes ShapeSearchTree::calculateTreeShapes(BoardOutline& boardOutline) {
  if (board == nullptr) return {};
  TileShapes result;
  int layerCount = board->layerStructure->count();
  if (boardOutline.keepoutOutsideOutlineGenerated()) {
    const auto& convexShapes = boardOutline.getKeepoutTiles();
    if (!convexShapes) return {};
    for (int layerIndex = 0; layerIndex < layerCount; layerIndex++) {
      for (const auto& convexShape : *convexShapes) {
        int offsetWidth = clearanceCompensationValue(boardOutline.clearanceClassIndex(), layerIndex);
        result.push_back(enlargeTile(*convexShape, offsetWidth));
      }
    }
  } else {
    int lineCount = boardOutline.lineCount();
    result.reserve(static_cast<size_t>(boardOutline.tileShapeCount()));
    int halfWidth = boardOutline.getHalfWidth();
    for (int layerIndex = 0; layerIndex < layerCount; layerIndex++) {
      int cmpValue = clearanceCompensationValue(boardOutline.clearanceClassIndex(), layerIndex);
      for (int lineIndex = 0; lineIndex < lineCount; lineIndex++) {
        TileShapePtr lineShape = boardOutline.lineShape(lineIndex, halfWidth + cmpValue);
        for (auto& slice : boardOutline.splitLine(lineIndex, lineShape, halfWidth + cmpValue)) {
          result.push_back(std::move(slice));
        }
      }
    }
  }
  return result;
}

ShapeSearchTree::TileShapes ShapeSearchTree::calculateTreeShapes(PolylineTrace& trace) {
  if (board == nullptr) return {};
  int offsetWidth =
      trace.getHalfWidth() + clearanceCompensationValue(trace.clearanceClassIndex(), trace.getLayer());
  TileShapes result(static_cast<size_t>(trace.tileShapeCount()));
  for (size_t i = 0; i < result.size(); i++) {
    result[i] = offsetShape(*trace.polyline(), offsetWidth, static_cast<int>(i));
  }
  return result;
}

ShapePtr ShapeSearchTree::drillHoleObstacle(DrillItem& drillItem) const {
  if (board == nullptr || !board->rules || board->rules->getHoleClearance() <= 0 ||
      drillItem.getPadstack() == nullptr) {
    return nullptr;
  }
  double drillRadius = drillItem.getPadstack()->getDrillRadius();
  if (drillRadius <= 0) return nullptr;
  PointPtr center = drillItem.getCenter();
  IntPointPtr intCenter = as<IntPoint>(center);
  if (!intCenter) intCenter = center->toFloat().round();
  return Circle::make(intCenter, static_cast<int>(std::ceil(drillRadius)));
}

int ShapeSearchTree::drillHoleClearanceDelta(DrillItem& drillItem, const Shape* shape,
                                             int layer) const {
  if (board == nullptr || !board->rules) return 0;
  int holeClearance = board->rules->getHoleClearance();
  if (holeClearance <= 0 || shape == nullptr || drillItem.getPadstack() == nullptr) return 0;
  double drillRadius = drillItem.getPadstack()->getDrillRadius();
  if (drillRadius <= 0) return 0;
  double copperRadius;
  if (drillItem.getPadstack()->holeOnly) {
    copperRadius = drillRadius;
  } else {
    copperRadius = shape->borderDistance(drillItem.getCenter()->toFloat());
    if (copperRadius <= 0) {
      ConvexShapePtr padShape = drillItem.getPadstack()->getShape(layer);
      copperRadius = !padShape ? drillRadius : padShape->borderDistance(FloatPoint::ZERO());
    }
  }
  int clearanceClass = compensatedClearanceClassNo > 0 ? compensatedClearanceClassNo
                                                       : rules::BoardRules::defaultClearanceClass();
  int copperClearance = board->rules->clearanceMatrix.getValue(drillItem.clearanceClassIndex(),
                                                               clearanceClass, layer, false);
  return std::max(0, static_cast<int>(std::ceil(drillRadius + holeClearance +
                                                DRILL_HOLE_CLEARANCE_MARGIN - copperRadius -
                                                copperClearance)));
}

TileShapePtr ShapeSearchTree::offsetShape(const Polyline& polyline, int halfWidth, int no) const {
  return polyline.offsetShape(halfWidth, no);
}

ShapeSearchTree::TileShapes ShapeSearchTree::offsetShapes(const Polyline& polyline, int halfWidth,
                                                          int fromNo, int toNo) const {
  return polyline.offsetShapes(halfWidth, fromNo, toNo);
}

bool ShapeSearchTree::validateEntries(Item& item) const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  std::vector<LeafPtr>* currentTreeEntries = item.getSearchTreeEntries(*this);
  if (currentTreeEntries == nullptr) return false;
  for (size_t i = 0; i < currentTreeEntries->size(); i++) {
    const LeafPtr& currentLeaf = (*currentTreeEntries)[i];
    if (!currentLeaf || currentLeaf->shapeIndexInObject != static_cast<int>(i)) {
      logger::warn("tree entry inconsistent for Item");
      return false;
    }
  }
  return true;
}

// ------------------------------------------------------------------------------------------
// ShapeSearchTree45Degree
// ------------------------------------------------------------------------------------------

ShapeSearchTree45Degree::ShapeSearchTree45Degree(facade::BasicBoard* board,
                                                 int compensatedClearanceClassNo)
    : ShapeSearchTree(FortyfiveDegreeBoundingDirections::INSTANCE(), board,
                      compensatedClearanceClassNo) {
  key = getKey(*this, boundingDirections_, compensatedClearanceClassNo);
}

ShapeSearchTree::TileShapes ShapeSearchTree45Degree::calculateTreeShapes(DrillItem& drillItem) {
  if (board == nullptr) return {};
  TileShapes result(static_cast<size_t>(drillItem.tileShapeCount()));
  for (size_t i = 0; i < result.size(); i++) {
    int index = static_cast<int>(i);
    ShapePtr currentShape = drillItem.getShape(index);
    if (!currentShape) currentShape = drillHoleObstacle(drillItem);
    if (!currentShape) {
      result[i] = nullptr;
      continue;
    }
    TileShapePtr currentTileShape = currentShape->boundingOctagon();
    if (currentTileShape->isIntBox()) currentTileShape = currentShape->boundingBox();
    int layer = drillItem.shapeLayer(index);
    int offsetWidth = clearanceCompensationValue(drillItem.clearanceClassIndex(), layer);
    offsetWidth += drillHoleClearanceDelta(drillItem, currentShape.get(), layer);
    currentTileShape = as<TileShape>(currentTileShape->offset(offsetWidth));
    result[i] = currentTileShape->boundingOctagon();
  }
  return result;
}

ShapeSearchTree::TileShapes ShapeSearchTree45Degree::calculateTreeShapes(ObstacleArea& area) {
  TileShapes result = ShapeSearchTree::calculateTreeShapes(area);
  for (auto& shape : result) {
    if (shape) shape = shape->boundingOctagon();
  }
  return result;
}

ShapeSearchTree::TileShapes ShapeSearchTree45Degree::calculateTreeShapes(BoardOutline& outline) {
  TileShapes result = ShapeSearchTree::calculateTreeShapes(outline);
  for (auto& shape : result) {
    if (shape) shape = shape->boundingOctagon();
  }
  return result;
}

// ------------------------------------------------------------------------------------------
// ShapeSearchTree90Degree
// ------------------------------------------------------------------------------------------

ShapeSearchTree90Degree::ShapeSearchTree90Degree(facade::BasicBoard* board,
                                                 int compensatedClearanceClassNo)
    : ShapeSearchTree(OrthogonalBoundingDirections::INSTANCE(), board,
                      compensatedClearanceClassNo) {
  key = getKey(*this, boundingDirections_, compensatedClearanceClassNo);
}

ShapeSearchTree::TileShapes ShapeSearchTree90Degree::calculateTreeShapes(DrillItem& drillItem) {
  if (board == nullptr) return {};
  TileShapes result(static_cast<size_t>(drillItem.tileShapeCount()));
  for (size_t i = 0; i < result.size(); i++) {
    int index = static_cast<int>(i);
    ShapePtr currentShape = drillItem.getShape(index);
    if (!currentShape) currentShape = drillHoleObstacle(drillItem);
    if (!currentShape) {
      result[i] = nullptr;
      continue;
    }
    IntBoxPtr currentTileShape = currentShape->boundingBox();
    int layer = drillItem.shapeLayer(index);
    int offsetWidth = clearanceCompensationValue(drillItem.clearanceClassIndex(), layer);
    offsetWidth += drillHoleClearanceDelta(drillItem, currentShape.get(), layer);
    if (!currentTileShape) {
      logger::warn("BoxShapeSearchTree.calculate_tree_shapes: shape is null");
    } else {
      currentTileShape = currentTileShape->offset(offsetWidth);
    }
    result[i] = currentTileShape;
  }
  return result;
}

ShapeSearchTree::TileShapes ShapeSearchTree90Degree::calculateTreeShapes(ObstacleArea& area) {
  TileShapes result = ShapeSearchTree::calculateTreeShapes(area);
  for (auto& shape : result) {
    if (shape) shape = shape->boundingBox();
  }
  return result;
}

ShapeSearchTree::TileShapes ShapeSearchTree90Degree::calculateTreeShapes(BoardOutline& outline) {
  TileShapes result = ShapeSearchTree::calculateTreeShapes(outline);
  for (auto& shape : result) {
    if (shape) shape = shape->boundingBox();
  }
  return result;
}

TileShapePtr ShapeSearchTree90Degree::offsetShape(const Polyline& polyline, int halfWidth,
                                                  int no) const {
  return polyline.offsetBox(halfWidth, no);
}

ShapeSearchTree::TileShapes ShapeSearchTree90Degree::offsetShapes(const Polyline& polyline,
                                                                  int halfWidth, int fromNo,
                                                                  int toNo) const {
  fromNo = std::max(fromNo, 0);
  toNo = std::min(toNo, static_cast<int>(polyline.lines.size()) - 1);
  int shapeCount = std::max(toNo - fromNo - 1, 0);
  TileShapes shapes(static_cast<size_t>(shapeCount));
  for (int j = fromNo; j < toNo - 1; j++) {
    shapes[static_cast<size_t>(j - fromNo)] = polyline.offsetBox(halfWidth, j);
  }
  return shapes;
}

int ShapeSearchTree::storedShapeLayer(const datastructures::ShapeTree::Storable& object,
                                      int index) const {
  const auto* treeObject = fastCast<const SearchTreeObject>(&object);
  return treeObject != nullptr ? treeObject->shapeLayer(index) : -1;
}

}  // namespace freerouting::board::searchtree
