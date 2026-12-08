// Port of app.freerouting.board.facade.RoutingBoard (with RoutingBoardOperations and
// RoutingBoardSearchFacade).

#include "freerouting/FastCast.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"

#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/actions/DrillItemMover.hpp"
#include "freerouting/board/actions/ForcedViaInserter.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/ShoveCheckCache.hpp"
#include "freerouting/board/optimize/TraceShover.hpp"
#include "freerouting/board/optimize/TraceTightener.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <atomic>
#include <climits>
#include <exception>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace freerouting::board::facade {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;
using actions::ItemSelectionFilter;
using model::items::DrillItem;
using model::structure::AngleRestriction;
using model::structure::ShapeEntrySide;

namespace {

uint64_t nextInstanceSerial() {
  static std::atomic<uint64_t> counter{0};
  return ++counter;
}

std::string pointToString(const PointPtr& p) {
  if (!p) return "null";
  FloatPoint f = p->toFloat();
  std::ostringstream s;
  s << "(" << f.x << "," << f.y << ")";
  return s.str();
}

/// The keys of a java.util.HashMap<Integer, ...> in its iteration order, given the keys in
/// insertion order (needed where Java iterates a HashMap and the order is observable).
std::vector<int> javaHashMapKeyOrder(const std::vector<int>& keysInInsertionOrder) {
  size_t capacity = 16;
  while (keysInInsertionOrder.size() > capacity * 3 / 4) capacity *= 2;
  auto bucket = [capacity](int key) {
    uint32_t h = static_cast<uint32_t>(key);
    return static_cast<size_t>(h ^ (h >> 16)) & (capacity - 1);
  };
  std::vector<int> result = keysInInsertionOrder;
  std::stable_sort(result.begin(), result.end(),
                   [&](int a, int b) { return bucket(a) < bucket(b); });
  return result;
}

int findRoot(std::vector<int>& parent, int i) {
  if (parent[static_cast<size_t>(i)] == i) return i;
  return parent[static_cast<size_t>(i)] = findRoot(parent, parent[static_cast<size_t>(i)]);
}

bool pinsOverlapCopper(model::items::Pin& p1, model::items::Pin& p2) {
  for (int i = 0; i < p1.tileShapeCount(); i++) {
    ShapePtr s1 = p1.getShape(i);
    if (!s1) continue;
    int layer1 = p1.shapeLayer(i);
    for (int j = 0; j < p2.tileShapeCount(); j++) {
      if (layer1 == p2.shapeLayer(j)) {
        ShapePtr s2 = p2.getShape(j);
        if (s2 && s1->intersects(*s2)) return true;
      }
    }
  }
  return false;
}

}  // namespace

RoutingBoard::RoutingBoard(IntBoxPtr boundingBox,
                           model::structure::LayerStructurePtr layerStructure,
                           const std::vector<PolylineShapePtr>& outlineShapes,
                           int outlineClClassNo, std::unique_ptr<rules::BoardRules> rules,
                           std::unique_ptr<state::Communication> communication)
    : BasicBoard(std::move(boundingBox), std::move(layerStructure), outlineShapes,
                 outlineClClassNo, std::move(rules), std::move(communication)),
      instanceSerial_(nextInstanceSerial()) {}

RoutingBoard::RoutingBoard(const RoutingBoard& source, CopyTag tag)
    : BasicBoard(source, tag), instanceSerial_(nextInstanceSerial()) {}

std::shared_ptr<RoutingBoard> RoutingBoard::deserializedCopy() {
  return std::shared_ptr<RoutingBoard>(new RoutingBoard(*this, CopyTag{}));
}

std::shared_ptr<RoutingBoard> RoutingBoard::deepCopy() {
  std::optional<drc::NetRoutingLedger::Counts> ledgerCounts = routingLedger().counts();
  std::shared_ptr<RoutingBoard> boardCopy = deserializedCopy();
  boardCopy->clearanceBaseline = clearanceBaseline;
  boardCopy->clearAllItemTemporaryAutorouteData();
  boardCopy->finishAutoroute();
  boardCopy->routingLedger().seed(ledgerCounts);
  return boardCopy;
}

// --- BasicBoard hooks ----------------------------------------------------------------------

IntOctagonPtr RoutingBoard::normalizeClipShape(int layer) const {
  return changedArea ? changedArea->getArea(layer) : nullptr;
}

void RoutingBoard::joinChangedArea(const FloatPoint& point, int layer) {
  if (changedArea) changedArea->join(point, layer);
}

// --- changed area / pull tight (RoutingBoardOperations) ---------------------------------------

void RoutingBoard::startMarkingChangedArea() {
  if (!changedArea) changedArea = std::make_unique<state::ChangedArea>(getLayerCount());
}

void RoutingBoard::markAllChangedArea() {
  startMarkingChangedArea();
  const FloatPoint boardCorners[4] = {
      boundingBox->ll->toFloat(), FloatPoint(boundingBox->ur->x, boundingBox->ll->y),
      boundingBox->ur->toFloat(), FloatPoint(boundingBox->ll->x, boundingBox->ur->y)};
  for (int layer = 0; layer < getLayerCount(); layer++) {
    for (const FloatPoint& boardCorner : boardCorners) joinChangedArea(boardCorner, layer);
  }
}

void RoutingBoard::optChangedArea(const std::vector<int>& onlyNetNoArr, const IntOctagonPtr& clipShape,
                                  int accuracy, const CostFactors* traceCosts,
                                  datastructures::Stoppable* stoppableThread, int timeLimit,
                                  const PointPtr& keepPoint, int keepPointLayer) {
  if (!changedArea) return;
  if (clipShape != IntOctagon::EMPTY()) {
    std::unique_ptr<optimize::TraceTightener> pullTightAlgo = optimize::TraceTightener::getInstance(
        *this, onlyNetNoArr, clipShape, accuracy, stoppableThread, timeLimit, keepPoint,
        keepPointLayer);
    pullTightAlgo->optChangedArea(traceCosts);
  }
  // The tightener may have reset changedArea through a nested call.
  if (changedArea) joinGraphicsUpdateBox(*changedArea->surroundingBox());
  changedArea.reset();
}

bool RoutingBoard::removeItemsAndPullTightImpl(const std::vector<Item*>& itemList, int tidyWidth,
                                               int pullTightAccuracy) {
  bool result = true;
  IntOctagonPtr tidyRegion;
  bool calculateTidyRegion;
  if (tidyWidth < INT_MAX) {
    tidyRegion = IntOctagon::EMPTY();
    calculateTidyRegion = tidyWidth > 0;
  } else {
    calculateTidyRegion = false;
  }
  startMarkingChangedArea();
  std::set<int> changedNets;
  for (Item* currentItem : itemList) {
    if (currentItem->isDeletionForbidden() || currentItem->isUserFixed()) {
      result = false;
    } else {
      for (int i = 0; i < currentItem->tileShapeCount(); i++) {
        TileShapePtr currentShape = currentItem->getTileShape(i);
        changedArea->join(currentShape.get(), currentItem->shapeLayer(i));
        if (calculateTidyRegion) {
          tidyRegion = tidyRegion->unionWith(*currentShape->boundingOctagon());
        }
      }
      removeItem(*currentItem);
      for (int i = 0; i < currentItem->netCount(); i++) {
        changedNets.insert(currentItem->getNetNumber(i));
      }
    }
  }
  for (int currentNetNumber : changedNets) combineTraces(currentNetNumber);
  if (calculateTidyRegion) tidyRegion = tidyRegion->enlarge(tidyWidth);
  optChangedArea({}, tidyRegion, pullTightAccuracy, nullptr, nullptr, PULL_TIGHT_TIME_LIMIT);
  return result;
}

// --- checks (RoutingBoardSearchFacade) ------------------------------------------------------

double RoutingBoard::checkTraceSegment(const PointPtr& fromPoint, const PointPtr& toPoint,
                                       int layer, const std::vector<int>& netNumbers,
                                       int traceHalfWidth, int clClassNo,
                                       bool onlyNotShovableObstacles) {
  if (fromPoint->equals(*toPoint)) return 0;
  PolylinePtr currentPolyline = Polyline::make(fromPoint, toPoint);
  LineSegment currentLineSegment(*currentPolyline, 1);
  return checkTraceSegment(currentLineSegment, layer, netNumbers, traceHalfWidth, clClassNo,
                           onlyNotShovableObstacles);
}

double RoutingBoard::checkTraceSegment(const LineSegment& lineSegment, int layer,
                                       const std::vector<int>& netNumbers, int traceHalfWidth,
                                       int clClassNo, bool onlyNotShovableObstacles) {
  PolylinePtr checkPolyline = lineSegment.toPolyline();
  if (checkPolyline->lines.size() != 3) return 0;
  const searchtree::ShapeSearchTree* defaultTree = &searchTreeManager->getDefaultTree();
  if (defaultTree->isClearanceCompensationUsed() &&
      defaultTree->compensatedClearanceClassNo != clClassNo) {
    defaultTree = &searchTreeManager->getUncompensatedTree();
  }
  int queryHalfWidth = traceHalfWidth + defaultTree->clearanceCompensationValue(clClassNo, layer);
  TileShapePtr shapeToCheck = checkPolyline->offsetShape(queryHalfWidth, 0);
  FloatPoint fromPoint = lineSegment.startPointApprox();
  FloatPoint toPoint = lineSegment.endPointApprox();
  double lineLength = toPoint.distance(fromPoint);
  double okLength = INT_MAX;
  auto obstacleEntries = defaultTree->overlappingTreeEntriesWithClearance(
      shapeToCheck.get(), layer, netNumbers, clClassNo);
  for (const auto& currentObstacleEntry : obstacleEntries) {
    auto* currentObstacle = fastCast<Item>(currentObstacleEntry.object);
    if (currentObstacle == nullptr) continue;
    if (auto* outline = dynamic_cast<BoardOutline*>(currentObstacle)) {
      if (outline->exemptsTrace(currentObstacleEntry.shapeIndexInObject, netNumbers)) continue;
    }
    if (onlyNotShovableObstacles && currentObstacle->isRoutable() &&
        !currentObstacle->isShoveFixed()) {
      continue;
    }
    TileShapePtr currentObstacleShape =
        currentObstacle->getTreeShape(*defaultTree, currentObstacleEntry.shapeIndexInObject);
    TileShapePtr currentOffsetShape;
    double shortenValue;
    if (defaultTree->isClearanceCompensationUsed()) {
      currentOffsetShape = shapeToCheck;
      shortenValue = queryHalfWidth;
    } else {
      int clearanceValue = this->clearanceValue(currentObstacle->clearanceClassIndex(), clClassNo, layer);
      currentOffsetShape = as<TileShape>(shapeToCheck->offset(clearanceValue));
      shortenValue = traceHalfWidth + clearanceValue;
    }
    TileShapePtr intersection = currentObstacleShape->intersection(*currentOffsetShape);
    if (intersection->isEmpty()) continue;
    FloatPoint nearestObstaclePoint = intersection->nearestPointApprox(fromPoint);
    double projection = fromPoint.scalarProduct(toPoint, nearestObstaclePoint) / lineLength;
    projection = std::max(0.0, projection - shortenValue - 1);
    if (projection < okLength) {
      okLength = projection;
      if (okLength <= 0) return 0;
    }
  }
  return okLength;
}

bool RoutingBoard::checkMoveItem(Item& item, const Vector& vector,
                                 std::vector<Item*>* ignoreItems) {
  if (item.netCount() > 1) return false;
  int contactCount = 0;
  if (item.isConnectableType()) contactCount = static_cast<int>(item.getAllContacts().size());
  if (dynamic_cast<Trace*>(&item) != nullptr && contactCount > 0) return false;
  if (ignoreItems != nullptr) ignoreItems->push_back(&item);
  for (int i = 0; i < item.tileShapeCount(); i++) {
    TileShapePtr movedShape = as<TileShape>(item.getTileShape(i)->translateBy(vector));
    if (!movedShape->isContainedIn(*boundingBox)) return false;
    ItemSet obstacles = overlappingItemsWithClearance(*movedShape, item.shapeLayer(i),
                                                      item.netNumbers, item.clearanceClassIndex());
    for (Item* currentItem : obstacles) {
      if (ignoreItems != nullptr) {
        bool ignored =
            std::find(ignoreItems->begin(), ignoreItems->end(), currentItem) != ignoreItems->end();
        if (!ignored && currentItem->isObstacle(item)) return false;
      } else if (currentItem != &item && currentItem->isObstacle(item)) {
        return false;
      }
    }
  }
  return true;
}

bool RoutingBoard::checkChangeNet(Item& item, int newNetNo) {
  const std::vector<int> netNumbers{newNetNo};
  for (int i = 0; i < item.tileShapeCount(); i++) {
    TileShapePtr currentShape = item.getTileShape(i);
    ItemSet obstacles = overlappingItemsWithClearance(*currentShape, item.shapeLayer(i), netNumbers,
                                                      item.clearanceClassIndex());
    for (Item* currentObject : obstacles) {
      if (currentObject != &item && currentObject->isConnectableType() &&
          !currentObject->containsNet(newNetNo)) {
        return false;
      }
    }
  }
  return true;
}

model::items::Item* RoutingBoard::pickNearestRoutingItem(const PointPtr& location, int layer,
                                                         Item* fromItem) {
  IntBoxPtr pointShape = TileShape::getInstance(*location);
  ItemSet foundItems = overlappingItems(*pointShape, layer);
  FloatPoint pickLocation = location->toFloat();
  double minDist = INT_MAX;
  Item* nearestItem = nullptr;
  std::optional<ItemSet> ignoreSet;
  for (Item* currentItem : foundItems) {
    if (!currentItem->isConnectable()) continue;
    bool candidateFound = false;
    double currentDistance = 0;
    if (auto* currentTrace = dynamic_cast<PolylineTrace*>(currentItem)) {
      if (layer < 0 || currentTrace->getLayer() == layer) {
        if (dynamic_cast<DrillItem*>(nearestItem) != nullptr) continue;
        int traceRadius = currentTrace->getHalfWidth();
        currentDistance = currentTrace->polyline()->distance(pickLocation);
        if (currentDistance < minDist && currentDistance <= traceRadius) candidateFound = true;
      }
    } else if (auto* currentDrillItem = dynamic_cast<DrillItem*>(currentItem)) {
      if (layer < 0 || currentDrillItem->isOnLayer(layer)) {
        FloatPoint drillItemCenter = currentDrillItem->getCenter()->toFloat();
        currentDistance = drillItemCenter.distance(pickLocation);
        if (currentDistance < minDist || dynamic_cast<Trace*>(nearestItem) != nullptr) {
          candidateFound = true;
        }
      }
    } else if (auto* currentArea = dynamic_cast<ConductionArea*>(currentItem)) {
      if ((layer < 0 || currentArea->getLayer() == layer) && nearestItem == nullptr) {
        candidateFound = true;
        currentDistance = INT_MAX;
      }
    }
    if (candidateFound) {
      if (fromItem != nullptr) {
        if (!ignoreSet) ignoreSet = fromItem->getConnectedSet(-1);
        if (ignoreSet->contains(currentItem)) continue;
      }
      minDist = currentDistance;
      nearestItem = currentItem;
    }
  }
  return nearestItem;
}

// --- forced routing ------------------------------------------------------------------------

bool RoutingBoard::moveDrillItem(DrillItem& drillItem, const Vector& vector, int maxRecursionDepth,
                                 int maxViaRecursionDepth, int tidyWidth, int pullTightAccuracy,
                                 int pullTightTimeLimit) {
  clearShoveFailingObstacle();
  for (Item* currentContact : drillItem.getNormalContacts()) {
    if (currentContact->getFixedState() == FixedState::SHOVE_FIXED) {
      currentContact->setFixedState(FixedState::UNFIXED);
    }
  }
  IntOctagonPtr tidyRegion;
  bool calculateTidyRegion;
  if (tidyWidth < INT_MAX) {
    tidyRegion = IntOctagon::EMPTY();
    calculateTidyRegion = tidyWidth > 0;
  } else {
    calculateTidyRegion = false;
  }
  startMarkingChangedArea();
  if (!actions::DrillItemMover::insertJoiningTidyRegion(drillItem, vector, maxRecursionDepth,
                                                        maxViaRecursionDepth, &tidyRegion, *this)) {
    return false;
  }
  IntOctagonPtr finalTidyRegion = tidyRegion;
  if (calculateTidyRegion && finalTidyRegion) finalTidyRegion = finalTidyRegion->enlarge(tidyWidth);
  std::vector<int> optNetNoArr;
  if (maxRecursionDepth <= 0) optNetNoArr = drillItem.netNumbers;
  optChangedArea(optNetNoArr, finalTidyRegion, pullTightAccuracy, nullptr, nullptr,
                 pullTightTimeLimit);
  return true;
}

bool RoutingBoard::forcedVia(const rules::ViaInfo& viaInfo, const PointPtr& location,
                             const std::vector<int>& netNumbers, int traceClearanceClassIndex,
                             const std::vector<int>& tracePenHalfwidthArr, int maxRecursionDepth,
                             int maxViaRecursionDepth, int tidyWidth, int pullTightAccuracy,
                             int pullTightTimeLimit) {
  clearShoveFailingObstacle();
  startMarkingChangedArea();
  bool result = actions::ForcedViaInserter::insert(viaInfo, location, netNumbers,
                                                   traceClearanceClassIndex, tracePenHalfwidthArr,
                                                   maxRecursionDepth, maxViaRecursionDepth, *this);
  if (result) {
    IntOctagonPtr tidyClipShape;
    if (tidyWidth < INT_MAX) tidyClipShape = location->surroundingOctagon()->enlarge(tidyWidth);
    std::vector<int> optNetNoArr;
    if (maxRecursionDepth <= 0) optNetNoArr = netNumbers;
    optChangedArea(optNetNoArr, tidyClipShape, pullTightAccuracy, nullptr, nullptr,
                   pullTightTimeLimit);
  }
  return result;
}

PointPtr RoutingBoard::insertForcedTraceSegment(
    const PointPtr& fromCorner, const PointPtr& toCorner, int halfWidth, int layer,
    const std::vector<int>& netNumbers, int clearanceClassIndex, int maxRecursionDepth,
    int maxViaRecursionDepth, int maxSpringOverRecursionDepth, int tidyWidth,
    int pullTightAccuracy, bool withCheck, const datastructures::TimeLimit* timeLimit) {
  if (fromCorner->equals(*toCorner)) return toCorner;
  PolylinePtr insertPolyline = Polyline::make(fromCorner, toCorner);
  PointPtr okPoint = insertForcedTracePolyline(
      insertPolyline, halfWidth, layer, netNumbers, clearanceClassIndex, maxRecursionDepth,
      maxViaRecursionDepth, maxSpringOverRecursionDepth, tidyWidth, pullTightAccuracy, withCheck,
      timeLimit);
  // Java compares by reference with the corners of insertPolyline; the returned point is equal
  // in value either way.
  if (okPoint && okPoint->equals(*insertPolyline->firstCorner())) return fromCorner;
  if (okPoint && okPoint->equals(*insertPolyline->lastCorner())) return toCorner;
  return okPoint;
}

bool RoutingBoard::checkForcedTracePolyline(const PolylinePtr& polyline, int halfWidth, int layer,
                                            const std::vector<int>& netNumbers,
                                            int clearanceClassIndex, int maxRecursionDepth,
                                            int maxViaRecursionDepth,
                                            int maxSpringOverRecursionDepth) {
  const searchtree::ShapeSearchTree& searchTree = searchTreeManager->getDefaultTree();
  int compensatedHalfWidth =
      halfWidth + searchTree.clearanceCompensationValue(clearanceClassIndex, layer);
  std::vector<TileShapePtr> traceShapes = polyline->offsetShapes(
      compensatedHalfWidth, 0, static_cast<int>(polyline->lines.size()) - 1);
  const bool orthogonalMode = rules->getTraceAngleRestriction() == AngleRestriction::NINETY_DEGREE;
  optimize::TraceShover shoveTraceAlgo(*this);
  for (size_t i = 0; i < traceShapes.size(); i++) {
    TileShapePtr currentTraceShape = traceShapes[i];
    if (orthogonalMode) currentTraceShape = currentTraceShape->boundingBox();
    ShapeEntrySide fromSide(*polyline, static_cast<int>(i) + 1, *currentTraceShape);
    if (!shoveTraceAlgo.check(currentTraceShape, &fromSide, nullptr, layer, netNumbers,
                              clearanceClassIndex, maxRecursionDepth, maxViaRecursionDepth,
                              maxSpringOverRecursionDepth, nullptr)) {
      return false;
    }
  }
  return true;
}

PointPtr RoutingBoard::insertForcedTracePolyline(
    const PolylinePtr& polyline, int halfWidth, int layer, const std::vector<int>& netNumbers,
    int clearanceClassIndex, int maxRecursionDepth, int maxViaRecursionDepth,
    int maxSpringOverRecursionDepth, int tidyWidth, int pullTightAccuracy, bool withCheck,
    const datastructures::TimeLimit* timeLimit) {
  clearShoveFailingObstacle();
  PointPtr fromCorner = polyline->firstCorner();
  PointPtr toCorner = polyline->lastCorner();
  if (!fromCorner || !toCorner) {
    logger::trace(
        "RoutingBoard.insert_forced_trace_polyline: degenerate polyline (null corner), skipping");
    return nullptr;
  }
  if (fromCorner->equals(*toCorner)) return toCorner;
  if (!as<IntPoint>(fromCorner) || !as<IntPoint>(toCorner)) {
    logger::warn("RoutingBoard.insert_forced_trace_segment: only implemented for IntPoints");
    return fromCorner;
  }
  const bool traceLog = logger::isTraceEnabled() && !netNumbers.empty();
  auto maxId = [this] { return communication->idGenerator->maxGeneratedId(); };
  startMarkingChangedArea();
  PolylineTrace* pickedTrace = nullptr;
  ItemSelectionFilter filter{ItemSelectionFilter::SelectableChoices::TRACES};
  ItemSet pickedItems = pickItems(fromCorner, layer, &filter);
  if (traceLog) {
    logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                  ", step=start, pickedSize=" + std::to_string(pickedItems.size()) +
                  ", from=" + pointToString(fromCorner) + ", to=" + pointToString(toCorner) +
                  ", idMax=" + std::to_string(maxId()));
  }
  if (pickedItems.size() == 1) {
    auto* currentPickedTrace = dynamic_cast<Trace*>(*pickedItems.begin());
    if (currentPickedTrace != nullptr && currentPickedTrace->netsEqual(netNumbers) &&
        currentPickedTrace->getHalfWidth() == halfWidth &&
        currentPickedTrace->clearanceClassIndex() == clearanceClassIndex) {
      pickedTrace = dynamic_cast<PolylineTrace*>(currentPickedTrace);
    }
  }
  const searchtree::ShapeSearchTree& searchTree = searchTreeManager->getDefaultTree();
  int compensatedHalfWidth =
      halfWidth + searchTree.clearanceCompensationValue(clearanceClassIndex, layer);
  optimize::TraceShover shoveTraceAlgo(*this);
  PolylinePtr newPolyline = shoveTraceAlgo.springOverObstacles(
      polyline, compensatedHalfWidth, layer, netNumbers, clearanceClassIndex, nullptr);
  if (!newPolyline) return fromCorner;
  PolylinePtr combinedPolyline =
      pickedTrace == nullptr ? newPolyline : newPolyline->combine(pickedTrace->polyline());
  if (combinedPolyline->lines.size() < 3) return fromCorner;
  const int combinedLineCount = static_cast<int>(combinedPolyline->lines.size());
  int startShapeNo = combinedLineCount - static_cast<int>(newPolyline->lines.size());
  std::vector<TileShapePtr> traceShapes =
      combinedPolyline->offsetShapes(compensatedHalfWidth, startShapeNo, combinedLineCount - 1);
  const int traceShapeCount = static_cast<int>(traceShapes.size());
  int lastShapeNo = traceShapeCount;
  const bool orthogonalMode = rules->getTraceAngleRestriction() == AngleRestriction::NINETY_DEGREE;
  int idBeforeShoveLoop = maxId();
  for (int i = 0; i < traceShapeCount; i++) {
    TileShapePtr currentTraceShape = traceShapes[static_cast<size_t>(i)];
    if (orthogonalMode) currentTraceShape = currentTraceShape->boundingBox();
    ShapeEntrySide fromSide(*combinedPolyline,
                            combinedPolyline->cornerCount() - traceShapeCount - 1 + i,
                            *currentTraceShape);
    if (withCheck) {
      if (!shoveTraceAlgo.check(currentTraceShape, &fromSide, nullptr, layer, netNumbers,
                                clearanceClassIndex, maxRecursionDepth, maxViaRecursionDepth,
                                maxSpringOverRecursionDepth, timeLimit)) {
        lastShapeNo = i;
        break;
      }
    }
    int idBeforeShove = maxId();
    bool insertOk = shoveTraceAlgo.insert(currentTraceShape, &fromSide, layer, netNumbers,
                                          clearanceClassIndex, nullptr, maxRecursionDepth,
                                          maxViaRecursionDepth, maxSpringOverRecursionDepth);
    int idAfterShove = maxId();
    if (traceLog) {
      logger::trace("compare_trace_shove_shape net=" + std::to_string(netNumbers[0]) +
                    ", shapeIdx=" + std::to_string(i) + ", idBefore=" +
                    std::to_string(idBeforeShove) + ", idAfter=" + std::to_string(idAfterShove) +
                    ", delta=" + std::to_string(idAfterShove - idBeforeShove));
    }
    if (!insertOk) return nullptr;
  }
  PointPtr newCorner = toCorner;
  if (traceLog) {
    logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                  ", step=after_shove_loop, shoveLoopDelta=" +
                  std::to_string(maxId() - idBeforeShoveLoop) +
                  ", lastShapeNo=" + std::to_string(lastShapeNo) +
                  ", traceShapes.length=" + std::to_string(traceShapeCount) +
                  ", idMax=" + std::to_string(maxId()));
  }
  if (lastShapeNo < traceShapeCount) {
    TileShapePtr lastTraceShape = traceShapes[static_cast<size_t>(lastShapeNo)];
    if (orthogonalMode) lastTraceShape = lastTraceShape->boundingBox();
    int sampleWidth = 2 * getMinTraceHalfWidth();
    FloatPoint lastCorner = newPolyline->cornerApprox(lastShapeNo + 1);
    FloatPoint prevLastCorner = newPolyline->cornerApprox(lastShapeNo);
    double lastSegmentLength = lastCorner.distance(prevLastCorner);
    if (lastSegmentLength > 100 * sampleWidth) return fromCorner;  // too many cycles to sample
    int shapeIndex = combinedPolyline->cornerCount() - traceShapeCount - 1 + lastShapeNo;
    if (lastSegmentLength > sampleWidth) {
      newPolyline = newPolyline->shorten(
          static_cast<int>(newPolyline->lines.size()) - (traceShapeCount - lastShapeNo - 1),
          sampleWidth);
      PointPtr currentLastCorner = newPolyline->lastCorner();
      if (!as<IntPoint>(currentLastCorner)) {
        logger::trace("RoutingBoard.insert_forced_trace_polyline: IntPoint expected");
        return fromCorner;
      }
      newCorner = currentLastCorner;
      combinedPolyline =
          pickedTrace == nullptr ? newPolyline : newPolyline->combine(pickedTrace->polyline());
      if (combinedPolyline->lines.size() < 3) return newCorner;
      shapeIndex = static_cast<int>(combinedPolyline->lines.size()) - 3;
      lastTraceShape = combinedPolyline->offsetShape(compensatedHalfWidth, shapeIndex);
      if (orthogonalMode) lastTraceShape = lastTraceShape->boundingBox();
    }
    ShapeEntrySide fromSide(*combinedPolyline, shapeIndex, *lastTraceShape);
    if (!shoveTraceAlgo.check(lastTraceShape, &fromSide, nullptr, layer, netNumbers,
                              clearanceClassIndex, maxRecursionDepth, maxViaRecursionDepth,
                              maxSpringOverRecursionDepth, timeLimit)) {
      return fromCorner;
    }
    if (!shoveTraceAlgo.insert(lastTraceShape, &fromSide, layer, netNumbers, clearanceClassIndex,
                               nullptr, maxRecursionDepth, maxViaRecursionDepth,
                               maxSpringOverRecursionDepth)) {
      logger::trace("RoutingBoard.insert_forced_trace_polyline: shove trace failed");
      return nullptr;
    }
  }
  for (int i = 0; i < newPolyline->cornerCount(); i++) {
    joinChangedArea(newPolyline->cornerApprox(i), layer);
  }
  int idBeforeInsert = maxId();
  PolylineTrace* newTrace = insertTraceWithoutCleaning(newPolyline, layer, halfWidth, netNumbers,
                                                       clearanceClassIndex, FixedState::UNFIXED);
  int idAfterInsert = maxId();
  bool combineResult = newTrace->combine();
  int idAfterCombine = maxId();
  if (traceLog) {
    logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                  ", step=insert_and_combine, insertDelta=" +
                  std::to_string(idAfterInsert - idBeforeInsert) +
                  ", combineDelta=" + std::to_string(idAfterCombine - idAfterInsert) +
                  ", combined=" + (combineResult ? "true" : "false") +
                  ", idMax=" + std::to_string(idAfterCombine));
  }
  IntOctagonPtr tidyRegion;
  if (tidyWidth < INT_MAX) tidyRegion = newCorner->surroundingOctagon()->enlarge(tidyWidth);
  std::vector<int> optNetNoArr;
  if (maxRecursionDepth <= 0) optNetNoArr = netNumbers;
  std::unique_ptr<optimize::TraceTightener> pullTightAlgo = optimize::TraceTightener::getInstance(
      *this, optNetNoArr, tidyRegion, pullTightAccuracy, nullptr, -1, newCorner, layer);
  try {
    int idBeforeNorm = maxId();
    // Java dereferences changedArea unconditionally (an NPE lands in the catch below).
    if (!changedArea) throw std::runtime_error("changedArea is null");
    bool normalizeResult = newTrace != nullptr && newTrace->normalize(changedArea->getArea(layer).get());
    int idAfterNorm = maxId();
    if (traceLog) {
      logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                    ", step=normalize, result=" + (normalizeResult ? "true" : "false") +
                    ", idBefore=" + std::to_string(idBeforeNorm) + ", idAfter=" +
                    std::to_string(idAfterNorm) +
                    ", delta=" + std::to_string(idAfterNorm - idBeforeNorm));
    }
    if (normalizeResult) {
      int idBeforeSplit = maxId();
      pullTightAlgo->splitTracesAtKeepPoint();
      int idAfterSplit = maxId();
      if (traceLog) {
        logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                      ", step=split_at_keep, idBefore=" + std::to_string(idBeforeSplit) +
                      ", idAfter=" + std::to_string(idAfterSplit) +
                      ", delta=" + std::to_string(idAfterSplit - idBeforeSplit));
      }
      ItemSelectionFilter itemFilter{ItemSelectionFilter::SelectableChoices::TRACES};
      ItemSet currentPickedItems = pickItems(newCorner, layer, &itemFilter);
      newTrace = nullptr;
      if (!currentPickedItems.empty()) {
        newTrace = dynamic_cast<PolylineTrace*>(*currentPickedItems.begin());
      }
    }
  } catch (const std::exception& e) {
    logger::trace(
        std::string("RoutingBoard.insert_forced_trace_polyline: A trace could not be normalized"
                    " and was skipped. Cause: ") +
        e.what());
  }
  if (traceLog) {
    ItemSelectionFilter dbgFilter{ItemSelectionFilter::SelectableChoices::TRACES};
    logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                  ", step=before_pull_tight, pickedAtEndCorner=" +
                  std::to_string(pickItems(newCorner, layer, &dbgFilter).size()) +
                  ", new_trace_null=" + (newTrace == nullptr ? "true" : "false") +
                  ", newCorner=" + pointToString(newCorner));
  }
  if (tidyWidth > 0 && newTrace != nullptr) newTrace->pullTight(*pullTightAlgo);
  if (traceLog) {
    ItemSelectionFilter dbgFilter{ItemSelectionFilter::SelectableChoices::TRACES};
    logger::trace("compare_trace_insert_forced_sub net=" + std::to_string(netNumbers[0]) +
                  ", step=after_pull_tight, pickedAtEndCorner=" +
                  std::to_string(pickItems(newCorner, layer, &dbgFilter).size()) +
                  ", newCorner=" + pointToString(newCorner));
  }
  return newCorner;
}

// --- maintenance -----------------------------------------------------------------------------

model::items::ItemSet RoutingBoard::planeEscapeObstacles(Pin& pin, int netNo,
                                                         const ItemSet& connectedSet,
                                                         const ItemSet& destinations) {
  ItemSet open(connectedSet.begin(), connectedSet.end());
  open.insert(destinations.begin(), destinations.end());
  for (Item* destination : destinations) {
    if (auto* sharedPin = dynamic_cast<Pin*>(destination)) {
      ItemSet s = sharedPin->getConnectedSet(netNo, true);
      open.insert(s.begin(), s.end());
    }
  }
  for (Pin* other : getPins()) {
    if (other->getComponentId() == pin.getComponentId() && other->containsNet(netNo)) {
      ItemSet s = other->getConnectedSet(netNo, true);
      open.insert(s.begin(), s.end());
    }
  }
  ItemSet obstacles;
  for (Item* other : getItems()) {
    if (other->containsNet(netNo) && dynamic_cast<ConductionArea*>(other) == nullptr &&
        !open.contains(other)) {
      obstacles.insert(other);
    }
  }
  return obstacles;
}

bool RoutingBoard::isPlaneOnPowerLayer(const Item& item) const {
  return dynamic_cast<const ConductionArea*>(&item) != nullptr &&
         !layerStructure->layers[static_cast<size_t>(item.firstLayer())].isSignal;
}

bool RoutingBoard::connectToTrace(const IntPointPtr& fromPoint, Trace& toTrace, int penHalfWidth,
                                  int clearanceClassIndex) {
  auto* polylineTrace = dynamic_cast<PolylineTrace*>(&toTrace);
  if (polylineTrace == nullptr) return false;
  if (polylineTrace->polyline()->contains(*fromPoint)) return true;
  std::optional<LineSegment> projectionLine = polylineTrace->polyline()->projectionLine(fromPoint);
  if (!projectionLine) return false;
  PolylinePtr connectionLine = projectionLine->toPolyline();
  if (!connectionLine || connectionLine->lines.size() != 3) return false;
  int traceLayer = toTrace.getLayer();
  if (!checkPolylineTrace(connectionLine, traceLayer, penHalfWidth, toTrace.netNumbers,
                          clearanceClassIndex)) {
    return false;
  }
  if (changedArea) {
    for (int i = 0; i < connectionLine->cornerCount(); i++) {
      changedArea->join(connectionLine->cornerApprox(i), traceLayer);
    }
  }
  insertTrace(connectionLine, traceLayer, penHalfWidth, toTrace.netNumbers, clearanceClassIndex,
              FixedState::UNFIXED);
  PointPtr firstCorner = toTrace.firstCorner();
  PointPtr lastCorner = toTrace.lastCorner();
  const std::vector<int> netNumbers = toTrace.netNumbers;
  if (!fromPoint->equals(*firstCorner)) {
    Trace* tail = getTraceTail(firstCorner, traceLayer, netNumbers);
    if (tail != nullptr && !tail->isUserFixed()) removeItem(*tail);
  }
  if (!fromPoint->equals(*lastCorner)) {
    Trace* tail = getTraceTail(lastCorner, traceLayer, netNumbers);
    if (tail != nullptr && !tail->isUserFixed()) removeItem(*tail);
  }
  return true;
}

bool RoutingBoard::containsTraceTail(Item& item, const std::vector<int>& exceptNetNoArr) {
  auto* currentTrace = dynamic_cast<Trace*>(&item);
  return currentTrace != nullptr && !currentTrace->netsEqual(exceptNetNoArr) &&
         currentTrace->isTail();
}

bool RoutingBoard::removeTraceTails(int netNumber, Item::StopConnectionOption stopConnectionOption) {
  ItemSet stubSet;
  for (Item* currentItem : getItems()) {
    if (!currentItem->isRoutable()) continue;
    if (currentItem->netCount() != 1) continue;
    if (netNumber > 0 && currentItem->getNetNumber(0) != netNumber) continue;
    if (currentItem->isTail()) {
      auto* trace = dynamic_cast<Trace*>(currentItem);
      if (trace != nullptr && trace->hasInteriorContacts()) continue;
      if (dynamic_cast<Via*>(currentItem) != nullptr) {
        if (stopConnectionOption == Item::StopConnectionOption::VIA) continue;
        if (stopConnectionOption == Item::StopConnectionOption::FANOUT_VIA &&
            currentItem->isFanoutVia(nullptr)) {
          continue;
        }
      }
      stubSet.insert(currentItem);
    }
  }
  ItemSet stubConnections;
  for (Item* currentItem : stubSet) {
    int itemContactCount = static_cast<int>(currentItem->getNormalContacts().size());
    if (itemContactCount == 1) {
      ItemSet s = currentItem->getConnectionItems(stopConnectionOption);
      stubConnections.insert(s.begin(), s.end());
    } else {
      stubConnections.insert(currentItem);
    }
  }
  if (stubConnections.empty()) return false;
  removeItems(stubConnections);
  combineTraces(netNumber);
  return true;
}

void RoutingBoard::clearAllItemTemporaryAutorouteData() {
  for (Item* currentItem : getItems()) currentItem->clearAutorouteInfo();
}

void RoutingBoard::changePlaneAsObstacle(bool value) {
  const bool targetIgnore = !value;
  bool somethingChanged = false;
  for (Item* currentItem : getItems()) {
    if (auto* currentConductionArea = dynamic_cast<ConductionArea*>(currentItem)) {
      const auto& currentLayer =
          layerStructure->layers[static_cast<size_t>(currentConductionArea->getLayer())];
      if (currentLayer.isSignal && currentConductionArea->getIsObstacle() != value) {
        currentConductionArea->setIsObstacle(value);
        somethingChanged = true;
      }
    }
  }
  if (rules->getIgnoreConduction() != targetIgnore) {
    rules->setIgnoreConduction(targetIgnore);
    somethingChanged = true;
  }
  if (somethingChanged) {
    for (Item* currentItem : getItems()) {
      if (auto* ca = dynamic_cast<ConductionArea*>(currentItem)) ca->clearDerivedData();
    }
    searchTreeManager->reinsertTreeItems();
  }
}

bool RoutingBoard::reduceNetsOfRouteItems() {
  bool result = false;
  bool somethingChanged = true;
  while (somethingChanged) {
    somethingChanged = false;
    for (Item* currentItem : getItems()) {
      if (currentItem->netNumbers.size() <= 1 ||
          model::structure::isFix(currentItem->getFixedState())) {
        continue;
      }
      // Java iterates the net array captured before removeFromNet replaces it.
      if (dynamic_cast<Via*>(currentItem) != nullptr) {
        ItemSet contacts = currentItem->getNormalContacts();
        const std::vector<int> nets = currentItem->netNumbers;
        for (int currentNetNumber : nets) {
          for (Item* currentContact : contacts) {
            if (!currentContact->containsNet(currentNetNumber)) {
              currentItem->removeFromNet(currentNetNumber);
              somethingChanged = true;
              break;
            }
          }
          if (somethingChanged) break;
        }
      } else if (auto* currentTrace = dynamic_cast<Trace*>(currentItem)) {
        ItemSet contacts = currentTrace->getStartContacts();
        for (int i = 0; i < 2; i++) {
          const std::vector<int> nets = currentItem->netNumbers;
          for (int currentNetNumber : nets) {
            bool pinFound = false;
            for (Item* currentContact : contacts) {
              if (dynamic_cast<Pin*>(currentContact) != nullptr) {
                pinFound = true;
                if (!currentContact->containsNet(currentNetNumber)) {
                  currentItem->removeFromNet(currentNetNumber);
                  somethingChanged = true;
                  break;
                }
              }
            }
            if (!pinFound) {
              for (Item* currentContact : contacts) {
                if (dynamic_cast<Pin*>(currentContact) == nullptr &&
                    !currentContact->containsNet(currentNetNumber)) {
                  currentItem->removeFromNet(currentNetNumber);
                  somethingChanged = true;
                  break;
                }
              }
            }
          }
          if (somethingChanged) break;
          contacts = currentTrace->getEndContacts();
        }
        if (somethingChanged) break;
      }
      if (somethingChanged) {
        result = true;
        break;
      }
    }
  }
  return result;
}

int RoutingBoard::connectNetlessPadsToTheirFootprintsNet(int* tiePadsOut) {
  int assigned = 0;
  int tiePads = 0;
  const std::vector<Pin*> pins = getPins();
  for (Pin* pin : pins) {
    if (pin->netCount() != 0) continue;
    std::set<int> nets;
    bool ownFootprint = true;
    for (Pin* other : pin->overlappingNettedPins()) {
      ownFootprint &= (other->getComponentId() == pin->getComponentId());
      for (int i = 0; i < other->netCount(); i++) nets.insert(other->getNetNumber(i));
    }
    if (nets.empty()) continue;
    if (nets.size() == 1) {
      pin->assignNetNo(*nets.begin());
    } else if (ownFootprint) {
      pin->assignNetNumbers(std::vector<int>(nets.begin(), nets.end()));
      tiePads++;
    } else {
      continue;
    }
    assigned++;
  }
  if (tiePadsOut != nullptr) *tiePadsOut = tiePads;
  return assigned;
}

int RoutingBoard::connectNetlessPads(bool kicadBoard, bool fixKicadFootprints, int* tiePadsOut) {
  if (!kicadBoard) return connectNetlessPadsToTheirFootprintsNet(tiePadsOut);
  if (tiePadsOut != nullptr) *tiePadsOut = 0;
  if (!fixKicadFootprints) return 0;
  std::vector<Pin*> netless;
  for (Pin* p : getPins()) {
    if (p->netCount() == 0) netless.push_back(p);
  }
  std::unordered_map<Pin*, int> index;
  for (size_t i = 0; i < netless.size(); i++) index[netless[i]] = static_cast<int>(i);
  std::vector<int> parent(netless.size());
  for (size_t i = 0; i < parent.size(); i++) parent[i] = static_cast<int>(i);
  for (size_t i = 0; i < netless.size(); i++) {
    for (Pin* other : netless[i]->copperOverlappingPins([](const Pin& o) { return o.netCount() == 0; })) {
      auto it = index.find(other);
      if (it != index.end()) {
        int rootI = findRoot(parent, static_cast<int>(i));
        int rootOther = findRoot(parent, it->second);
        parent[static_cast<size_t>(rootI)] = rootOther;
      }
    }
  }
  std::map<int, std::vector<Pin*>> groups;
  std::vector<int> groupKeys;
  for (size_t i = 0; i < netless.size(); i++) {
    int root = findRoot(parent, static_cast<int>(i));
    auto [it, inserted] = groups.try_emplace(root);
    if (inserted) groupKeys.push_back(root);
    it->second.push_back(netless[i]);
  }
  std::vector<std::pair<Pin*, int>> assignments;
  for (int key : javaHashMapKeyOrder(groupKeys)) {
    const std::vector<Pin*>& members = groups[key];
    int component = members.front()->getComponentId();
    bool mismatchComponent = false;
    for (Pin* m : members) {
      if (m->getComponentId() != component) {
        mismatchComponent = true;
        break;
      }
    }
    if (mismatchComponent) continue;
    std::vector<Pin*> netted;
    for (Pin* m : members) {
      for (Pin* o : m->copperOverlappingPins([](const Pin& p) { return p.netCount() != 0; })) {
        netted.push_back(o);
      }
    }
    if (netted.empty()) continue;
    bool valid = true;
    int firstNet = netted.front()->getNetNumber(0);
    for (Pin* o : netted) {
      if (o->getComponentId() != component || o->netCount() != 1 || o->getNetNumber(0) != firstNet) {
        valid = false;
        break;
      }
    }
    if (valid) {
      for (Pin* m : members) assignments.emplace_back(m, firstNet);
    }
  }
  for (auto& [pin, net] : assignments) pin->assignNetNo(net);
  return static_cast<int>(assignments.size());
}

int RoutingBoard::clusterNetTies() {
  std::map<int, std::vector<Pin*>> pinsByComponent;
  std::vector<int> componentKeys;
  for (Pin* pin : getPins()) {
    if (pin->getComponentId() > 0) {
      auto [it, inserted] = pinsByComponent.try_emplace(pin->getComponentId());
      if (inserted) componentKeys.push_back(pin->getComponentId());
      it->second.push_back(pin);
    }
  }
  int nextClusterId = 1;
  int multiPinClusters = 0;
  for (int componentKey : javaHashMapKeyOrder(componentKeys)) {
    const std::vector<Pin*>& compPins = pinsByComponent[componentKey];
    int count = static_cast<int>(compPins.size());
    if (count <= 1) continue;
    std::vector<int> parent(static_cast<size_t>(count));
    for (int i = 0; i < count; i++) parent[static_cast<size_t>(i)] = i;
    for (int i = 0; i < count; i++) {
      Pin* p1 = compPins[static_cast<size_t>(i)];
      IntBoxPtr b1 = p1->boundingBox();
      for (int j = i + 1; j < count; j++) {
        Pin* p2 = compPins[static_cast<size_t>(j)];
        if (!p1->sharesLayer(*p2) || !b1->intersects(*p2->boundingBox())) continue;
        if (pinsOverlapCopper(*p1, *p2)) {
          int rootI = findRoot(parent, i);
          int rootJ = findRoot(parent, j);
          if (rootI != rootJ) parent[static_cast<size_t>(rootI)] = rootJ;
        }
      }
    }
    std::map<int, std::vector<Pin*>> groups;
    std::vector<int> groupKeys;
    for (int i = 0; i < count; i++) {
      int root = findRoot(parent, i);
      auto [it, inserted] = groups.try_emplace(root);
      if (inserted) groupKeys.push_back(root);
      it->second.push_back(compPins[static_cast<size_t>(i)]);
    }
    for (int key : javaHashMapKeyOrder(groupKeys)) {
      const std::vector<Pin*>& cluster = groups[key];
      if (cluster.size() > 1) {
        int clusterId = nextClusterId++;
        for (Pin* pin : cluster) pin->setNetTieClusterId(clusterId);
        multiPinClusters++;
      }
    }
  }
  return multiPinClusters;
}

// --- shove failure diagnostics -------------------------------------------------------------

void RoutingBoard::clearShoveFailingObstacle() {
  shoveFailingObstacle_ = nullptr;
  shoveFailingLayer_ = -1;
  shoveFailingObstacleWrites_++;
  shoveFailingLayerWrites_++;
}

optimize::ShoveCheckCache* RoutingBoard::getShoveChecks() {
  return &optimize::ShoveCheckCache::forThread();
}

}  // namespace freerouting::board::facade
