// Port of app.freerouting.board.optimize.TraceShover

#include "freerouting/FastCast.hpp"
#include "freerouting/board/optimize/TraceShover.hpp"

#include "freerouting/board/actions/DrillItemMover.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/ShapeAndEntrySide.hpp"
#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/searchtree/ShapeTraceEntries.hpp"
#include "freerouting/board/state/ChangedArea.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/datastructures/TimeLimit.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <climits>
#include <exception>
#include <sstream>
#include <stdexcept>

namespace freerouting::board::optimize {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;
using actions::DrillItemMover;
using facade::RoutingBoard;
using model::items::ComponentObstacleArea;
using model::items::ConductionArea;
using model::items::DrillItem;
using model::items::ItemSet;
using model::items::ObstacleArea;
using model::items::Pin;
using model::items::Via;
using model::items::ViaObstacleArea;
using model::structure::AngleRestriction;
using model::structure::BoardOutline;
using model::structure::ShapeAndEntrySide;
using model::trace::PolylineTrace;
using model::items::Trace;

namespace {

const model::structure::ShapeEntrySide* fromSidePtr(const ShapeAndEntrySide& s) {
  return s.fromSide ? &*s.fromSide : nullptr;
}

}  // namespace

double TraceShover::check(RoutingBoard& board, const LineSegment& lineSegment, bool shoveToTheLeft,
                          int layer, const std::vector<int>& netNumbers, int traceHalfWidth,
                          int clearanceClassIndex, int maxRecursionDepth,
                          int maxViaRecursionDepth) {
  const searchtree::ShapeSearchTree& searchTree = board.searchTreeManager->getDefaultTree();
  if (searchTree.isClearanceCompensationUsed()) {
    traceHalfWidth += searchTree.clearanceCompensationValue(clearanceClassIndex, layer);
  }
  std::vector<TileShapePtr> traceShapes = lineSegment.toPolyline()->offsetShapes(traceHalfWidth);
  if (traceShapes.size() != 1) {
    logger::warn("TraceShover.check: traceShape count 1 expected");
    return 0;
  }
  TileShapePtr traceShape = traceShapes[0];
  if (traceShape->isEmpty()) {
    logger::warn("TraceShover.check: traceShape is empty");
    return 0;
  }
  if (!traceShape->isContainedIn(*board.getBoundingBox())) return 0;
  ShapeEntrySide fromSide(lineSegment, *traceShape, shoveToTheLeft);
  searchtree::ShapeTraceEntries shapeEntries(traceShape, layer, netNumbers, clearanceClassIndex,
                                             &fromSide, board);
  ItemSet obstacles =
      searchTree.overlappingItemsWithClearance(traceShape.get(), layer, {}, clearanceClassIndex);
  bool obstaclesShovable = shapeEntries.storeItems(obstacles, false, true);
  if (!obstaclesShovable || shapeEntries.traceTailsInShape()) return 0;
  int tracePieceCount = shapeEntries.substituteTraceCount();
  if (shapeEntries.stackDepth() > 1) return 0;
  FloatPoint startCornerAppprox = lineSegment.startPointApprox();
  FloatPoint endCornerAppprox = lineSegment.endPointApprox();
  double segmentLength = endCornerAppprox.distance(startCornerAppprox);
  const rules::ClearanceMatrix& clMatrix = board.rules->clearanceMatrix;
  double result = INT_MAX;
  for (Via* currentShoveVia : shapeEntries.shoveViaList) {
    if (currentShoveVia->sharesNetNo(netNumbers)) continue;
    bool shoveViaOk = false;
    if (maxViaRecursionDepth > 0) {
      std::vector<IntPointPtr> newViaCenter = DrillItemMover::tryShoveViaPoints(
          traceShape, layer, *currentShoveVia, clearanceClassIndex, false, board);
      if (newViaCenter.empty()) return 0;
      VectorPtr delta = newViaCenter[0]->differenceBy(*currentShoveVia->getCenter());
      std::vector<Item*> ignoreItems;
      shoveViaOk = DrillItemMover::check(*currentShoveVia, *delta, maxRecursionDepth,
                                         maxViaRecursionDepth - 1, &ignoreItems, board, nullptr);
    }
    if (!shoveViaOk) {
      FloatPoint viaCenterAppprox = currentShoveVia->getCenter()->toFloat();
      double projection = startCornerAppprox.scalarProduct(endCornerAppprox, viaCenterAppprox);
      projection /= segmentLength;
      IntBoxPtr viaBox = currentShoveVia->getTreeShapeOnLayer(searchTree, layer)->boundingBox();
      double viaRadius = 0.5 * viaBox->maxWidth();
      double currentOkLength = projection - viaRadius - traceHalfWidth;
      currentOkLength -= searchTree.additionalClearance(
          clearanceClassIndex, currentShoveVia->clearanceClassIndex(), layer);
      if (currentOkLength <= 0) return 0;
      result = std::min(result, currentOkLength);
    }
  }
  if (tracePieceCount == 0) return result;
  if (maxRecursionDepth <= 0) return 0;
  DirectionPtr lineDirection = lineSegment.getLine()->direction();
  for (;;) {
    std::shared_ptr<PolylineTrace> currentSubstituteTrace = shapeEntries.nextSubstituteTracePiece();
    if (!currentSubstituteTrace) break;
    for (int i = 0; i < currentSubstituteTrace->tileShapeCount(); i++) {
      LineSegment currentLineSegment(*currentSubstituteTrace->polyline(), i + 1);
      if (shoveToTheLeft) currentLineSegment = currentLineSegment.opposite();
      bool isInFront = currentLineSegment.getLine()->direction()->equals(*lineDirection);
      if (isInFront) {
        double shoveOkLength =
            check(board, currentLineSegment, shoveToTheLeft, layer,
                  currentSubstituteTrace->netNumbers, currentSubstituteTrace->getHalfWidth(),
                  currentSubstituteTrace->clearanceClassIndex(), maxRecursionDepth - 1,
                  maxViaRecursionDepth);
        if (shoveOkLength < INT_MAX) {
          if (shoveOkLength <= 0) return 0;
          double projection = std::min(
              startCornerAppprox.scalarProduct(endCornerAppprox,
                                               currentLineSegment.startPointApprox()),
              startCornerAppprox.scalarProduct(endCornerAppprox,
                                               currentLineSegment.endPointApprox()));
          projection /= segmentLength;
          double currentOkLength = shoveOkLength + projection - traceHalfWidth -
                                   currentSubstituteTrace->getHalfWidth();
          if (searchTree.isClearanceCompensationUsed()) {
            currentOkLength -= searchTree.clearanceCompensationValue(
                                   currentSubstituteTrace->clearanceClassIndex(), layer) +
                               searchTree.additionalClearance(
                                   clearanceClassIndex,
                                   currentSubstituteTrace->clearanceClassIndex(), layer);
          } else {
            currentOkLength -= clMatrix.getValue(
                clearanceClassIndex, currentSubstituteTrace->clearanceClassIndex(), layer, true);
          }
          if (currentOkLength <= 0) return 0;
          result = std::min(currentOkLength, result);
        }
        break;
      }
    }
  }
  return result;
}

bool TraceShover::check(const TileShapePtr& traceShape, const ShapeEntrySide* fromSide,
                        const Direction* dir, int layer, const std::vector<int>& netNumbers,
                        int clearanceClassIndex, int maxRecursionDepth, int maxViaRecursionDepth,
                        int maxSpringOverRecursionDepth,
                        const datastructures::TimeLimit* timeLimit) {
  ShoveCheckCache* cache = board_.getShoveChecks();
  if (cache == nullptr || timeLimit != nullptr ||
      !ShoveCheckCache::supported(*traceShape, dir, &netNumbers) || traceShape->isEmpty()) {
    return checkUncached(traceShape, fromSide, dir, layer, netNumbers, clearanceClassIndex,
                         maxRecursionDepth, maxViaRecursionDepth, maxSpringOverRecursionDepth,
                         timeLimit);
  }
  int64_t stamp = board_.itemList.getContentVersion();
  ShoveCheckCache::Key key(*traceShape, fromSide, dir, layer, &netNumbers, clearanceClassIndex,
                           maxRecursionDepth, maxViaRecursionDepth, maxSpringOverRecursionDepth,
                           false);
  const ShoveCheckCache::Entry* hit = cache->tryGet(board_, stamp, key);
  if (hit != nullptr) {
    cache->countHit();
    for (int i = 0; i < hit->ids; i++) board_.communication->idGenerator->newId();
    if (hit->wroteObstacle) {
      board_.setShoveFailingObstacle(
          hit->obstacle < 0
              ? nullptr
              : board_.getShoveCacheObstacles()[static_cast<size_t>(hit->obstacle)]);
    }
    if (hit->wroteLayer) board_.setShoveFailingLayer(hit->layer);
    return hit->result;
  }
  cache->countMiss();
  return measuredCheck(*cache, key, traceShape, fromSide, dir, layer, netNumbers,
                       clearanceClassIndex, maxRecursionDepth, maxViaRecursionDepth,
                       maxSpringOverRecursionDepth, stamp);
}

bool TraceShover::measuredCheck(ShoveCheckCache& cache, const ShoveCheckCache::Key& key,
                                const TileShapePtr& traceShape, const ShapeEntrySide* fromSide,
                                const Direction* dir, int layer,
                                const std::vector<int>& netNumbers, int clearanceClassIndex,
                                int maxRecursionDepth, int maxViaRecursionDepth,
                                int maxSpringOverRecursionDepth, int64_t stamp) {
  int ids = board_.communication->idGenerator->maxGeneratedId();
  int64_t obstacleWrites = board_.getShoveFailingObstacleWrites();
  int64_t layerWrites = board_.getShoveFailingLayerWrites();
  bool result = checkUncached(traceShape, fromSide, dir, layer, netNumbers, clearanceClassIndex,
                              maxRecursionDepth, maxViaRecursionDepth,
                              maxSpringOverRecursionDepth, nullptr);
  int idsUsed = board_.communication->idGenerator->maxGeneratedId() - ids;
  bool wroteObstacle = board_.getShoveFailingObstacleWrites() != obstacleWrites;
  Item* obstacle = wroteObstacle ? board_.getShoveFailingObstacle() : nullptr;
  if (board_.itemList.getContentVersion() != stamp || idsUsed < 0 ||
      (obstacle != nullptr && !obstacle->isOnTheBoard())) {
    return result;
  }
  bool wroteLayer = board_.getShoveFailingLayerWrites() != layerWrites;
  int obstacleIndex =
      (wroteObstacle && obstacle != nullptr) ? ShoveCheckCache::obstacleIndex(board_, obstacle) : -1;
  ShoveCheckCache::Entry entry{result,        idsUsed,    wroteObstacle,
                               obstacleIndex, wroteLayer, wroteLayer ? board_.getShoveFailingLayer() : -1};
  cache.put(board_, stamp, key, entry);
  return result;
}

void TraceShover::logObstacles(const char* tag, const std::vector<int>& netNumbers,
                               const TileShape& traceShape, int tracePieceCount,
                               const ItemSet& obstacles) const {
  std::ostringstream obstacleLog;
  IntBoxPtr bb = traceShape.boundingBox();
  obstacleLog << tag << " net=" << netNumbers[0] << ", shape_bb=[" << bb->ll->x << "," << bb->ll->y
              << "," << bb->ur->x << "," << bb->ur->y << "], tracePieceCount=" << tracePieceCount
              << ", obstacles=[";
  bool first = true;
  for (Item* obs : obstacles) {
    if (!first) obstacleLog << ", ";
    first = false;
    obstacleLog << "{id=" << obs->getId();
    if (auto* pt = dynamic_cast<PolylineTrace*>(obs)) {
      obstacleLog << ",nets=[";
      for (size_t i = 0; i < pt->netNumbers.size(); i++) {
        obstacleLog << (i == 0 ? "" : ", ") << pt->netNumbers[i];
      }
      FloatPoint fc = pt->firstCorner()->toFloat();
      FloatPoint lc = pt->lastCorner()->toFloat();
      obstacleLog << "],fc=(" << fc.x << "," << fc.y << "),lc=(" << lc.x << "," << lc.y << ")";
    }
    obstacleLog << "}";
  }
  obstacleLog << "]";
  logger::trace(obstacleLog.str());
}

bool TraceShover::checkUncached(const TileShapePtr& traceShape, const ShapeEntrySide* fromSide,
                                const Direction* dir, int layer,
                                const std::vector<int>& netNumbers, int clearanceClassIndex,
                                int maxRecursionDepth, int maxViaRecursionDepth,
                                int maxSpringOverRecursionDepth,
                                const datastructures::TimeLimit* timeLimit) {
  if (timeLimit != nullptr && timeLimit->limitExceeded()) return false;
  if (traceShape->isEmpty()) {
    logger::warn("ShoveTraceAux.check: traceShape is empty");
    return true;
  }
  if (!traceShape->isContainedIn(*board_.getBoundingBox())) {
    board_.setShoveFailingObstacle(board_.getOutline());
    return false;
  }
  searchtree::ShapeTraceEntries shapeEntries(traceShape, layer, netNumbers, clearanceClassIndex,
                                             fromSide, board_);
  const searchtree::ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  ItemSet obstacles =
      searchTree.overlappingItemsWithClearance(traceShape.get(), layer, {}, clearanceClassIndex);
  for (Item* ignored : getIgnoreItemsAtTiePins(*traceShape, layer, netNumbers)) {
    obstacles.erase(ignored);
  }
  if (!shapeEntries.storeItems(obstacles, false, true)) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  int tracePieceCount = shapeEntries.substituteTraceCount();
  if (logger::isTraceEnabled() && !netNumbers.empty() && !obstacles.empty()) {
    logObstacles(tracePieceCount > 0 ? "[shove_check_obstacles]" : "[shove_check_obstacles_zero]",
                 netNumbers, *traceShape, tracePieceCount, obstacles);
  }
  if (shapeEntries.stackDepth() > 1) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  double shapeRadius = 0.5 * traceShape->boundingBox()->minWidth();
  for (Via* currentShoveVia : shapeEntries.shoveViaList) {
    if (currentShoveVia->sharesNetNo(netNumbers)) continue;
    if (maxViaRecursionDepth <= 0) {
      board_.setShoveFailingObstacle(currentShoveVia);
      return false;
    }
    FloatPoint currentShoveViaCenter = currentShoveVia->getCenter()->toFloat();
    std::vector<IntPointPtr> tryViaCenters = DrillItemMover::tryShoveViaPoints(
        traceShape, layer, *currentShoveVia, clearanceClassIndex, true, board_);
    double maxDist =
        0.5 * currentShoveVia->getShapeOnLayer(layer)->boundingBox()->maxWidth() + shapeRadius;
    double maxDistSquare = maxDist * maxDist;
    bool shoveViaOk = false;
    for (size_t i = 0; i < tryViaCenters.size(); i++) {
      if (i == 0 ||
          currentShoveViaCenter.distanceSquare(tryViaCenters[i]->toFloat()) <= maxDistSquare) {
        VectorPtr delta = tryViaCenters[i]->differenceBy(*currentShoveVia->getCenter());
        std::vector<Item*> ignoreItems;
        if (DrillItemMover::check(*currentShoveVia, *delta, maxRecursionDepth,
                                  maxViaRecursionDepth - 1, &ignoreItems, board_, timeLimit)) {
          shoveViaOk = true;
          break;
        }
      }
    }
    if (!shoveViaOk) return false;
  }
  if (tracePieceCount == 0) return true;
  if (maxRecursionDepth <= 0) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  const bool isOrthogonalMode = fastCast<const IntBox>(traceShape.get()) != nullptr;
  for (;;) {
    std::shared_ptr<PolylineTrace> currentSubstituteTrace = shapeEntries.nextSubstituteTracePiece();
    if (!currentSubstituteTrace) break;
    if (maxSpringOverRecursionDepth > 0) {
      PolylinePtr newPolyline =
          springOver(currentSubstituteTrace->polyline(),
                     currentSubstituteTrace->getCompensatedHalfWidth(searchTree), layer,
                     currentSubstituteTrace->netNumbers,
                     currentSubstituteTrace->clearanceClassIndex(), false,
                     maxSpringOverRecursionDepth, nullptr);
      if (!newPolyline) return false;
      if (newPolyline != currentSubstituteTrace->polyline()) {
        --maxSpringOverRecursionDepth;
        currentSubstituteTrace->change(newPolyline);
      }
    }
    for (int i = 0; i < currentSubstituteTrace->tileShapeCount(); i++) {
      DirectionPtr currentDirection =
          currentSubstituteTrace->polyline()->lines[static_cast<size_t>(i + 1)]->direction();
      bool isInFront = dir == nullptr || dir->equals(*currentDirection);
      if (isInFront) {
        ShapeAndEntrySide current(*currentSubstituteTrace, i, isOrthogonalMode, true);
        if (!check(current.shape, fromSidePtr(current), currentDirection.get(), layer,
                   currentSubstituteTrace->netNumbers,
                   currentSubstituteTrace->clearanceClassIndex(), maxRecursionDepth - 1,
                   maxViaRecursionDepth, maxSpringOverRecursionDepth, timeLimit)) {
          return false;
        }
      }
    }
  }
  return true;
}

bool TraceShover::insert(const TileShapePtr& traceShape, const ShapeEntrySide* fromSide,
                         int layer, const std::vector<int>& netNumbers, int clearanceClassIndex,
                         const std::vector<Item*>* ignoreItems, int maxRecursionDepth,
                         int maxViaRecursionDepth, int maxSpringOverRecursionDepth) {
  if (traceShape->isEmpty()) {
    logger::warn("ShoveTraceAux.insert: traceShape is empty");
    return true;
  }
  if (!traceShape->isContainedIn(*board_.getBoundingBox())) {
    board_.setShoveFailingObstacle(board_.getOutline());
    return false;
  }
  if (!DrillItemMover::shoveVias(traceShape, fromSide, layer, netNumbers, clearanceClassIndex,
                                 ignoreItems, maxRecursionDepth, maxViaRecursionDepth, true,
                                 board_)) {
    return false;
  }
  searchtree::ShapeTraceEntries shapeEntries(traceShape, layer, netNumbers, clearanceClassIndex,
                                             fromSide, board_);
  const searchtree::ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  ItemSet obstacles =
      searchTree.overlappingItemsWithClearance(traceShape.get(), layer, {}, clearanceClassIndex);
  for (Item* ignored : getIgnoreItemsAtTiePins(*traceShape, layer, netNumbers)) {
    obstacles.erase(ignored);
  }
  bool obstaclesShovable = shapeEntries.storeItems(obstacles, false, true);
  if (!shapeEntries.shoveViaList.empty()) {
    board_.setShoveFailingObstacle(shapeEntries.shoveViaList.front());
    return false;
  }
  if (!obstaclesShovable) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  int tracePieceCount = shapeEntries.substituteTraceCount();
  if (logger::isTraceEnabled() && !netNumbers.empty() && !obstacles.empty()) {
    logObstacles(tracePieceCount > 0 ? "[shove_insert_obstacles]" : "[shove_insert_obstacles_zero]",
                 netNumbers, *traceShape, tracePieceCount, obstacles);
  }
  if (tracePieceCount == 0) return true;
  if (maxRecursionDepth <= 0) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  bool tailsExistBefore = board_.containsTraceTails(obstacles, netNumbers);
  shapeEntries.cutoutTraces(obstacles);
  const bool isOrthogonalMode = fastCast<const IntBox>(traceShape.get()) != nullptr;
  for (;;) {
    std::shared_ptr<PolylineTrace> currentSubstituteTrace = shapeEntries.nextSubstituteTracePiece();
    if (!currentSubstituteTrace) break;
    if (currentSubstituteTrace->firstCorner()->equals(*currentSubstituteTrace->lastCorner())) {
      continue;
    }
    if (maxSpringOverRecursionDepth > 0) {
      PolylinePtr newPolyline =
          springOver(currentSubstituteTrace->polyline(),
                     currentSubstituteTrace->getCompensatedHalfWidth(searchTree), layer,
                     currentSubstituteTrace->netNumbers,
                     currentSubstituteTrace->clearanceClassIndex(), false,
                     maxSpringOverRecursionDepth, nullptr);
      if (!newPolyline) return false;
      if (newPolyline != currentSubstituteTrace->polyline()) {
        --maxSpringOverRecursionDepth;
        currentSubstituteTrace->change(newPolyline);
      }
    }
    const std::vector<int> currentNetNumbers = currentSubstituteTrace->netNumbers;
    for (int i = 0; i < currentSubstituteTrace->tileShapeCount(); i++) {
      ShapeAndEntrySide current(*currentSubstituteTrace, i, isOrthogonalMode, false);
      if (!insert(current.shape, fromSidePtr(current), layer, currentNetNumbers,
                  currentSubstituteTrace->clearanceClassIndex(), ignoreItems,
                  maxRecursionDepth - 1, maxViaRecursionDepth, maxSpringOverRecursionDepth)) {
        return false;
      }
    }
    for (int i = 0; i < currentSubstituteTrace->cornerCount(); i++) {
      board_.joinChangedArea(currentSubstituteTrace->polyline()->cornerApprox(i), layer);
    }
    PointPtr endCorners[2];
    if (!tailsExistBefore) {
      endCorners[0] = currentSubstituteTrace->firstCorner();
      endCorners[1] = currentSubstituteTrace->lastCorner();
    }
    board_.insertItem(currentSubstituteTrace);
    try {
      // Java dereferences board.changedArea unconditionally (NPE caught below).
      if (!board_.changedArea) throw std::runtime_error("changedArea is null");
      currentSubstituteTrace->normalize(board_.changedArea->getArea(layer).get());
    } catch (const std::exception& e) {
      logger::error("Couldn't normalize trace.", &e);
    }
    if (!tailsExistBefore) {
      for (int i = 0; i < 2; i++) {
        Trace* tail = board_.getTraceTail(endCorners[i], layer, currentNetNumbers);
        if (tail != nullptr) {
          board_.removeItems(tail->getConnectionItems(Item::StopConnectionOption::VIA));
          for (int currentNetNumber : currentNetNumbers) board_.combineTraces(currentNetNumber);
        }
      }
    }
  }
  return true;
}

ItemSet TraceShover::getIgnoreItemsAtTiePins(const TileShape& traceShape, int layer,
                                             const std::vector<int>& netNumbers) {
  ItemSet result;
  for (searchtree::SearchTreeObject* currentObject : board_.overlappingObjects(traceShape, layer)) {
    if (auto* currentPin = dynamic_cast<Pin*>(currentObject)) {
      if (currentPin->sharesNetNo(netNumbers)) {
        ItemSet contacts = currentPin->getAllContacts(layer);
        result.insert(contacts.begin(), contacts.end());
      }
    }
  }
  return result;
}

PolylinePtr TraceShover::springOver(const PolylinePtr& polyline, int halfWidth, int layer,
                                    const std::vector<int>& netNumbers, int clearanceClassIndex,
                                    bool overConnectedPins, int recursionDepth,
                                    const PinSet* contactPins) {
  Item* foundObstacle = nullptr;
  IntBoxPtr foundObstacleBoundingBox;
  const searchtree::ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  const std::vector<int> emptyNets;
  const std::vector<int>& checkNetNoArr = contactPins == nullptr ? netNumbers : emptyNets;
  const int lineCount = static_cast<int>(polyline->lines.size());
  for (int i = 0; i < lineCount - 2; i++) {
    TileShapePtr currentShape = polyline->offsetShape(halfWidth, i);
    ItemSet obstacles = searchTree.overlappingItemsWithClearance(currentShape.get(), layer,
                                                                 checkNetNoArr, clearanceClassIndex);
    for (Item* currentItem : obstacles) {
      bool isObstacle;
      if (currentItem->sharesNetNo(netNumbers)) {
        auto* pin = dynamic_cast<Pin*>(currentItem);
        isObstacle = pin != nullptr && contactPins != nullptr && !contactPins->contains(pin);
      } else if (auto* area = dynamic_cast<ConductionArea*>(currentItem)) {
        isObstacle = area->getIsObstacle();
      } else if (auto* outline = dynamic_cast<BoardOutline*>(currentItem)) {
        isObstacle = outline->blocksTraceAt(*currentShape, layer, netNumbers, clearanceClassIndex);
      } else if (dynamic_cast<ViaObstacleArea*>(currentItem) != nullptr ||
                 dynamic_cast<ComponentObstacleArea*>(currentItem) != nullptr) {
        isObstacle = false;
      } else if (dynamic_cast<PolylineTrace*>(currentItem) != nullptr) {
        if (currentItem->isShoveFixed()) {
          isObstacle = true;
          for (Item* currentContact : currentItem->getNormalContacts()) {
            if (currentContact->sharesNetNo(netNumbers)) isObstacle = false;
          }
        } else {
          isObstacle = false;
        }
      } else {
        isObstacle = !currentItem->isRoutable();
      }
      if (isObstacle) {
        if (foundObstacle == nullptr) {
          foundObstacle = currentItem;
          foundObstacleBoundingBox = currentItem->boundingBox();
        } else if (foundObstacle != currentItem) {
          IntBoxPtr currentItemBoundingBox = currentItem->boundingBox();
          if (foundObstacleBoundingBox->intersects(*currentItemBoundingBox)) {
            if (currentItemBoundingBox->contains(*foundObstacleBoundingBox)) {
              foundObstacle = currentItem;
              foundObstacleBoundingBox = currentItemBoundingBox;
            } else if (!foundObstacleBoundingBox->contains(*currentItemBoundingBox)) {
              return nullptr;
            }
          }
        }
      }
    }
    if (foundObstacle != nullptr) break;
  }
  if (foundObstacle == nullptr) return polyline;
  auto* foundOutline = dynamic_cast<BoardOutline*>(foundObstacle);
  if (recursionDepth <= 0 || (foundOutline != nullptr && foundOutline->blocksNets(netNumbers)) ||
      (dynamic_cast<Trace*>(foundObstacle) != nullptr && !foundObstacle->isShoveFixed())) {
    board_.setShoveFailingObstacle(foundObstacle);
    return nullptr;
  }
  bool trySpringOver = true;
  if (!overConnectedPins) {
    for (Item* currentContact : foundObstacle->getAllContacts(layer)) {
      if (dynamic_cast<Trace*>(currentContact) != nullptr) {
        trySpringOver = false;
        break;
      }
    }
  }
  TileShapePtr obstacleShape;
  if (trySpringOver) {
    auto* obstacleArea = dynamic_cast<ObstacleArea*>(foundObstacle);
    if (obstacleArea != nullptr || dynamic_cast<Trace*>(foundObstacle) != nullptr) {
      if (foundObstacle->treeShapeCount(searchTree) == 1) {
        obstacleShape = foundObstacle->getTreeShape(searchTree, 0);
      } else if (obstacleArea != nullptr) {
        std::optional<std::vector<TileShapePtr>> convexShapes = obstacleArea->splitToConvex();
        if (convexShapes && convexShapes->size() == 1) {
          obstacleShape = as<TileShape>((*convexShapes)[0]->enlarge(searchTree.clearanceCompensationValue(
              obstacleArea->clearanceClassIndex(), layer)));
        } else {
          trySpringOver = false;
        }
      } else {
        trySpringOver = false;
      }
    } else if (auto* foundDrillItem = dynamic_cast<DrillItem*>(foundObstacle)) {
      obstacleShape = foundDrillItem->getTreeShapeOnLayer(searchTree, layer);
    }
  }
  if (!trySpringOver) {
    board_.setShoveFailingObstacle(foundObstacle);
    return nullptr;
  }
  TileShapePtr offsetShape;
  if (searchTree.isClearanceCompensationUsed()) {
    int offset = halfWidth + 1 +
                 searchTree.additionalClearance(clearanceClassIndex,
                                                foundObstacle->clearanceClassIndex(), layer);
    offsetShape = as<TileShape>(obstacleShape->enlarge(offset));
  } else {
    int offset = halfWidth + 1;
    double halfClOffset =
        0.5 * board_.clearanceValue(foundObstacle->clearanceClassIndex(), clearanceClassIndex, layer);
    if (!obstacleShape->isIntOctagon()) {
      offsetShape = as<TileShape>(obstacleShape->enlarge(halfClOffset));
      offsetShape = as<TileShape>(offsetShape->enlarge(halfClOffset));
      offsetShape = as<TileShape>(offsetShape->enlarge(offset));
    } else {
      offsetShape = as<TileShape>(obstacleShape->enlarge(offset + halfClOffset));
      offsetShape = as<TileShape>(offsetShape->enlarge(halfClOffset));
    }
  }
  const AngleRestriction angleRestriction = board_.rules->getTraceAngleRestriction();
  if (angleRestriction == AngleRestriction::NINETY_DEGREE) {
    offsetShape = offsetShape->boundingBox();
  } else if (angleRestriction == AngleRestriction::FORTYFIVE_DEGREE) {
    offsetShape = offsetShape->boundingOctagon();
  }
  if (offsetShape->containsInside(*polyline->firstCorner()) ||
      offsetShape->containsInside(*polyline->lastCorner())) {
    board_.setShoveFailingObstacle(foundObstacle);
    return nullptr;
  }
  std::vector<std::array<int, 2>> entries = offsetShape->entrancePoints(*polyline);
  if (entries.empty()) return polyline;
  if (entries.size() < 2) {
    board_.setShoveFailingObstacle(foundObstacle);
    return nullptr;
  }
  const int firstIntersectionSideNo = entries.front()[1];
  const int lastIntersectionSideNo = entries.back()[1];
  const int firstIntersectionLineNo = entries.front()[0];
  const int lastIntersectionLineNo = entries.back()[0];
  int sideDiff = lastIntersectionSideNo - firstIntersectionSideNo;
  if (sideDiff < 0) {
    sideDiff += offsetShape->borderLineCount();
  } else if (sideDiff == 0) {
    FloatPoint compareCorner = offsetShape->cornerApprox(firstIntersectionSideNo);
    FloatPoint firstIntersection =
        polyline->lines[static_cast<size_t>(firstIntersectionLineNo)]->intersectionApprox(
            *offsetShape->borderLine(firstIntersectionSideNo));
    FloatPoint secondIntersection =
        polyline->lines[static_cast<size_t>(lastIntersectionLineNo)]->intersectionApprox(
            *offsetShape->borderLine(lastIntersectionSideNo));
    if (compareCorner.distance(secondIntersection) < compareCorner.distance(firstIntersection)) {
      sideDiff += offsetShape->borderLineCount();
    }
  }
  std::vector<LinePtr> substituteLines(static_cast<size_t>(sideDiff + 3));
  substituteLines[0] = polyline->lines[static_cast<size_t>(firstIntersectionLineNo)];
  int currentEdgeLineNo = firstIntersectionSideNo;
  for (int i = 1; i <= sideDiff + 1; i++) {
    substituteLines[static_cast<size_t>(i)] = offsetShape->borderLine(currentEdgeLineNo);
    if (currentEdgeLineNo == offsetShape->borderLineCount() - 1) {
      currentEdgeLineNo = 0;
    } else {
      ++currentEdgeLineNo;
    }
  }
  substituteLines[static_cast<size_t>(sideDiff + 2)] =
      polyline->lines[static_cast<size_t>(lastIntersectionLineNo)];
  PolylinePtr substitutePolyline = Polyline::make(substituteLines);
  std::vector<PolylinePtr> pieces = offsetShape->cutout(*polyline);
  PolylinePtr result = substitutePolyline;
  if (!pieces.empty()) result = pieces[0]->combine(substitutePolyline);
  if (pieces.size() > 1) result = result->combine(pieces[1]);
  return springOver(result, halfWidth, layer, netNumbers, clearanceClassIndex, overConnectedPins,
                    recursionDepth - 1, contactPins);
}

PolylinePtr TraceShover::springOverObstacles(const PolylinePtr& polyline, int halfWidth, int layer,
                                             const std::vector<int>& netNumbers,
                                             int clearanceClassIndex, const PinSet* contactPins) {
  constexpr int maxSpringOverRecursionDepth = 20;
  PolylinePtr counterClockWiseResult =
      springOver(polyline, halfWidth, layer, netNumbers, clearanceClassIndex, true,
                 maxSpringOverRecursionDepth, contactPins);
  if (counterClockWiseResult == polyline) return polyline;
  PolylinePtr clockWiseResult =
      springOver(polyline->reverse(), halfWidth, layer, netNumbers, clearanceClassIndex, true,
                 maxSpringOverRecursionDepth, contactPins);
  PolylinePtr result;
  if (clockWiseResult && counterClockWiseResult) {
    if (clockWiseResult->lengthApprox() <= counterClockWiseResult->lengthApprox()) {
      result = clockWiseResult->reverse();
    } else {
      result = counterClockWiseResult;
    }
  } else if (clockWiseResult) {
    result = clockWiseResult->reverse();
  } else if (counterClockWiseResult) {
    result = counterClockWiseResult;
  }
  return result;
}

}  // namespace freerouting::board::optimize
