// Port of app.freerouting.board.actions.ForcedPadRouter

#include "freerouting/FastCast.hpp"
#include "freerouting/board/actions/ForcedPadRouter.hpp"

#include "freerouting/board/actions/DrillItemMover.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/ShapeAndEntrySide.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/TraceShover.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/searchtree/ShapeTraceEntries.hpp"
#include "freerouting/board/state/ChangedArea.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

namespace freerouting::board::actions {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;
using model::items::Pin;
using model::items::Via;
using model::structure::ShapeAndEntrySide;
using model::trace::PolylineTrace;

namespace {

TileShapePtr calcCheckShapeForFromSide(const PointPtr& shapeCenter, const Line& borderLine) {
  FloatPoint shapeCenterFloat = shapeCenter->toFloat();
  FloatPoint offsetProjection = shapeCenterFloat.projectionApprox(borderLine);
  DirectionPtr currentDirection = borderLine.direction();
  std::vector<LinePtr> lines{Line::make(shapeCenter, *currentDirection),
                             Line::make(shapeCenter, *currentDirection->turn45Degree(2)),
                             Line::make(offsetProjection.round(), *currentDirection)};
  PolylinePtr checkLine = Polyline::make(lines);
  return checkLine->offsetShape(1, 0);
}

void removeIgnored(model::items::ItemSet& obstacles,
                   const std::vector<model::items::Item*>* ignoreItems) {
  if (ignoreItems == nullptr) return;
  for (model::items::Item* item : *ignoreItems) obstacles.erase(item);
}

}  // namespace

bool ForcedPadRouter::inFrontOfPad(const Line& line, const TileShape& padShape, int fromSide,
                                   int width, bool withSides) {
  if (!padShape.isIntOctagon()) return true;
  IntOctagonPtr octPtr = padShape.boundingOctagon();
  const IntOctagon& pad = *octPtr;
  const IntPoint& lineA = *line.a;
  const IntPoint& lineB = *line.b;
  const double diagWidth = width * std::sqrt(2.0);
  const int minX = std::min(lineA.x, lineB.x);
  const int maxX = std::max(lineA.x, lineB.x);
  const int minY = std::min(lineA.y, lineB.y);
  const int maxY = std::max(lineA.y, lineB.y);
  const int minDiff = std::min(lineA.x - lineA.y, lineB.x - lineB.y);
  const int maxDiff = std::max(lineA.x - lineA.y, lineB.x - lineB.y);
  const int minSum = std::min(lineA.x + lineA.y, lineB.x + lineB.y);
  const int maxSum = std::max(lineA.x + lineA.y, lineB.x + lineB.y);
  bool result;
  switch (fromSide) {
    case 0:
      result = minY >= pad.topY + width || maxDiff <= pad.upperLeftDiagonalX - diagWidth ||
               minSum >= pad.upperRightDiagonalX + diagWidth;
      if (withSides && !result) {
        result = (maxX <= pad.leftX - width && minDiff <= pad.upperLeftDiagonalX - diagWidth) ||
                 (minX >= pad.rightX + width && minSum >= pad.upperRightDiagonalX + diagWidth);
      }
      break;
    case 1:
      result = minY >= pad.topY + width || maxDiff <= pad.upperLeftDiagonalX - diagWidth ||
               maxX <= pad.leftX - width;
      if (withSides && !result) {
        result = (minX <= pad.leftX - width && maxSum <= pad.lowerLeftDiagonalX - diagWidth) ||
                 (maxY >= pad.topY + width && minSum >= pad.upperRightDiagonalX + diagWidth);
      }
      break;
    case 2:
      result = maxX <= pad.leftX - width || maxDiff <= pad.upperLeftDiagonalX - diagWidth ||
               maxSum <= pad.lowerLeftDiagonalX - diagWidth;
      if (withSides && !result) {
        result = (maxY <= pad.bottomY - width && minSum <= pad.lowerLeftDiagonalX - diagWidth) ||
                 (minY >= pad.topY + width && minDiff <= pad.upperLeftDiagonalX - diagWidth);
      }
      break;
    case 3:
      result = maxX <= pad.leftX - width || maxY <= pad.bottomY - width ||
               maxSum <= pad.lowerLeftDiagonalX - diagWidth;
      if (withSides && !result) {
        result = (minY <= pad.bottomY - width && minDiff >= pad.lowerRightDiagonalX + diagWidth) ||
                 (minX <= pad.leftX - width && maxDiff <= pad.upperLeftDiagonalX - diagWidth);
      }
      break;
    case 4:
      result = maxY <= pad.bottomY - width || maxSum <= pad.lowerLeftDiagonalX - diagWidth ||
               minDiff >= pad.lowerRightDiagonalX + diagWidth;
      if (withSides && !result) {
        result = (minX >= pad.rightX + width && maxDiff >= pad.lowerRightDiagonalX + diagWidth) ||
                 (maxX <= pad.leftX - width && minSum <= pad.lowerLeftDiagonalX - diagWidth);
      }
      break;
    case 5:
      result = maxY <= pad.bottomY - width || minX >= pad.rightX + width ||
               minDiff >= pad.lowerRightDiagonalX + diagWidth;
      if (withSides && !result) {
        result = (maxX >= pad.rightX + width && minSum >= pad.upperRightDiagonalX + diagWidth) ||
                 (minY <= pad.bottomY - width && maxSum <= pad.lowerLeftDiagonalX - diagWidth);
      }
      break;
    case 6:
      result = minX >= pad.rightX + width || minSum >= pad.upperRightDiagonalX + diagWidth ||
               minDiff >= pad.lowerRightDiagonalX + diagWidth;
      if (withSides && !result) {
        result = (maxY <= pad.bottomY - width && maxDiff >= pad.lowerRightDiagonalX + diagWidth) ||
                 (minY >= pad.topY + width && maxSum >= pad.upperRightDiagonalX + diagWidth);
      }
      break;
    case 7:
      result = minY >= pad.topY + width || minSum >= pad.upperRightDiagonalX + diagWidth ||
               minX >= pad.rightX + width;
      if (withSides && !result) {
        result = (maxY >= pad.topY + width && maxDiff <= pad.upperLeftDiagonalX - diagWidth) ||
                 (maxX >= pad.rightX + width && minDiff >= pad.lowerRightDiagonalX + diagWidth);
      }
      break;
    default:
      logger::warn("ForcedPadAlgo.in_front_of_pad: fromSide out of range");
      result = true;
      break;
  }
  return result;
}

ForcedPadRouter::CheckDrillResult ForcedPadRouter::checkForcedPad(
    const TileShapePtr& padShape, const ShapeEntrySide* fromSide, int layer,
    const std::vector<int>& netNumbers, int clearanceClassIndex, bool copperSharingAllowed,
    const std::vector<Item*>* ignoreItems, int maxRecursionDepth, int maxViaRecursionDepth,
    bool checkOnlyFront, const datastructures::TimeLimit* timeLimit, bool holeOnly,
    const Shape* exactPadShape) {
  if (!padShape->isContainedIn(*board_.getBoundingBox())) {
    board_.setShoveFailingObstacle(board_.getOutline());
    return CheckDrillResult::NOT_DRILLABLE;
  }
  const searchtree::ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  searchtree::ShapeTraceEntries shapeEntries(padShape, layer, netNumbers, clearanceClassIndex,
                                             fromSide, board_);
  model::items::ItemSet obstacles = searchTree.overlappingItemsWithClearance(
      padShape.get(), layer, {}, clearanceClassIndex, exactPadShape);
  removeIgnored(obstacles, ignoreItems);
  if (!shapeEntries.storeItems(obstacles, true, copperSharingAllowed, holeOnly)) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return CheckDrillResult::NOT_DRILLABLE;
  }
  for (Via* currentShoveVia : shapeEntries.shoveViaList) {
    if (maxViaRecursionDepth <= 0) {
      board_.setShoveFailingObstacle(currentShoveVia);
      return CheckDrillResult::NOT_DRILLABLE;
    }
    std::vector<IntPointPtr> newViaCenter = DrillItemMover::tryShoveViaPoints(
        padShape, layer, *currentShoveVia, clearanceClassIndex, false, board_);
    if (newViaCenter.empty()) {
      board_.setShoveFailingObstacle(currentShoveVia);
      return CheckDrillResult::NOT_DRILLABLE;
    }
    VectorPtr delta = newViaCenter[0]->differenceBy(*currentShoveVia->getCenter());
    std::vector<Item*> checkIgnoreItems;
    if (!DrillItemMover::check(*currentShoveVia, *delta, maxRecursionDepth,
                               maxViaRecursionDepth - 1, &checkIgnoreItems, board_, timeLimit)) {
      return CheckDrillResult::NOT_DRILLABLE;
    }
  }
  CheckDrillResult result = CheckDrillResult::DRILLABLE;
  if (copperSharingAllowed) {
    for (Item* currentObstacle : obstacles) {
      if (dynamic_cast<Pin*>(currentObstacle) != nullptr) {
        result = CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD;
        break;
      }
    }
  }
  if (shapeEntries.substituteTraceCount() == 0) return result;
  if (maxRecursionDepth <= 0 || shapeEntries.stackDepth() > 1) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return CheckDrillResult::NOT_DRILLABLE;
  }
  optimize::TraceShover shoveTraceAlgo(board_);
  const bool isOrthogonalMode = fastCast<const IntBox>(padShape.get()) != nullptr;
  for (;;) {
    std::shared_ptr<PolylineTrace> currentSubstituteTrace = shapeEntries.nextSubstituteTracePiece();
    if (!currentSubstituteTrace) break;
    for (int i = 0; i < currentSubstituteTrace->tileShapeCount(); i++) {
      const LinePtr& currentLine = currentSubstituteTrace->polyline()->lines[static_cast<size_t>(i + 1)];
      DirectionPtr currentDirection = currentLine->direction();
      bool isInFront = true;
      if (checkOnlyFront) {
        isInFront = inFrontOfPad(*currentLine, *padShape, fromSide->no,
                                 currentSubstituteTrace->getHalfWidth(), true);
      }
      if (isInFront) {
        ShapeAndEntrySide current(*currentSubstituteTrace, i, isOrthogonalMode, true);
        if (!shoveTraceAlgo.check(current.shape,
                                  current.fromSide ? &*current.fromSide : nullptr,
                                  currentDirection.get(), layer, currentSubstituteTrace->netNumbers,
                                  currentSubstituteTrace->clearanceClassIndex(),
                                  maxRecursionDepth - 1, maxViaRecursionDepth, 0, timeLimit)) {
          return CheckDrillResult::NOT_DRILLABLE;
        }
      }
    }
  }
  return result;
}

bool ForcedPadRouter::forcedPad(const TileShapePtr& padShape, const ShapeEntrySide* fromSide,
                                int layer, const std::vector<int>& netNumbers,
                                int clearanceClassIndex, bool copperSharingAllowed,
                                const std::vector<Item*>* ignoreItems, int maxRecursionDepth,
                                int maxViaRecursionDepth, bool holeOnly,
                                const Shape* exactPadShape) {
  if (padShape->isEmpty()) {
    logger::warn("ShoveTraceAux.forced_pad: padShape is empty");
    return true;
  }
  if (!padShape->isContainedIn(*board_.getBoundingBox())) {
    board_.setShoveFailingObstacle(board_.getOutline());
    return false;
  }
  if (!DrillItemMover::shoveVias(padShape, fromSide, layer, netNumbers, clearanceClassIndex,
                                 ignoreItems, maxRecursionDepth, maxViaRecursionDepth, false,
                                 board_, exactPadShape)) {
    return false;
  }
  const searchtree::ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  searchtree::ShapeTraceEntries shapeEntries(padShape, layer, netNumbers, clearanceClassIndex,
                                             fromSide, board_);
  model::items::ItemSet obstacles = searchTree.overlappingItemsWithClearance(
      padShape.get(), layer, {}, clearanceClassIndex, exactPadShape);
  removeIgnored(obstacles, ignoreItems);
  bool obstaclesShovable = shapeEntries.storeItems(obstacles, true, copperSharingAllowed, holeOnly) &&
                           shapeEntries.shoveViaList.empty();
  if (!obstaclesShovable) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  if (shapeEntries.substituteTraceCount() == 0) return true;
  if (maxRecursionDepth <= 0) {
    board_.setShoveFailingObstacle(shapeEntries.getFoundObstacle());
    return false;
  }
  bool tailsExistBefore = board_.containsTraceTails(obstacles, netNumbers);
  shapeEntries.cutoutTraces(obstacles);
  const bool isOrthogonalMode = fastCast<const IntBox>(padShape.get()) != nullptr;
  optimize::TraceShover shoveTraceAlgo(board_);
  for (;;) {
    std::shared_ptr<PolylineTrace> currentSubstituteTrace = shapeEntries.nextSubstituteTracePiece();
    if (!currentSubstituteTrace) break;
    if (currentSubstituteTrace->firstCorner()->equals(*currentSubstituteTrace->lastCorner())) {
      continue;
    }
    const std::vector<int> currentNetNumbers = currentSubstituteTrace->netNumbers;
    for (int i = 0; i < currentSubstituteTrace->tileShapeCount(); i++) {
      ShapeAndEntrySide current(*currentSubstituteTrace, i, isOrthogonalMode, false);
      if (!shoveTraceAlgo.insert(current.shape, current.fromSide ? &*current.fromSide : nullptr,
                                 layer, currentNetNumbers,
                                 currentSubstituteTrace->clearanceClassIndex(), ignoreItems,
                                 maxRecursionDepth - 1, maxViaRecursionDepth, 0)) {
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
    IntOctagonPtr optArea = board_.changedArea ? board_.changedArea->getArea(layer) : nullptr;
    try {
      currentSubstituteTrace->normalize(optArea.get());
    } catch (const std::exception& e) {
      logger::error("Couldn't normalize trace.", &e);
    }
    if (!tailsExistBefore) {
      for (int i = 0; i < 2; i++) {
        model::items::Trace* tail = board_.getTraceTail(endCorners[i], layer, currentNetNumbers);
        if (tail != nullptr) {
          board_.removeItems(tail->getConnectionItems(Item::StopConnectionOption::VIA));
          for (int currentNetNumber : currentNetNumbers) board_.combineTraces(currentNetNumber);
        }
      }
    }
  }
  return true;
}

model::structure::ShapeEntrySide ForcedPadRouter::calcFromSide(const TileShape& shape,
                                                               const PointPtr& shapeCenter,
                                                               int layer, int offset,
                                                               int clearanceClassIndex) {
  TileShapePtr offsetShape = as<TileShape>(shape.offset(offset));
  for (int i = 0; i < offsetShape->borderLineCount(); i++) {
    TileShapePtr checkShape = calcCheckShapeForFromSide(shapeCenter, *offsetShape->borderLine(i));
    if (board_.checkTraceShape(checkShape, layer, {}, clearanceClassIndex, nullptr)) {
      return ShapeEntrySide(i, std::nullopt);
    }
  }
  for (int i = 0; i < offsetShape->borderLineCount(); i++) {
    TileShapePtr checkShape = calcCheckShapeForFromSide(shapeCenter, *offsetShape->borderLine(i));
    if (board_.checkTraceShape(checkShape, layer, {}, 0, nullptr)) {
      return ShapeEntrySide(i, std::nullopt);
    }
  }
  return ShapeEntrySide::notCalculated();
}

}  // namespace freerouting::board::actions
