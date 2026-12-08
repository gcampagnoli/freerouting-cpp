// Port of app.freerouting.board.actions.ForcedViaInserter

#include "freerouting/board/actions/ForcedViaInserter.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/HoleSpacing.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <cmath>

namespace freerouting::board::actions {

using namespace geometry::planar;
using model::items::Pin;
using model::structure::AngleRestriction;
using model::structure::ShapeEntrySide;

namespace {

bool isNinetyDegree(const facade::RoutingBoard& board) {
  return board.rules->getTraceAngleRestriction() == AngleRestriction::NINETY_DEGREE;
}

TileShapePtr boundingTileShape(const Area& shape, bool ninetyDegree) {
  if (ninetyDegree) return shape.boundingBox();
  return shape.boundingOctagon();
}

}  // namespace

ForcedViaInserter::CheckDrillResult ForcedViaInserter::checkLayer(
    double viaRadius, int clearanceClassIndex, bool attachSmdAllowed, const TileShape& roomShape,
    const PointPtr& location, int layer, const std::vector<int>& netNumbers,
    int maxRecursionDepth, int maxViaRecursionDepth, facade::RoutingBoard& board,
    int traceHalfWidth, int traceClearanceClass, bool circularCopper) {
  if (viaRadius <= 0) return CheckDrillResult::DRILLABLE;
  IntPointPtr intLocation = as<IntPoint>(location);
  if (!intLocation) return CheckDrillResult::NOT_DRILLABLE;
  CirclePtr viaShape = Circle::make(intLocation, static_cast<int>(std::ceil(viaRadius)));
  double checkRadius = viaRadius +
                       0.5 * board.clearanceValue(clearanceClassIndex, clearanceClassIndex, layer) +
                       board.getMinTraceHalfWidth();
  const bool is90Degree = isNinetyDegree(board);
  TileShapePtr tileShape = boundingTileShape(*viaShape, is90Degree);
  tileShape = compensatePadShape(tileShape, clearanceClassIndex, layer, board);
  std::optional<ShapeEntrySide> fromSide = calculateFromSide(
      location->toFloat(), *tileShape, *roomShape.toSimplex(), checkRadius, is90Degree);
  if (!fromSide) return CheckDrillResult::NOT_DRILLABLE;
  ForcedPadRouter forcedPadRouter(board);
  CheckDrillResult viaResult = forcedPadRouter.checkForcedPad(
      tileShape, &*fromSide, layer, netNumbers, clearanceClassIndex, attachSmdAllowed, nullptr,
      maxRecursionDepth, maxViaRecursionDepth, false, nullptr, false,
      circularCopper ? viaShape.get() : nullptr);
  if (viaResult == CheckDrillResult::NOT_DRILLABLE) return viaResult;
  if (traceHalfWidth <= 0) return viaResult;
  CirclePtr startTraceCircle = Circle::make(intLocation, traceHalfWidth);
  TileShapePtr startTraceShape = boundingTileShape(*startTraceCircle, is90Degree);
  startTraceShape = compensatePadShape(startTraceShape, traceClearanceClass, layer, board);
  CheckDrillResult traceResult = forcedPadRouter.checkForcedPad(
      startTraceShape, &*fromSide, layer, netNumbers, traceClearanceClass, true, nullptr,
      maxRecursionDepth, maxViaRecursionDepth, false, nullptr, false, startTraceCircle.get());
  if (traceResult == CheckDrillResult::NOT_DRILLABLE) return traceResult;
  if (viaResult == CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD ||
      traceResult == CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD) {
    return CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD;
  }
  return CheckDrillResult::DRILLABLE;
}

bool ForcedViaInserter::check(const rules::ViaInfo& viaInfo, const PointPtr& location,
                              const std::vector<int>& netNumbers, int maxRecursionDepth,
                              int maxViaRecursionDepth, facade::RoutingBoard& board,
                              const std::vector<int>* tracePenHalfwidthArr,
                              int traceClearanceClassIndex, std::optional<bool> attachSmdAllowed) {
  const bool attach = attachSmdAllowed ? *attachSmdAllowed : viaInfo.attachSmdAllowed();
  VectorPtr translateVector = location->differenceBy(*Point::ZERO());
  const int calcFromSideOffset = board.getMinTraceHalfWidth();
  ForcedPadRouter forcedPadRouter(board);
  core::library::Padstack* viaPadstack = viaInfo.getPadstack();
  if (!rules::HoleSpacing::clear(&board, viaPadstack, *location)) return false;
  ShapePtr holeShape = holeCheckShape(*viaPadstack, location, board);
  const bool is90Degree = isNinetyDegree(board);
  for (int i = viaPadstack->fromLayer(); i <= viaPadstack->toLayer(); i++) {
    ShapePtr currentPadShape = viaPadstack->getShape(i);
    int currentClearanceClassIndex = viaInfo.getClearanceClassIndex();
    bool holeLayer = false;
    if (!currentPadShape) {
      if (!holeShape) continue;
      currentPadShape = holeShape;
      currentClearanceClassIndex = 0;
      holeLayer = true;
    } else {
      currentPadShape = as<Shape>(currentPadShape->translateBy(*translateVector));
    }
    TileShapePtr tileShape = boundingTileShape(*currentPadShape, is90Degree);
    tileShape = compensatePadShape(tileShape, currentClearanceClassIndex, i, board);
    ShapeEntrySide fromSide = forcedPadRouter.calcFromSide(*tileShape, location, i,
                                                           calcFromSideOffset,
                                                           currentClearanceClassIndex);
    if (forcedPadRouter.checkForcedPad(tileShape, &fromSide, i, netNumbers,
                                       currentClearanceClassIndex, attach, nullptr,
                                       maxRecursionDepth, maxViaRecursionDepth, false, nullptr,
                                       holeLayer, currentPadShape.get()) ==
        CheckDrillResult::NOT_DRILLABLE) {
      board.setShoveFailingLayer(i);
      return false;
    }
    if (currentClearanceClassIndex != 0 && holeShape) {
      TileShapePtr holeTile = boundingTileShape(*holeShape, is90Degree);
      if (forcedPadRouter.checkForcedPad(holeTile, &fromSide, i, netNumbers, 0, attach, nullptr,
                                         maxRecursionDepth, maxViaRecursionDepth, false, nullptr,
                                         true, holeShape.get()) ==
          CheckDrillResult::NOT_DRILLABLE) {
        board.setShoveFailingLayer(i);
        return false;
      }
    }
    IntPointPtr tracePoint = as<IntPoint>(location);
    if (tracePenHalfwidthArr != nullptr && i < static_cast<int>(tracePenHalfwidthArr->size()) &&
        (*tracePenHalfwidthArr)[static_cast<size_t>(i)] > 0 && tracePoint) {
      CirclePtr startTraceCircle =
          Circle::make(tracePoint, (*tracePenHalfwidthArr)[static_cast<size_t>(i)]);
      TileShapePtr startTraceShape = boundingTileShape(*startTraceCircle, is90Degree);
      startTraceShape = compensatePadShape(startTraceShape, traceClearanceClassIndex, i, board);
      if (forcedPadRouter.checkForcedPad(startTraceShape, &fromSide, i, netNumbers,
                                         traceClearanceClassIndex, true, nullptr,
                                         maxRecursionDepth, maxViaRecursionDepth, false, nullptr,
                                         false, startTraceCircle.get()) ==
          CheckDrillResult::NOT_DRILLABLE) {
        board.setShoveFailingLayer(i);
        return false;
      }
    }
  }
  return true;
}

bool ForcedViaInserter::insert(const rules::ViaInfo& viaInfo, const PointPtr& location,
                               const std::vector<int>& netNumbers, int traceClearanceClassIndex,
                               const std::vector<int>& tracePenHalfwidthArr,
                               int maxRecursionDepth, int maxViaRecursionDepth,
                               facade::RoutingBoard& board, std::optional<bool> attachSmdAllowed) {
  const bool attach = attachSmdAllowed ? *attachSmdAllowed : viaInfo.attachSmdAllowed();
  VectorPtr translateVector = location->differenceBy(*Point::ZERO());
  const int calcFromSideOffset = board.getMinTraceHalfWidth();
  ForcedPadRouter forcedPadRouter(board);
  core::library::Padstack* viaPadstack = viaInfo.getPadstack();
  if (!rules::HoleSpacing::clear(&board, viaPadstack, *location)) return false;
  ShapePtr holeShape = holeCheckShape(*viaPadstack, location, board);
  const bool is90Degree = isNinetyDegree(board);
  for (int i = viaPadstack->fromLayer(); i <= viaPadstack->toLayer(); i++) {
    ShapePtr currentPadShape = viaPadstack->getShape(i);
    int currentClearanceClassIndex = viaInfo.getClearanceClassIndex();
    bool holeLayer = false;
    if (!currentPadShape) {
      if (!holeShape) continue;
      currentPadShape = holeShape;
      currentClearanceClassIndex = 0;
      holeLayer = true;
    } else {
      currentPadShape = as<Shape>(currentPadShape->translateBy(*translateVector));
    }
    CirclePtr startTraceCircle;
    IntPointPtr point = as<IntPoint>(location);
    if (tracePenHalfwidthArr[static_cast<size_t>(i)] > 0 && point) {
      startTraceCircle = Circle::make(point, tracePenHalfwidthArr[static_cast<size_t>(i)]);
    }
    TileShapePtr tileShape = boundingTileShape(*currentPadShape, is90Degree);
    TileShapePtr startTraceShape;
    if (startTraceCircle) startTraceShape = boundingTileShape(*startTraceCircle, is90Degree);
    tileShape = compensatePadShape(tileShape, currentClearanceClassIndex, i, board);
    ShapeEntrySide fromSide = forcedPadRouter.calcFromSide(*tileShape, location, i,
                                                           calcFromSideOffset,
                                                           currentClearanceClassIndex);
    if (!forcedPadRouter.forcedPad(tileShape, &fromSide, i, netNumbers, currentClearanceClassIndex,
                                   attach, nullptr, maxRecursionDepth, maxViaRecursionDepth,
                                   holeLayer, currentPadShape.get())) {
      board.setShoveFailingLayer(i);
      return false;
    }
    if (currentClearanceClassIndex != 0 && holeShape) {
      TileShapePtr holeTile = boundingTileShape(*holeShape, is90Degree);
      if (!forcedPadRouter.forcedPad(holeTile, &fromSide, i, netNumbers, 0, attach, nullptr,
                                     maxRecursionDepth, maxViaRecursionDepth, true,
                                     holeShape.get())) {
        board.setShoveFailingLayer(i);
        return false;
      }
    }
    if (startTraceShape) {
      startTraceShape = compensatePadShape(startTraceShape, traceClearanceClassIndex, i, board);
      if (!forcedPadRouter.forcedPad(startTraceShape, &fromSide, i, netNumbers,
                                     traceClearanceClassIndex, true, nullptr, maxRecursionDepth,
                                     maxViaRecursionDepth, false, startTraceCircle.get())) {
        board.setShoveFailingLayer(i);
        return false;
      }
    }
  }
  board.insertVia(viaPadstack, location, netNumbers, viaInfo.getClearanceClassIndex(),
                  model::structure::FixedState::UNFIXED, attach);
  return true;
}

bool ForcedViaInserter::holeInSmdPad(facade::RoutingBoard& board,
                                     const core::library::Padstack& viaPadstack,
                                     const PointPtr& location, const std::vector<int>& netNumbers) {
  double drillRadius = viaPadstack.getDrillRadius();
  IntPointPtr center = as<IntPoint>(location);
  if (drillRadius <= 0 || !center) return false;
  CirclePtr hole = Circle::make(center, static_cast<int>(std::ceil(drillRadius)));
  for (int layer = viaPadstack.fromLayer(); layer <= viaPadstack.toLayer(); layer++) {
    for (searchtree::SearchTreeObject* found : board.overlappingObjects(*hole, layer)) {
      auto* pin = dynamic_cast<Pin*>(found);
      if (pin != nullptr && pin->drillAllowed() && !pin->viaMayAttach() &&
          pin->sharesNetNo(netNumbers)) {
        ShapePtr pad = pin->getShapeOnLayer(layer);
        if (pad && pad->intersects(*hole)) return true;
      }
    }
  }
  return false;
}

TileShapePtr ForcedViaInserter::compensatePadShape(const TileShapePtr& shape,
                                                   int clearanceClassIndex, int layer,
                                                   facade::RoutingBoard& board) {
  int compensation = board.searchTreeManager->getDefaultTree().clearanceCompensationValue(
      clearanceClassIndex, layer);
  if (compensation == 0) return shape;
  if (auto box = as<IntBox>(shape)) return box->offset(compensation);
  return as<TileShape>(shape->enlarge(compensation));
}

ShapePtr ForcedViaInserter::holeCheckShape(const core::library::Padstack& padstack,
                                           const PointPtr& location, facade::RoutingBoard& board) {
  int holeClearance = board.rules->getHoleClearance();
  IntPointPtr center = as<IntPoint>(location);
  if (holeClearance <= 0 || !center) return nullptr;
  double drillRadius = padstack.getDrillRadius();
  if (drillRadius <= 0) return nullptr;
  return Circle::make(center, static_cast<int>(std::ceil(drillRadius + holeClearance + 10)));
}

std::optional<ShapeEntrySide> ForcedViaInserter::calculateFromSide(const FloatPoint& viaLocation,
                                                                   const TileShape& viaShape,
                                                                   const TileShape& roomShape,
                                                                   double dist, bool is90Degree) {
  IntBoxPtr viaBox = viaShape.boundingBox();
  for (int i = 0; i < 4; i++) {
    FloatPoint checkPoint;
    double borderX;
    double borderY;
    switch (i) {
      case 0:
        checkPoint = FloatPoint(viaLocation.x, viaLocation.y - dist);
        borderX = viaLocation.x;
        borderY = viaBox->ll->y;
        break;
      case 1:
        checkPoint = FloatPoint(viaLocation.x + dist, viaLocation.y);
        borderX = viaBox->ur->x;
        borderY = viaLocation.y;
        break;
      case 2:
        checkPoint = FloatPoint(viaLocation.x, viaLocation.y + dist);
        borderX = viaLocation.x;
        borderY = viaBox->ur->y;
        break;
      default:
        checkPoint = FloatPoint(viaLocation.x - dist, viaLocation.y);
        borderX = viaBox->ll->x;
        borderY = viaLocation.y;
        break;
    }
    if (roomShape.contains(checkPoint)) {
      int fromSideIndex = is90Degree ? i : 2 * i;
      return ShapeEntrySide(fromSideIndex, FloatPoint(borderX, borderY));
    }
  }
  if (is90Degree) return std::nullopt;
  dist = dist / Limits::sqrt2;
  double borderDist = viaBox->maxWidth() / (2 * Limits::sqrt2);
  for (int i = 0; i < 4; i++) {
    FloatPoint checkPoint;
    double borderX;
    double borderY;
    switch (i) {
      case 0:
        checkPoint = FloatPoint(viaLocation.x + dist, viaLocation.y - dist);
        borderX = viaLocation.x + borderDist;
        borderY = viaLocation.y - borderDist;
        break;
      case 1:
        checkPoint = FloatPoint(viaLocation.x + dist, viaLocation.y + dist);
        borderX = viaLocation.x + borderDist;
        borderY = viaLocation.y + borderDist;
        break;
      case 2:
        checkPoint = FloatPoint(viaLocation.x - dist, viaLocation.y + dist);
        borderX = viaLocation.x - borderDist;
        borderY = viaLocation.y + borderDist;
        break;
      default:
        checkPoint = FloatPoint(viaLocation.x - dist, viaLocation.y - dist);
        borderX = viaLocation.x - borderDist;
        borderY = viaLocation.y - borderDist;
        break;
    }
    if (roomShape.contains(checkPoint)) {
      return ShapeEntrySide(2 * i + 1, FloatPoint(borderX, borderY));
    }
  }
  return std::nullopt;
}

bool ForcedViaInserter::crowdsOwnPad(facade::RoutingBoard& board,
                                     const core::library::Padstack& viaPadstack,
                                     int viaClearanceClass, const PointPtr& location,
                                     int netNumber) {
  IntPointPtr center = as<IntPoint>(location);
  if (!center) return false;
  for (int layer = viaPadstack.fromLayer(); layer <= viaPadstack.toLayer(); layer++) {
    ConvexShapePtr viaShape = viaPadstack.getShape(layer);
    if (!viaShape) continue;
    int radius = static_cast<int>(std::ceil(0.5 * viaShape->maxWidth()));
    int reach = board.rules->clearanceMatrix.maxValue(viaClearanceClass, layer);
    if (reach <= 0) continue;
    CirclePtr searchCircle = Circle::make(center, radius + reach);
    for (searchtree::SearchTreeObject* found : board.overlappingObjects(*searchCircle, layer)) {
      auto* pin = dynamic_cast<Pin*>(found);
      if (pin == nullptr || !pin->containsNet(netNumber) || pin->viaMayAttach()) continue;
      ShapePtr pad = pin->getShapeOnLayer(layer);
      if (!pad) continue;
      int clearance = board.rules->clearanceMatrix.getValue(pin->clearanceClassIndex(),
                                                            viaClearanceClass, layer, false);
      if (clearance > 0 && pad->intersects(*Circle::make(center, radius + clearance))) return true;
    }
  }
  return false;
}

}  // namespace freerouting::board::actions
