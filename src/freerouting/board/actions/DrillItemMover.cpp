// Port of app.freerouting.board.actions.DrillItemMover

#include "freerouting/board/actions/DrillItemMover.hpp"

#include "freerouting/board/actions/ForcedPadRouter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/searchtree/ShapeTraceEntries.hpp"
#include "freerouting/datastructures/TimeLimit.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/HoleSpacing.hpp"

#include <algorithm>
#include <set>

namespace freerouting::board::actions {

using namespace geometry::planar;
using model::items::ConductionArea;
using model::items::DrillItem;
using model::items::Item;
using model::items::Via;
using model::structure::AngleRestriction;
using model::structure::ShapeEntrySide;

namespace {

/// The tile shape of drillItem's tree shape currentShape moved by vector.
TileShapePtr movedTileShape(const TileShapePtr& currentShape, const Vector& vector,
                            facade::RoutingBoard& board) {
  AreaPtr newShape = currentShape->translateBy(vector);
  if (board.rules->getTraceAngleRestriction() == AngleRestriction::NINETY_DEGREE) {
    return newShape->boundingBox();
  }
  return newShape->boundingOctagon();
}

}  // namespace

bool DrillItemMover::check(DrillItem& drillItem, const Vector& vector, int maxRecursionDepth,
                           int maxViaRecursionDepth, std::vector<Item*>* ignoreItems,
                           facade::RoutingBoard& board,
                           const datastructures::TimeLimit* timeLimit) {
  if (timeLimit != nullptr && timeLimit->limitExceeded()) return false;
  if (drillItem.isShoveFixed()) return false;
  for (Item* currentContact : drillItem.getNormalContacts()) {
    if (dynamic_cast<model::items::Trace*>(currentContact) == nullptr &&
        dynamic_cast<ConductionArea*>(currentContact) == nullptr) {
      return false;
    }
  }
  std::vector<Item*> localIgnoreItems;
  std::vector<Item*>& effectiveIgnoreItems = ignoreItems == nullptr ? localIgnoreItems : *ignoreItems;
  effectiveIgnoreItems.push_back(&drillItem);
  ForcedPadRouter forcedPadRouter(board);
  bool attachAllowed = false;
  if (auto* via = dynamic_cast<Via*>(&drillItem)) {
    attachAllowed = via->attachAllowed;
    if (via->getPadstack() != nullptr) {
      std::set<const Item*> ignoreSet(effectiveIgnoreItems.begin(), effectiveIgnoreItems.end());
      if (!rules::HoleSpacing::clear(&board, via->getPadstack(),
                                     *via->getCenter()->translateBy(vector), via, &ignoreSet)) {
        return false;
      }
    }
  }
  const searchtree::ShapeSearchTree& searchTree = board.searchTreeManager->getDefaultTree();
  for (int currentLayer = drillItem.firstLayer(); currentLayer <= drillItem.lastLayer();
       currentLayer++) {
    int currentInd = currentLayer - drillItem.firstLayer();
    TileShapePtr currentShape = drillItem.getTreeShape(searchTree, currentInd);
    if (!currentShape) continue;
    TileShapePtr currentTileShape = movedTileShape(currentShape, vector, board);
    ShapeEntrySide fromSide(*drillItem.getCenter(), *currentTileShape);
    ShapePtr exactShape =
        board.rules->isExactCopper() ? movedCopper(drillItem, currentInd, vector, board) : nullptr;
    if (forcedPadRouter.checkForcedPad(currentTileShape, &fromSide, currentLayer,
                                       drillItem.netNumbers, drillItem.clearanceClassIndex(),
                                       attachAllowed, &effectiveIgnoreItems, maxRecursionDepth,
                                       maxViaRecursionDepth, true, timeLimit, false,
                                       exactShape.get()) ==
        ForcedPadRouter::CheckDrillResult::NOT_DRILLABLE) {
      return false;
    }
  }
  return true;
}

bool DrillItemMover::insert(DrillItem& drillItem, const Vector& vector, int maxRecursionDepth,
                            int maxViaRecursionDepth, IntOctagonPtr tidyRegion,
                            facade::RoutingBoard& board) {
  if (tidyRegion) {
    return insertJoiningTidyRegion(drillItem, vector, maxRecursionDepth, maxViaRecursionDepth,
                                   &tidyRegion, board);
  }
  return insertJoiningTidyRegion(drillItem, vector, maxRecursionDepth, maxViaRecursionDepth,
                                 nullptr, board);
}

bool DrillItemMover::insertJoiningTidyRegion(DrillItem& drillItem, const Vector& vector,
                                             int maxRecursionDepth, int maxViaRecursionDepth,
                                             IntOctagonPtr* tidyRegionHolder,
                                             facade::RoutingBoard& board) {
  if (drillItem.isShoveFixed()) return false;
  bool attachAllowed = false;
  if (auto* via = dynamic_cast<Via*>(&drillItem)) {
    attachAllowed = via->attachAllowed;
    if (via->getPadstack() != nullptr &&
        !rules::HoleSpacing::clear(&board, via->getPadstack(),
                                   *via->getCenter()->translateBy(vector), via)) {
      return false;
    }
  }
  ForcedPadRouter forcedPadRouter(board);
  std::vector<Item*> ignoreItems{&drillItem};
  const searchtree::ShapeSearchTree& searchTree = board.searchTreeManager->getDefaultTree();
  for (int currentLayer = drillItem.firstLayer(); currentLayer <= drillItem.lastLayer();
       currentLayer++) {
    int currentInd = currentLayer - drillItem.firstLayer();
    TileShapePtr currentShape = drillItem.getTreeShape(searchTree, currentInd);
    if (!currentShape) continue;
    TileShapePtr currentTileShape = movedTileShape(currentShape, vector, board);
    if (tidyRegionHolder != nullptr && *tidyRegionHolder) {
      *tidyRegionHolder = (*tidyRegionHolder)->unionWith(*currentTileShape->boundingOctagon());
    }
    ShapeEntrySide fromSide(*drillItem.getCenter(), *currentTileShape);
    ShapePtr exactShape =
        board.rules->isExactCopper() ? movedCopper(drillItem, currentInd, vector, board) : nullptr;
    if (!forcedPadRouter.forcedPad(currentTileShape, &fromSide, currentLayer, drillItem.netNumbers,
                                   drillItem.clearanceClassIndex(), attachAllowed, &ignoreItems,
                                   maxRecursionDepth, maxViaRecursionDepth, false,
                                   exactShape.get())) {
      return false;
    }
    IntBoxPtr currentBoundingBox = currentShape->boundingBox();
    for (int j = 0; j < 4; j++) {
      board.joinChangedArea(currentBoundingBox->cornerApprox(j), currentLayer);
    }
  }
  drillItem.moveBy(vector);
  return true;
}

ShapePtr DrillItemMover::movedCopper(DrillItem& drillItem, int index, const Vector& vector,
                                     const facade::RoutingBoard& board) {
  const searchtree::ShapeSearchTree& tree = board.searchTreeManager->getDefaultTree();
  ShapePtr copper = drillItem.getShape(index);
  auto circle = as<Circle>(copper);
  auto tile = as<TileShape>(copper);
  if (!circle && !tile) return nullptr;
  int layer = drillItem.shapeLayer(index);
  int grow = tree.clearanceCompensationValue(drillItem.clearanceClassIndex(), layer) +
             tree.drillHoleClearanceDelta(drillItem, copper.get(), layer);
  if (circle) return circle->translateBy(vector)->enlarge(grow);
  if (grow != 0) return nullptr;
  return as<Shape>(tile->translateBy(vector));
}

bool DrillItemMover::shoveVias(const TileShapePtr& obstacleShape, const ShapeEntrySide* fromSide,
                               int layer, const std::vector<int>& netNumbers,
                               int clearanceClassIndex, const std::vector<Item*>* ignoreItems,
                               int maxRecursionDepth, int maxViaRecursionDepth,
                               bool copperSharingAllowed, facade::RoutingBoard& board,
                               const Shape* exactShape) {
  const searchtree::ShapeSearchTree& searchTree = board.searchTreeManager->getDefaultTree();
  searchtree::ShapeTraceEntries shapeEntries(obstacleShape, layer, netNumbers, clearanceClassIndex,
                                             fromSide, board);
  model::items::ItemSet obstacles = searchTree.overlappingItemsWithClearance(
      obstacleShape.get(), layer, {}, clearanceClassIndex, exactShape);
  if (!shapeEntries.storeItems(obstacles, false, copperSharingAllowed)) return true;
  if (ignoreItems != nullptr) {
    std::erase_if(shapeEntries.shoveViaList, [&](Via* v) {
      return std::find(ignoreItems->begin(), ignoreItems->end(), static_cast<Item*>(v)) !=
             ignoreItems->end();
    });
  }
  if (shapeEntries.shoveViaList.empty()) return true;
  double shapeRadius = 0.5 * obstacleShape->boundingBox()->minWidth();
  for (Via* currentVia : shapeEntries.shoveViaList) {
    if (currentVia->sharesNetNo(netNumbers)) continue;
    if (maxViaRecursionDepth <= 0) return true;
    std::vector<IntPointPtr> tryViaCenters =
        tryShoveViaPoints(obstacleShape, layer, *currentVia, clearanceClassIndex, true, board);
    IntPointPtr newViaCenter;
    double maxDist = 0.5 * currentVia->getShapeOnLayer(layer)->boundingBox()->maxWidth() + shapeRadius;
    double maxDistSquare = maxDist * maxDist;
    IntPointPtr currentViaCenter = as<IntPoint>(currentVia->getCenter());
    FloatPoint checkViaCenter = currentViaCenter->toFloat();
    VectorPtr relCoor;
    for (size_t i = 0; i < tryViaCenters.size(); i++) {
      if (i == 0 || checkViaCenter.distanceSquare(tryViaCenters[i]->toFloat()) <= maxDistSquare) {
        std::vector<Item*> localIgnoreItems;
        if (ignoreItems != nullptr) localIgnoreItems = *ignoreItems;
        relCoor = tryViaCenters[i]->differenceBy(*currentViaCenter);
        if (check(*currentVia, *relCoor, maxRecursionDepth, maxViaRecursionDepth - 1,
                  &localIgnoreItems, board, nullptr)) {
          newViaCenter = tryViaCenters[i];
          break;
        }
      }
    }
    if (!newViaCenter) continue;
    if (!insert(*currentVia, *relCoor, maxRecursionDepth, maxViaRecursionDepth - 1, nullptr,
                board)) {
      return false;
    }
  }
  return true;
}

std::vector<IntPointPtr> DrillItemMover::tryShoveViaPoints(const TileShapePtr& obstacleShape,
                                                           int layer, Via& via,
                                                           int clearanceClassIndex,
                                                           bool extendedCheck,
                                                           facade::RoutingBoard& board) {
  const searchtree::ShapeSearchTree& searchTree = board.searchTreeManager->getDefaultTree();
  TileShapePtr currentViaShape = via.getTreeShapeOnLayer(searchTree, layer);
  if (!currentViaShape) return {};
  bool isIntOctagon = obstacleShape->isIntOctagon();
  double clearanceValue =
      searchTree.additionalClearance(clearanceClassIndex, via.clearanceClassIndex(), layer);
  const AngleRestriction angleRestriction = board.rules->getTraceAngleRestriction();
  double shoveDistance;
  if (angleRestriction == AngleRestriction::NINETY_DEGREE || isIntOctagon) {
    shoveDistance = 0.5 * currentViaShape->boundingBox()->maxWidth();
    shoveDistance += clearanceValue;
  } else {
    shoveDistance = 0;
    shoveDistance += 0.5 * clearanceValue;
  }
  shoveDistance += 2;
  IntPointPtr currentViaCenter = as<IntPoint>(via.getCenter());
  int tryCount = 1;
  if (angleRestriction == AngleRestriction::NINETY_DEGREE) {
    IntBoxPtr currentOffsetBox = obstacleShape->boundingBox()->offset(shoveDistance);
    if (extendedCheck) tryCount = 2;
    return currentOffsetBox->nearestBorderProjections(*currentViaCenter, tryCount);
  }
  if (isIntOctagon) {
    IntOctagonPtr currentOffsetOctagon = obstacleShape->boundingOctagon()->enlarge(shoveDistance);
    if (extendedCheck) tryCount = 4;
    return currentOffsetOctagon->nearestBorderProjections(*currentViaCenter, tryCount);
  }
  TileShapePtr currentOffsetShape = as<TileShape>(obstacleShape->enlarge(shoveDistance));
  currentViaShape = as<TileShape>(currentViaShape->enlarge(0.5 * clearanceValue));
  if (extendedCheck) tryCount = 4;
  std::vector<FloatPoint> shoveDeltas =
      currentOffsetShape->nearestRelativeOutsideLocations(*currentViaShape, tryCount);
  std::vector<IntPointPtr> tryViaCenters(shoveDeltas.size());
  for (size_t i = 0; i < tryViaCenters.size(); i++) {
    VectorPtr currentDelta = shoveDeltas[i].round()->differenceBy(*Point::ZERO());
    tryViaCenters[i] = as<IntPoint>(currentViaCenter->translateBy(*currentDelta));
  }
  return tryViaCenters;
}

}  // namespace freerouting::board::actions
