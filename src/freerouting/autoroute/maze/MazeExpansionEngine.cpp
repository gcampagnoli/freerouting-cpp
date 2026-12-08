// Port of app.freerouting.autoroute.maze.MazeExpansionEngine
//
// The FANOUT_DIAG first_room_mismatch_detail trace of Java (identity hash codes) is dropped.

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/drill/DrillPage.hpp"
#include "freerouting/autoroute/drill/ExpansionDrill.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/autoroute/maze/MazeSearchEngine.hpp"
#include "freerouting/board/actions/ForcedPadRouter.hpp"
#include "freerouting/board/actions/ForcedViaInserter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/rules/HoleSpacing.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <algorithm>

namespace freerouting::autoroute::maze {

namespace planar = geometry::planar;
using board::actions::ForcedPadRouter;
using board::model::items::Item;
using CheckDrillResult = ForcedPadRouter::CheckDrillResult;

namespace {

planar::FloatPoint middleOf(const std::optional<planar::FloatLine>& line) {
  if (!line) throwJavaNullPointer("MazeListElement.shapeEntry");
  return line->a.middlePoint(line->b);
}

CheckDrillResult checkLayerWithAnyMatchingVia(MazeSearchEngine& search, const drill::ExpansionDrill& drill, int layer,
                                              const planar::TileShape& roomShape, const std::vector<int>& netNumbers) {
  AutorouteControl& ctrl = search.ctrl;
  board::facade::RoutingBoard& board = *search.autorouteEngine.board;
  bool drillableWithAttachSmd = false;
  for (int i = 0; i < ctrl.viaRule->viaCount(); i++) {
    const rules::ViaInfo& viaInfo = *ctrl.viaRule->getVia(i);
    core::library::Padstack* viaPadstack = viaInfo.getPadstack();
    if (layer < viaPadstack->fromLayer() || layer > viaPadstack->toLayer()) {
      continue;
    }
    if (!rules::HoleSpacing::clear(&board, viaPadstack, *drill.location)) {
      continue;
    }
    if (!ctrl.viaHoleAllowed(board, viaInfo, drill.location, netNumbers)) {
      continue;
    }
    planar::ConvexShapePtr viaShape = viaPadstack->getShape(layer);
    double viaRadius = viaShape == nullptr ? 0 : 0.5 * viaShape->maxWidth();
    double requiredRadius = std::max(viaRadius, static_cast<double>(ctrl.traceHalfWidth[static_cast<size_t>(layer)]));
    CheckDrillResult result = board::actions::ForcedViaInserter::checkLayer(
        requiredRadius, viaInfo.getClearanceClassIndex(), ctrl.viaAttachAllowed(viaInfo), roomShape, drill.location,
        layer, netNumbers, ctrl.maxShoveTraceRecursionDepth, 0, board,
        ctrl.traceHalfWidth[static_cast<size_t>(layer)], ctrl.traceClearanceClassIndex,
        dynamic_cast<const planar::Circle*>(viaShape.get()) != nullptr);
    if (result == CheckDrillResult::DRILLABLE) {
      return result;
    }
    if (result == CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD) {
      drillableWithAttachSmd = true;
    }
  }
  return drillableWithAttachSmd ? CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD : CheckDrillResult::NOT_DRILLABLE;
}

}  // namespace

void MazeExpansionEngine::expandToDrill(const std::shared_ptr<drill::ExpansionDrill>& drill,
                                        const MazeListElement& fromElement, int addCosts) {
  AutorouteControl& ctrl = search_.ctrl;
  int layer = fromElement.nextRoom->getLayer();
  int traceHalfWidth = ctrl.compensatedTraceHalfWidth[static_cast<size_t>(layer)];
  bool roomShapeIsThin = fromElement.nextRoom->getShape()->minWidth() < 2 * traceHalfWidth;
  if (roomShapeIsThin && (fromElement.backtrackDoor == nullptr ||
                          !drill->getShape()->intersects(*fromElement.backtrackDoor->getShape()))) {
    if (search_.fanoutDiagnostics.enabled()) {
      search_.fanoutDiagnostics.trace("drill_rejected_thin_room_no_backtrack_intersection",
                                      "drill=" + MazeSearchEngine::describeExpandable(drill.get()) +
                                          ", from_door=" + MazeSearchEngine::describeExpandable(fromElement.door.get()) +
                                          ", backtrack=" +
                                          MazeSearchEngine::describeExpandable(fromElement.backtrackDoor.get()) +
                                          ", room=" + MazeSearchEngine::describeRoom(fromElement.nextRoom.get()));
    }
    return;
  }
  double viaRadius = ctrl.viaRadii[static_cast<size_t>(layer)];
  planar::ConvexShapePtr shrinkedDrillShape = drill->getShape()->shrink(viaRadius);
  planar::FloatPoint compareCorner = middleOf(fromElement.shapeEntry);
  if (fastCast<drill::DrillPage>(fromElement.door.get()) != nullptr) {
    if (auto* door = fastCast<expansion::TargetItemExpansionDoor>(fromElement.backtrackDoor.get())) {
      if (auto* pin = dynamic_cast<board::model::items::Pin*>(door->item)) {
        std::optional<planar::FloatPoint> nearestExitCorner =
            pin->nearestTraceExitCorner(drill->location->toFloat(), traceHalfWidth, layer);
        if (nearestExitCorner) {
          compareCorner = *nearestExitCorner;
        }
      }
    }
  }
  planar::FloatPoint nearestPoint = shrinkedDrillShape->nearestPointApprox(compareCorner);
  planar::FloatLine shapeEntry(nearestPoint, nearestPoint);
  int sectionIndex = layer - drill->firstLayer;
  const ExpansionCostFactor& traceCost = ctrl.traceCosts[static_cast<size_t>(layer)];
  double expansionValue = fromElement.expansionValue + addCosts +
                          nearestPoint.weightedDistance(compareCorner, traceCost.horizontal, traceCost.vertical);
  expansion::ExpandableObjectPtr newBacktrackDoor;
  int newSectionNoOfBacktrackDoor;
  if (fastCast<drill::DrillPage>(fromElement.door.get()) != nullptr) {
    newBacktrackDoor = fromElement.backtrackDoor;
    newSectionNoOfBacktrackDoor = fromElement.sectionNoOfBacktrackDoor;
  } else {
    newBacktrackDoor = fromElement.door;
    newSectionNoOfBacktrackDoor = fromElement.sectionNoOfDoor;
    expansionValue += ctrl.minNormalViaCost;
  }
  double sortingValue = expansionValue + search_.destinationDistance.calculateWithPrepaidVia(nearestPoint, layer);
  MazeListElement newElement{drill,           sectionIndex, newBacktrackDoor,       newSectionNoOfBacktrackDoor,
                             expansionValue,  sortingValue, nullptr,                shapeEntry,
                             fromElement.roomRipped, MazeSearchElement::Adjustment::NONE, false};
  search_.addToExpansionList(std::move(newElement));
  if (search_.fanoutDiagnostics.enabled()) {
    search_.fanoutDiagnostics.trace("drill_accepted",
                                    "drill=" + MazeSearchEngine::describeExpandable(drill.get()) +
                                        ", room=" + MazeSearchEngine::describeRoom(fromElement.nextRoom.get()) +
                                        ", nearestPoint=" + nearestPoint.toString() +
                                        ", expansionValue=" + javaDoubleToString(expansionValue));
  }
}

void MazeExpansionEngine::expandToDrillPage(const std::shared_ptr<drill::DrillPage>& drillPage,
                                            const MazeListElement& fromElement) {
  AutorouteControl& ctrl = search_.ctrl;
  int layer = fromElement.nextRoom->getLayer();
  planar::FloatPoint fromElementShapeEntryMiddle = middleOf(fromElement.shapeEntry);
  planar::FloatPoint nearestPoint = drillPage->shape->nearestPoint(fromElementShapeEntryMiddle);
  double expansionValue = fromElement.expansionValue + ctrl.minNormalViaCost;
  const ExpansionCostFactor& traceCost = ctrl.traceCosts[static_cast<size_t>(layer)];
  double sortingValue =
      expansionValue +
      nearestPoint.weightedDistance(fromElementShapeEntryMiddle, traceCost.horizontal, traceCost.vertical) +
      search_.destinationDistance.calculateWithPrepaidVia(nearestPoint, layer);
  MazeListElement newElement{drillPage,      layer,        fromElement.door,       fromElement.sectionNoOfDoor,
                             expansionValue, sortingValue, fromElement.nextRoom,   fromElement.shapeEntry,
                             fromElement.roomRipped, MazeSearchElement::Adjustment::NONE, false};
  search_.addToExpansionList(std::move(newElement));
}

void MazeExpansionEngine::expandToDrillsOfPage(const MazeListElement& fromElement) {
  AutorouteControl& ctrl = search_.ctrl;
  int fromRoomLayer = fromElement.sectionNoOfDoor;
  auto& drillPage = dynamic_cast<drill::DrillPage&>(*fromElement.door);
  // Copy: the page may recalculate its drills while expanding.
  std::vector<drill::ExpansionDrillPtr> drillList =
      drillPage.getDrills(search_.autorouteEngine, ctrl.attachSmdAllowed, ctrl.centreOfGravityViaCandidate);
  if (search_.fanoutDiagnostics.enabled()) {
    search_.fanoutDiagnostics.trace(
        "drill_page_scan", "candidate_count=" + std::to_string(drillList.size()) +
                               ", attachSmdAllowed=" + (ctrl.attachSmdAllowed ? "true" : "false") +
                               ", room=" + MazeSearchEngine::describeRoom(fromElement.nextRoom.get()) +
                               ", from_door=" + MazeSearchEngine::describeExpandable(fromElement.door.get()));
    if (drillList.empty()) {
      search_.fanoutDiagnostics.trace("drill_page_empty", "no_candidates=true");
    }
  }
  for (const drill::ExpansionDrillPtr& currentDrill : drillList) {
    int sectionIndex = fromRoomLayer - currentDrill->firstLayer;
    if (sectionIndex < 0 || sectionIndex >= static_cast<int>(currentDrill->roomArr.size())) {
      if (search_.fanoutDiagnostics.enabled()) {
        search_.fanoutDiagnostics.trace("drill_rejected_section_out_of_range",
                                        "drill=" + MazeSearchEngine::describeExpandable(currentDrill.get()) +
                                            ", section=" + std::to_string(sectionIndex) +
                                            ", room_arr_len=" + std::to_string(currentDrill->roomArr.size()));
      }
      continue;
    }
    if (currentDrill->roomArr[static_cast<size_t>(sectionIndex)].get() != fromElement.nextRoom.get()) {
      if (search_.fanoutDiagnostics.enabled()) {
        search_.fanoutDiagnostics.trace(
            "drill_rejected_room_mismatch",
            "drill=" + MazeSearchEngine::describeExpandable(currentDrill.get()) +
                ", expected_room=" + MazeSearchEngine::describeRoom(fromElement.nextRoom.get()) + ", drill_room=" +
                MazeSearchEngine::describeRoom(currentDrill->roomArr[static_cast<size_t>(sectionIndex)].get()));
      }
      continue;
    }
    if (currentDrill->getMazeSearchElement(sectionIndex).isOccupied) {
      if (search_.fanoutDiagnostics.enabled()) {
        search_.fanoutDiagnostics.trace("drill_rejected_section_occupied",
                                        "drill=" + MazeSearchEngine::describeExpandable(currentDrill.get()) +
                                            ", section=" + std::to_string(sectionIndex));
      }
      continue;
    }
    expandToDrill(currentDrill, fromElement, 0);
  }
}

void MazeExpansionEngine::expandToOtherLayers(const MazeListElement& listElement) {
  AutorouteControl& ctrl = search_.ctrl;
  int viaLowerBound = 0;
  int viaUpperBound = -1;
  auto currentDrill = std::static_pointer_cast<drill::ExpansionDrill>(listElement.door);
  int fromLayer = currentDrill->firstLayer + listElement.sectionNoOfDoor;
  bool smdAttachedOnComponentSide = false;
  bool smdAttachedOnSolderSide = false;
  bool roomRipped;
  if (auto* room = fastCast<expansion::ObstacleExpansionRoom>(
          currentDrill->roomArr[static_cast<size_t>(listElement.sectionNoOfDoor)].get())) {
    if (!ctrl.ripupAllowed) {
      return;
    }
    Item* currentObstacleItem = room->getItem();
    auto* obstacleVia = dynamic_cast<board::model::items::Via*>(currentObstacleItem);
    if (obstacleVia == nullptr) {
      return;
    }
    if (!ctrl.netsNotToRip.empty()) {
      for (int i = 0; i < currentObstacleItem->netCount(); i++) {
        if (ctrl.netsNotToRip.count(currentObstacleItem->getNetNumber(i)) != 0) {
          return;
        }
      }
    }
    core::library::Padstack* currentObstaclePadstack = obstacleVia->getPadstack();
    if (!ctrl.viaRule->containsPadstack(currentObstaclePadstack) ||
        currentObstacleItem->clearanceClassIndex() != ctrl.viaClearanceClass) {
      return;
    }
    viaLowerBound = currentObstaclePadstack->fromLayer();
    viaUpperBound = currentObstaclePadstack->toLayer();
    roomRipped = true;
  } else {
    std::vector<int> netNumbers{ctrl.netNumber};
    roomRipped = false;
    int viaLowerLimit = std::max(currentDrill->firstLayer, ctrl.viaLowerBound);
    int viaUpperLimit = std::min(currentDrill->lastLayer, ctrl.viaUpperBound);
    int currentLayer = fromLayer;
    for (;;) {
      planar::TileShapePtr currentRoomShape =
          currentDrill->roomArr[static_cast<size_t>(currentLayer - currentDrill->firstLayer)]->getShape();
      CheckDrillResult drillResult =
          checkLayerWithAnyMatchingVia(search_, *currentDrill, currentLayer, *currentRoomShape, netNumbers);
      if (drillResult == CheckDrillResult::NOT_DRILLABLE) {
        viaLowerBound = currentLayer + 1;
        break;
      } else if (drillResult == CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD) {
        if (currentLayer == 0) {
          smdAttachedOnComponentSide = true;
        } else if (currentLayer == ctrl.layerCount - 1) {
          smdAttachedOnSolderSide = true;
        }
      }
      if (currentLayer <= viaLowerLimit) {
        viaLowerBound = viaLowerLimit;
        break;
      }
      --currentLayer;
    }
    search_.viaExpansionAttempts++;
    if (viaLowerBound > currentDrill->firstLayer) {
      return;
    }
    currentLayer = fromLayer + 1;
    for (;;) {
      if (currentLayer > viaUpperLimit) {
        viaUpperBound = viaUpperLimit;
        break;
      }
      planar::TileShapePtr currentRoomShape =
          currentDrill->roomArr[static_cast<size_t>(currentLayer - currentDrill->firstLayer)]->getShape();
      CheckDrillResult drillResult =
          checkLayerWithAnyMatchingVia(search_, *currentDrill, currentLayer, *currentRoomShape, netNumbers);
      if (drillResult == CheckDrillResult::NOT_DRILLABLE) {
        viaUpperBound = currentLayer - 1;
        break;
      } else if (drillResult == CheckDrillResult::DRILLABLE_WITH_ATTACH_SMD) {
        if (currentLayer == ctrl.layerCount - 1) {
          smdAttachedOnSolderSide = true;
        }
      }
      ++currentLayer;
    }
    if (viaUpperBound < currentDrill->lastLayer) {
      return;
    }
  }
  for (int toLayer = viaLowerBound; toLayer <= viaUpperBound; toLayer++) {
    if (toLayer == fromLayer) {
      continue;
    }
    int currentFirstLayer;
    int currentLastLayer;
    if (toLayer < fromLayer) {
      currentFirstLayer = toLayer;
      currentLastLayer = fromLayer;
    } else {
      currentFirstLayer = fromLayer;
      currentLastLayer = toLayer;
    }
    bool maskFound = false;
    for (const AutorouteControl::ViaMask& currentViaInfo : ctrl.viaInfos) {
      if (currentFirstLayer >= currentViaInfo.fromLayer && currentLastLayer <= currentViaInfo.toLayer &&
          currentViaInfo.fromLayer >= viaLowerBound && currentViaInfo.toLayer <= viaUpperBound) {
        bool maskOk = !((currentViaInfo.fromLayer == 0 && smdAttachedOnComponentSide) ||
                        (currentViaInfo.toLayer == ctrl.layerCount - 1 && smdAttachedOnSolderSide)) ||
                      currentViaInfo.attachSmdAllowed;
        if (maskOk) {
          maskFound = true;
          break;
        }
      }
    }
    if (!maskFound) {
      continue;
    }
    MazeSearchElement& currentDrillLayerInfo = currentDrill->getMazeSearchElement(toLayer - currentDrill->firstLayer);
    if (currentDrillLayerInfo.isOccupied) {
      continue;
    }
    double expansionValue = listElement.expansionValue +
                            ctrl.addViaCosts[static_cast<size_t>(fromLayer)].toLayer[static_cast<size_t>(toLayer)];
    planar::FloatPoint shapeEntryMiddle = middleOf(listElement.shapeEntry);
    double sortingValue = expansionValue + search_.destinationDistance.calculate(shapeEntryMiddle, toLayer);
    int currentRoomIndex = toLayer - currentDrill->firstLayer;
    MazeListElement newElement{currentDrill,
                               currentRoomIndex,
                               currentDrill,
                               listElement.sectionNoOfDoor,
                               expansionValue,
                               sortingValue,
                               currentDrill->roomArr[static_cast<size_t>(currentRoomIndex)],
                               listElement.shapeEntry,
                               roomRipped,
                               MazeSearchElement::Adjustment::NONE,
                               false};
    if (search_.addToExpansionList(std::move(newElement))) {
      search_.viaExpansionSuccesses++;
    }
  }
}

}  // namespace freerouting::autoroute::maze
