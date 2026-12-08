#include "freerouting/autoroute/pipeline/AutorouteSupport.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"

#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/datastructures/IdGenerator.hpp"
#include "freerouting/datastructures/TimeLimit.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <sstream>

namespace freerouting::autoroute::pipeline {

using board::facade::RoutingBoard;
using board::model::items::ConductionArea;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using logger::FRLogger;
using maze::AutorouteControl;

namespace {

int64_t nanoTime() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

int maxGeneratedId(RoutingBoard& board) { return board.communication->idGenerator->maxGeneratedId(); }

/// Java string concatenation of a double ("150.0", "62.5").
std::string javaDouble(double value) {
  std::ostringstream out;
  out << value;
  std::string text = out.str();
  if (text.find_first_of(".eEn") == std::string::npos) text += ".0";
  return text;
}

}  // namespace

void AutorouteConnectionRouter::addSharablePads(Item& item, int netNo, ItemSet& destinations) {
  auto* pin = dynamic_cast<Pin*>(&item);
  const auto& autorouter = router_.settings->autorouter;
  if (pin == nullptr || pin->firstLayer() != pin->lastLayer() || !autorouter ||
      !autorouter->planeAsPriority.value_or(false)) {
    return;
  }
  double shareGapUm = autorouter->planeShareGapUm.value_or(500.0);
  if (shareGapUm <= 0) return;
  RoutingBoard& board = *router_.board;
  int resolution = std::max(1, board.communication->resolution);
  double maxGap = board::model::structure::scale(shareGapUm * resolution, board::model::structure::Unit::UM,
                                                 board.communication->unit);
  auto box = pin->boundingBox();
  ItemSet inPlane;
  std::vector<Item*> planes(destinations.begin(), destinations.end());
  for (Item* plane : planes) {
    ItemSet connected = plane->getConnectedSet(netNo);
    inPlane.insert(connected.begin(), connected.end());
  }
  for (Item* other : inPlane) {
    auto* otherPin = dynamic_cast<Pin*>(other);
    if (otherPin != nullptr && otherPin != pin && otherPin->isOnLayer(pin->firstLayer()) &&
        boxGap(*box, *otherPin->boundingBox()) <= maxGap) {
      destinations.insert(otherPin);
    }
  }
}

ItemSet AutorouteConnectionRouter::withoutFracturedAreas(const ItemSet& items) {
  ItemSet filtered;
  for (Item* it : items) {
    auto* ca = dynamic_cast<ConductionArea*>(it);
    if (!(ca != nullptr && ca->isFractured())) filtered.insert(it);
  }
  return filtered.empty() ? items : filtered;
}

ItemSet AutorouteConnectionRouter::planeEscapeObstacles(Item& item, int netNo, const ItemSet& connectedSet,
                                                        const ItemSet& destinations) {
  auto* pin = dynamic_cast<Pin*>(&item);
  const auto& autorouter = router_.settings->autorouter;
  if (pin == nullptr || !autorouter || !autorouter->planeAsPriority.value_or(false)) {
    return {};
  }
  return router_.board->planeEscapeObstacles(*pin, netNo, connectedSet, destinations);
}

double AutorouteConnectionRouter::boxGap(const geometry::planar::IntBox& a, const geometry::planar::IntBox& b) {
  double dx = std::max(0, std::max(b.ll->x - a.ur->x, a.ll->x - b.ur->x));
  double dy = std::max(0, std::max(b.ll->y - a.ur->y, a.ll->y - b.ur->y));
  return std::hypot(dx, dy);
}

AutorouteAttemptResult AutorouteConnectionRouter::route(Item& item, int routeNetNo, ItemSet& rippedItemList,
                                                        maze::RipupCosts& ripupCosts, int ripupPassNo) {
  AutorouteAttemptResult result = route(item, routeNetNo, rippedItemList, ripupCosts, ripupPassNo, true);
  if (aimedAtPlaneOnly_ &&
      (result.state == AutorouteAttemptState::FAILED || result.state == AutorouteAttemptState::INSERT_ERROR)) {
    result = route(item, routeNetNo, rippedItemList, ripupCosts, ripupPassNo, false);
  }
  return result;
}

AutorouteAttemptResult AutorouteConnectionRouter::route(Item& item, int routeNetNo, ItemSet& rippedItemList,
                                                        maze::RipupCosts& ripupCosts, int ripupPassNo,
                                                        bool planeOnly) {
  aimedAtPlaneOnly_ = false;
  try {
    return routeImpl(item, routeNetNo, rippedItemList, ripupCosts, ripupPassNo, planeOnly);
  } catch (const std::exception& e) {
    FRLogger::error("Error during routing passes", &e);
    return AutorouteAttemptResult(
        AutorouteAttemptState::FAILED, std::string("Unexpected exception during routing: ") + e.what(),
        FailureReason(FailureReason::FailureType::UNEXPECTED_EXCEPTION,
                      std::string("Unexpected exception aborted the routing attempt: ") + e.what()));
  }
}

AutorouteAttemptResult AutorouteConnectionRouter::routeImpl(Item& item, int routeNetNo, ItemSet& rippedItemList,
                                                            maze::RipupCosts& ripupCosts, int ripupPassNo,
                                                            bool planeOnly) {
  RoutingBoard& board = *router_.board;
  settings::RouterSettings& settings = *router_.settings;
  rules::Net* routeNet = board.rules->nets.get(routeNetNo);
  bool containsPlane = routeNet != nullptr && routeNet->containsPlane();
  bool routedFirst = routeNet != nullptr && routeNet->isRoutedFirst();
  int signalViaCosts = routedFirst ? settings.getPriorityViaCosts() : settings.getViaCosts();
  int currentViaCosts = containsPlane ? std::min(settings.getPlaneViaCosts(), signalViaCosts) : signalViaCosts;
  AutorouteControl autorouteControl(board, routeNetNo, &settings, currentViaCosts, router_.getTraceCosts());
  autorouteControl.ripupAllowed = true;
  autorouteControl.ripupCosts = router_.getStartRipupCosts() * ripupPassNo;
  autorouteControl.netsNotToRip =
      routedFirst ? router_.ripupMemory.netsNotToRip(routeNetNo) : router_.netsNotToRipFor(routeNetNo);
  autorouteControl.removeUnconnectedVias = router_.isRemoveUnconnectedVias();
  ItemSet unconnectedSet = item.getUnconnectedSet(routeNetNo);
  if (unconnectedSet.empty()) {
    return AutorouteAttemptResult(AutorouteAttemptState::NO_UNCONNECTED_NETS);
  }
  ItemSet connectedSet = item.getConnectedSet(routeNetNo);
  ItemSet routeStartSet;
  ItemSet routeDestSet;
  ItemSet escapeObstacles;
  if (containsPlane) {
    if (ConductionArea::coversAllPlanesOfNet(connectedSet, unconnectedSet, routeNetNo)) {
      return AutorouteAttemptResult(AutorouteAttemptState::CONNECTED_TO_PLANE);
    }
    routeStartSet = connectedSet;
    routeDestSet = unconnectedSet;
    if (planeOnly) {
      ItemSet planes = board.powerLayerPlanes(std::vector<Item*>(unconnectedSet.begin(), unconnectedSet.end()));
      for (auto it = planes.begin(); it != planes.end();) {
        auto* ca = dynamic_cast<ConductionArea*>(*it);
        if (ca != nullptr && ca->isFractured()) {
          it = planes.erase(it);
        } else {
          ++it;
        }
      }
      if (!planes.empty()) {
        addSharablePads(item, routeNetNo, planes);
        routeDestSet = planes;
        aimedAtPlaneOnly_ = true;
        escapeObstacles = planeEscapeObstacles(item, routeNetNo, connectedSet, planes);
      }
    }
  } else {
    routeStartSet = unconnectedSet;
    routeDestSet = connectedSet;
  }
  routeStartSet = withoutFracturedAreas(routeStartSet);
  routeDestSet = withoutFracturedAreas(routeDestSet);
  router_.setAirLine(AutorouteAirlineCalculator::calculateAirline(routeStartSet, routeDestSet));
  double maxMilliseconds = 100000 * std::pow(2.0, ripupPassNo - 1);
  maxMilliseconds = std::min(maxMilliseconds, static_cast<double>(INT_MAX));
  datastructures::TimeLimit timeLimit(static_cast<int>(maxMilliseconds));
  bool strictDrc = settings.isStrictDrc();
  bool escaping = !escapeObstacles.empty();
  if (router_.startNecked && !escaping && settings.getNeckWidthUm() > 0 &&
      router_.neckedRouteNets.count(routeNetNo) > 0) {
    int beforeStart = maxGeneratedId(board);
    std::shared_ptr<RoutingBoard> startSnapshot = strictDrc ? board.deserializedCopy() : nullptr;
    auto started = retryConnectionNecked(routeNetNo, autorouteControl, currentViaCosts, routeStartSet, routeDestSet,
                                         rippedItemList, ripupCosts, ripupPassNo, timeLimit, true, true);
    if (started) {
      if (started->state != AutorouteAttemptState::ROUTED) {
        router_.startNeckedFailed++;
        return *started;
      }
      auto rejection = applyStrictDrcAfterRoute(routeNetNo, beforeStart, startSnapshot, ripupPassNo);
      if (rejection) return *rejection;
      router_.startNeckedRouted++;
      return *started;
    }
  }
  maze::AutorouteEngine* autorouteEngine =
      board.initAutoroute(routeNetNo, autorouteControl.traceClearanceClassIndex, router_.thread.get(), &timeLimit,
                          router_.isRetainAutorouteDatabase() && !escaping);
  int maxItemIdBeforeRoute = maxGeneratedId(board);
  std::shared_ptr<RoutingBoard> strictDrcBoardSnapshot = strictDrc ? board.deserializedCopy() : nullptr;
  int64_t mazeSearchStart = BatchAutorouter::isBenchmarkProfileEnabled() ? nanoTime() : 0;
  for (Item* obstacle : escapeObstacles) obstacle->setPlaneEscapeObstacle(true);
  std::optional<AutorouteAttemptResult> searchResult;
  try {
    searchResult = autorouteEngine->autorouteConnection(routeStartSet, routeDestSet, autorouteControl, rippedItemList,
                                                        &ripupCosts);
  } catch (...) {
    for (Item* obstacle : escapeObstacles) obstacle->setPlaneEscapeObstacle(false);
    if (escaping) board.finishAutoroute();
    throw;
  }
  for (Item* obstacle : escapeObstacles) obstacle->setPlaneEscapeObstacle(false);
  if (escaping) board.finishAutoroute();
  const AutorouteAttemptResult autorouteResult = *searchResult;
  if (BatchAutorouter::isBenchmarkProfileEnabled()) {
    router_.addProfileMazeSearchNanos(nanoTime() - mazeSearchStart);
  }
  if (autorouteResult.state == AutorouteAttemptState::ROUTED) {
    int64_t pullTightStart = BatchAutorouter::isBenchmarkProfileEnabled() ? nanoTime() : 0;
    board.optChangedArea({}, nullptr, router_.getTracePullTightAccuracy(), &autorouteControl.traceCosts,
                         router_.thread.get());
    if (BatchAutorouter::isBenchmarkProfileEnabled()) {
      router_.addProfileOptChangedAreaNanos(nanoTime() - pullTightStart);
    }
  }
  if ((autorouteResult.state == AutorouteAttemptState::FAILED ||
       autorouteResult.state == AutorouteAttemptState::INSERT_ERROR) &&
      !escaping && settings.getNeckWidthUm() > 0) {
    auto neckedResult = retryConnectionNecked(routeNetNo, autorouteControl, currentViaCosts, routeStartSet,
                                              routeDestSet, rippedItemList, ripupCosts, ripupPassNo, timeLimit,
                                              false, false);
    if (neckedResult) {
      auto strictResult =
          applyStrictDrcAfterRoute(routeNetNo, maxItemIdBeforeRoute, strictDrcBoardSnapshot, ripupPassNo);
      if (strictResult) return *strictResult;
      return *neckedResult;
    }
  }
  if (autorouteResult.state == AutorouteAttemptState::ROUTED) {
    auto strictResult =
        applyStrictDrcAfterRoute(routeNetNo, maxItemIdBeforeRoute, strictDrcBoardSnapshot, ripupPassNo);
    if (strictResult) return *strictResult;
  }
  return autorouteResult;
}

std::optional<AutorouteAttemptResult> AutorouteConnectionRouter::retryConnectionNecked(
    int routeNetNo, AutorouteControl& originalControl, int viaCosts, const ItemSet& routeStartSet,
    const ItemSet& routeDestSet, ItemSet& rippedItemList, maze::RipupCosts& ripupCosts, int ripupPassNo,
    const datastructures::TimeLimit& timeLimit, bool planned, bool quiet) {
  RoutingBoard& board = *router_.board;
  settings::RouterSettings& settings = *router_.settings;
  int neckHalfWidth = AutorouteControl::neckHalfWidth(board, settings);
  bool narrowerSomewhere = false;
  for (int i = 0; i < originalControl.layerCount; i++) {
    if (originalControl.layerActive[i] && originalControl.traceHalfWidth[i] > neckHalfWidth) {
      narrowerSomewhere = true;
      break;
    }
  }
  if (!narrowerSomewhere) return std::nullopt;
  AutorouteControl neckControl(board, routeNetNo, &settings, viaCosts, router_.getTraceCosts());
  neckControl.ripupAllowed = true;
  neckControl.ripupCosts = router_.getStartRipupCosts() * ripupPassNo;
  neckControl.netsNotToRip = originalControl.netsNotToRip;
  neckControl.removeUnconnectedVias = router_.isRemoveUnconnectedVias();
  for (int i = 0; i < neckControl.layerCount; i++) {
    int compensation = neckControl.compensatedTraceHalfWidth[i] - neckControl.traceHalfWidth[i];
    neckControl.traceHalfWidth[i] = std::min(neckControl.traceHalfWidth[i], neckHalfWidth);
    neckControl.compensatedTraceHalfWidth[i] = neckControl.traceHalfWidth[i] + compensation;
    neckControl.updateTraceClearanceOffset(i, &board);
  }
  maze::AutorouteEngine* neckEngine = board.initAutoroute(routeNetNo, neckControl.traceClearanceClassIndex,
                                                          router_.thread.get(), &timeLimit,
                                                          router_.isRetainAutorouteDatabase());
  int64_t neckMazeSearchStart = BatchAutorouter::isBenchmarkProfileEnabled() ? nanoTime() : 0;
  AutorouteAttemptResult neckResult =
      neckEngine->autorouteConnection(routeStartSet, routeDestSet, neckControl, rippedItemList, &ripupCosts);
  if (BatchAutorouter::isBenchmarkProfileEnabled()) {
    router_.addProfileMazeSearchNanos(nanoTime() - neckMazeSearchStart);
  }
  if (neckResult.state != AutorouteAttemptState::ROUTED) {
    return planned ? std::optional<AutorouteAttemptResult>(neckResult) : std::nullopt;
  }
  router_.neckedRouteNets.insert(routeNetNo);
  int64_t neckPullTightStart = BatchAutorouter::isBenchmarkProfileEnabled() ? nanoTime() : 0;
  board.optChangedArea({}, nullptr, router_.getTracePullTightAccuracy(), &neckControl.traceCosts,
                       router_.thread.get());
  if (BatchAutorouter::isBenchmarkProfileEnabled()) {
    router_.addProfileOptChangedAreaNanos(nanoTime() - neckPullTightStart);
  }
  if (!quiet) {
    rules::Net* routeNet = board.rules->nets.get(routeNetNo);
    FRLogger::info(std::string(planned ? "Retry plan routed net '" : "Necked retry routed net '") +
                   (routeNet != nullptr ? routeNet->name : "#" + std::to_string(routeNetNo)) + "' at " +
                   javaDouble(settings.getNeckWidthUm()) + " um trace width.");
  }
  return neckResult;
}

std::optional<AutorouteAttemptResult> AutorouteConnectionRouter::applyStrictDrcAfterRoute(
    int routeNetNo, int maxItemIdBefore, const std::shared_ptr<RoutingBoard>& boardSnapshotBeforeRoute,
    int /*ripupPassNo*/) {
  if (boardSnapshotBeforeRoute == nullptr) return std::nullopt;
  auto rejection = BatchAutorouter::enforceStrictDrc(*router_.board, routeNetNo, maxItemIdBefore);
  if (rejection) {
    auto baseline = router_.board->clearanceBaseline;
    router_.retiredBoards.push_back(router_.board);
    // Java deserializes the snapshot bytes; the snapshot copy is used once, so it becomes the board.
    router_.board = boardSnapshotBeforeRoute;
    router_.board->clearanceBaseline = baseline;
  }
  return rejection;
}

}  // namespace freerouting::autoroute::pipeline
