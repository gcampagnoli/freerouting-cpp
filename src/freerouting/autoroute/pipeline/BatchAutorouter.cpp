#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"

#include "freerouting/autoroute/RoutingFailureLog.hpp"
#include "freerouting/autoroute/pipeline/AutorouteSupport.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <typeinfo>

namespace freerouting::autoroute::pipeline {

using board::facade::RoutingBoard;
using board::model::items::ConductionArea;
using board::model::items::DrillItem;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using logger::FRLogger;

namespace {

bool environmentFlag(const char* name) {
  const char* value = std::getenv(name);
  return value != nullptr && std::strcmp(value, "true") == 0;
}

const bool BENCHMARK_PROFILE_ENABLED = environmentFlag("FREEROUTING_BENCHMARK_PROFILE");
const bool BENCHMARK_RETAIN_AUTOROUTE_DATABASE = environmentFlag("FREEROUTING_BENCHMARK_RETAIN_AUTOROUTE_DATABASE");

int64_t currentTimeMillis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

std::string doubleToJavaString(double value) {
  std::ostringstream out;
  out << value;
  std::string text = out.str();
  if (text.find_first_of(".eEn") == std::string::npos) text += ".0";
  return text;
}

}  // namespace

const char* BatchAutorouter::toString(StopReason reason) {
  switch (reason) {
    case StopReason::COMPLETED: return "COMPLETED";
    case StopReason::MAX_PASSES: return "MAX_PASSES";
    case StopReason::STAGNATION: return "STAGNATION";
    case StopReason::NO_IMPROVEMENT: return "NO_IMPROVEMENT";
    case StopReason::TIMED_OUT: return "TIMED_OUT";
    case StopReason::CANCELLED: return "CANCELLED";
    case StopReason::REPEATED: return "REPEATED";
  }
  return "?";
}

bool BatchAutorouter::isBenchmarkProfileEnabled() { return BENCHMARK_PROFILE_ENABLED; }

std::set<int> BatchAutorouter::netsNotToRipFor(int netNo) {
  if (!routedFirstNets_) {
    routedFirstNets_.emplace();
    for (int i = 1; i <= board->rules->nets.maxNetNumber(); i++) {
      rules::Net* net = board->rules->nets.get(i);
      if (net != nullptr && net->isRoutedFirst()) {
        routedFirstNets_->insert(i);
      }
    }
  }
  std::set<int> remembered = ripupMemory.netsNotToRip(netNo);
  if (routedFirstNets_->empty()) {
    return remembered;
  }
  remembered.insert(routedFirstNets_->begin(), routedFirstNets_->end());
  return remembered;
}

BallEscapeOrder* BatchAutorouter::getBallEscapeOrder() {
  if (!ballEscapeOrderFound_) {
    ballEscapeOrder_ = BallEscapeOrder::of(board.get(), settings->autorouter ? settings->autorouter->ballEscapeOrder
                                                                             : std::optional<std::string>());
    ballEscapeOrderFound_ = true;
  }
  return ballEscapeOrder_.get();
}

std::unique_ptr<BatchAutorouter> BatchAutorouter::createAttempt(core::RoutingJob& job,
                                                                std::shared_ptr<RoutingBoard> board,
                                                                std::shared_ptr<settings::RouterSettings> settings,
                                                                bool removeUnconnectedVias) {
  int accuracy = settings->tracePullTightAccuracy.value_or(500);
  int startRipupCosts = settings->getStartRipupCosts();
  auto router = std::make_unique<BatchAutorouter>(job.thread, std::move(board), std::move(settings),
                                                  removeUnconnectedVias, true, startRipupCosts, accuracy);
  router->job = &job;
  return router;
}

BatchAutorouter::BatchAutorouter(core::RoutingJob& job)
    : BatchAutorouter(job.thread, job.board, job.routerSettings, !job.routerSettings->isFanoutEnabled(), true,
                      job.routerSettings->getStartRipupCosts(), job.routerSettings->tracePullTightAccuracy.value_or(500)) {
  this->job = &job;
}

BatchAutorouter::BatchAutorouter(std::shared_ptr<core::StoppableThread> thread, std::shared_ptr<RoutingBoard> board,
                                 std::shared_ptr<settings::RouterSettings> settings, bool removeUnconnectedVias,
                                 bool withPreferredDirections, int startRipupCosts, int pullTightAccuracy)
    : NamedAlgorithm(std::move(thread), std::move(board), std::move(settings)),
      removeUnconnectedVias(removeUnconnectedVias),
      preferredDirections(withPreferredDirections),
      retainAutorouteDatabase(BENCHMARK_RETAIN_AUTOROUTE_DATABASE),
      startRipupCosts(startRipupCosts),
      tracePullTightAccuracy(pullTightAccuracy) {
  if (withPreferredDirections) {
    traceCosts = this->settings->getTraceCosts();
  } else {
    int layerCount = this->board->getLayerCount();
    for (int i = 0; i < layerCount; i++) {
      double currentMinCost = this->settings->getPreferredDirectionTraceCosts(i);
      traceCosts.push_back(maze::ExpansionCostFactor{currentMinCost, currentMinCost});
    }
  }
  startNecked = !this->settings->autorouter || !this->settings->autorouter->startNecked ||
                *this->settings->autorouter->startNecked;
  if (startNecked && this->board != nullptr) {
    for (Trace* trace : this->board->getTraces()) {
      if (trace->netCount() == 1 && this->board->rules->nets.get(trace->getNetNumber(0)) != nullptr &&
          trace->getHalfWidth() < this->board->rules->getTraceHalfWidth(trace->getNetNumber(0), trace->getLayer())) {
        neckedRouteNets.insert(trace->getNetNumber(0));
      }
    }
  }
  connectionRouter_ = std::make_unique<AutorouteConnectionRouter>(*this);
  passRunner_ = std::make_unique<AutoroutePassRunner>(*this);
  batchLoop_ = std::make_unique<AutorouteBatchLoop>(*this);
  BallEscapeOrder::checkMode(this->settings->autorouter ? this->settings->autorouter->ballEscapeOrder
                                                        : std::optional<std::string>());
}

BatchAutorouter::~BatchAutorouter() = default;

void BatchAutorouter::resetPassProfile() {
  profileItemSelectionNanos = 0;
  profileIntermediateStatisticsNanos = 0;
  profileBoardStatisticsNanos = 0;
  profileIncompleteDrcNanos = 0;
  profileAutorouteItemNanos = 0;
  profileMazeSearchNanos = 0;
  profileOptChangedAreaNanos = 0;
  profileTailRemovalNanos = 0;
  profileRouteItemCount = 0;
  profilePlaneItemCount = 0;
}

void BatchAutorouter::logBenchmarkProfile(int passNo) {
  if (!BENCHMARK_PROFILE_ENABLED) return;
  auto ms = [](int64_t nanos) { return doubleToJavaString(AutorouteRuntimeMetrics::nanosToMillis(nanos)); };
  FRLogger::info("BENCHMARK_PROFILE pass=" + std::to_string(passNo) + ", items=" +
                 std::to_string(profileRouteItemCount) + ", plane_items=" + std::to_string(profilePlaneItemCount) +
                 ", selection_ms=" + ms(profileItemSelectionNanos) +
                 ", autoroute_item_ms=" + ms(profileAutorouteItemNanos) +
                 ", maze_search_ms=" + ms(profileMazeSearchNanos) +
                 ", opt_changed_area_ms=" + ms(profileOptChangedAreaNanos) +
                 ", tail_removal_ms=" + ms(profileTailRemovalNanos) +
                 ", statistics_ms=" + ms(profileIntermediateStatisticsNanos) +
                 ", retain_database=" + (retainAutorouteDatabase ? "true" : "false") +
                 ", board_statistics_ms=" + ms(profileBoardStatisticsNanos) +
                 ", incomplete_drc_ms=" + ms(profileIncompleteDrcNanos));
}

int BatchAutorouter::autoroutePassesForOptimizingItem(core::RoutingJob& job, int maxPassCount, int ripupCosts,
                                                      int tracePullTightAccuracy, bool withPreferredDirections,
                                                      std::shared_ptr<RoutingBoard> updatedRoutingBoard,
                                                      std::shared_ptr<settings::RouterSettings> routerSettings,
                                                      std::set<int> netsLeftUnrouted) {
  BatchAutorouter routerInstance(job.thread, updatedRoutingBoard, std::move(routerSettings), true,
                                 withPreferredDirections, ripupCosts, tracePullTightAccuracy);
  routerInstance.job = &job;
  routerInstance.isOptimizerAutorouter = true;
  routerInstance.startNecked = false;
  routerInstance.netsLeftUnrouted = std::move(netsLeftUnrouted);
  bool stillUnroutedItems = true;
  int currentPassNo = 1;
  while (stillUnroutedItems && !job.thread->isStopAutoRouterRequested() && currentPassNo <= maxPassCount) {
    stillUnroutedItems = routerInstance.autoroutePass(currentPassNo);
    ++currentPassNo;
  }
  routerInstance.removeTails(Item::StopConnectionOption::NONE);
  if (!stillUnroutedItems) {
    --currentPassNo;
  }
  return currentPassNo;
}

std::vector<geometry::planar::PointPtr> BatchAutorouter::getImpactedPoints(Item& item) {
  if (auto* trace = dynamic_cast<Trace*>(&item)) {
    return {trace->firstCorner(), trace->lastCorner()};
  }
  if (auto* drillItem = dynamic_cast<DrillItem*>(&item)) {
    return {drillItem->getCenter()};
  }
  return {};
}

std::optional<AutorouteAttemptResult> BatchAutorouter::enforceStrictDrc(RoutingBoard& board, int routeNetNo,
                                                                        int maxItemIdBefore) {
  std::vector<Item*> newItems;
  bool hasViolation = false;
  for (Item* currentItem : board.getConnectableItems(routeNetNo)) {
    if (currentItem->getId() <= maxItemIdBefore ||
        !(dynamic_cast<Trace*>(currentItem) != nullptr || dynamic_cast<Via*>(currentItem) != nullptr)) {
      continue;
    }
    newItems.push_back(currentItem);
    if (!hasViolation && !currentItem->clearanceViolations().empty()) {
      hasViolation = true;
    }
  }
  if (!hasViolation) {
    return std::nullopt;
  }
  board.removeItems(newItems);
  std::string count = std::to_string(newItems.size());
  return AutorouteAttemptResult(
      AutorouteAttemptState::FAILED,
      "strict_drc: connection ripped because " + count + " new item(s) included clearance violations",
      FailureReason(FailureReason::FailureType::STRICT_DRC_REJECTED,
                    "The routed connection was ripped because " + count +
                        " new item(s) included clearance violations."));
}

bool BatchAutorouter::shouldFireBoardUpdate() {
  int64_t currentTime = currentTimeMillis();
  if (currentTime - lastBoardUpdateTimestamp > 250) {  // at most 4 updates per second
    lastBoardUpdateTimestamp = currentTime;
    return true;
  }
  return false;
}

std::vector<Item*> BatchAutorouter::getAutorouteItems(RoutingBoard& routingBoard) {
  std::vector<Item*> planeItemList;
  std::vector<Item*> signalItemList;
  ItemSet handledItems;
  std::map<int, NetPlanes> planesByNet;
  auto it = routingBoard.itemList.startReadObject();
  for (;;) {
    auto currentObject = routingBoard.itemList.readObject(it);
    if (!currentObject) break;
    auto* currentItem = fastCast<Item>(currentObject.get());
    if (currentItem == nullptr || !currentItem->isConnectableType()) continue;
    if (currentItem->isRoutable() || handledItems.count(currentItem) > 0) continue;
    bool needsRouting = false;
    bool hasPlaneNet = false;
    std::optional<std::string> queuedNetName;
    int queuedConnected = 0;
    int queuedTotal = 0;
    for (int i = 0; i < currentItem->netCount(); i++) {
      int currentNetNumber = currentItem->getNetNumber(i);
      if (netsLeftUnrouted.count(currentNetNumber) > 0) continue;
      ItemSet connectedSet = currentItem->getConnectedSet(currentNetNumber);
      for (Item* currentConnectedItem : connectedSet) {
        if (currentConnectedItem->netCount() <= 1) handledItems.insert(currentConnectedItem);
      }
      int netItemCount = routingBoard.connectableItemCount(currentNetNumber);
      if (static_cast<int>(connectedSet.size()) < netItemCount && !currentItem->hasIgnoredNets()) {
        rules::Net* net = routingBoard.rules->nets.get(currentNetNumber);
        bool isPlane = net != nullptr && net->containsPlane();
        if (isPlane) {
          if (coversAllPlanesOfNet(connectedSet, planesByNet, routingBoard, currentNetNumber)) continue;
          hasPlaneNet = true;
        }
        needsRouting = true;
        if (!queuedNetName) {
          queuedNetName = net != nullptr ? net->name : "net#" + std::to_string(currentNetNumber);
          queuedConnected = static_cast<int>(connectedSet.size());
          queuedTotal = netItemCount;
        }
      }
    }
    if (needsRouting) {
      (hasPlaneNet ? planeItemList : signalItemList).push_back(currentItem);
      FRLogger::debug("Queuing item for routing: " + simpleClassName(*currentItem) + " on net '" + *queuedNetName +
                      "' (connected: " + std::to_string(queuedConnected) + "/" + std::to_string(queuedTotal) +
                      ", plane: " + (hasPlaneNet ? "true" : "false") + ")");
    }
  }
  std::vector<Item*> autorouteItemList = std::move(planeItemList);
  autorouteItemList.insert(autorouteItemList.end(), signalItemList.begin(), signalItemList.end());
  return autorouteItemList;
}

bool BatchAutorouter::coversAllPlanesOfNet(const ItemSet& connectedSet, std::map<int, NetPlanes>& planesByNet,
                                           RoutingBoard& routingBoard, int netNo) {
  auto found = planesByNet.find(netNo);
  if (found == planesByNet.end()) {
    NetPlanes planes;
    for (ConductionArea* ca : routingBoard.getConductionAreas()) {
      if (ca->containsNet(netNo)) {
        if (!ca->isFractured()) {
          planes.all.push_back(ca);
          if (ca->reachesPinOfNet(netNo)) planes.withPins.push_back(ca);
        } else {
          ca->collectPinsOnFracturedIslands(planes.fracturedIslandPins);
        }
      }
    }
    found = planesByNet.emplace(netNo, std::move(planes)).first;
  }
  const NetPlanes& planes = found->second;
  bool onPlane = false;
  for (ConductionArea* plane : planes.all) {
    if (connectedSet.count(plane) > 0) {
      onPlane = true;
      break;
    }
  }
  if (!onPlane) return false;
  size_t reached = 0;
  for (ConductionArea* plane : planes.withPins) {
    if (connectedSet.count(plane) > 0) reached++;
  }
  if (reached == 0) return true;
  if (reached < planes.withPins.size()) return false;
  for (Pin* pin : planes.fracturedIslandPins) {
    if (connectedSet.count(pin) == 0) return false;
  }
  return true;
}

bool BatchAutorouter::isPlaneItem(Item* item, RoutingBoard* routingBoard) {
  if (item == nullptr || routingBoard == nullptr) return false;
  for (int i = 0; i < item->netCount(); i++) {
    rules::Net* net = routingBoard->rules->nets.get(item->getNetNumber(i));
    if (net != nullptr && net->containsPlane()) return true;
  }
  return false;
}

bool BatchAutorouter::autoroutePass(int passNo) { return passRunner_->runSingleThread(passNo); }

void BatchAutorouter::resetAntiOscillationState() {
  if (passRunner_) passRunner_->resetAntiOscillationState();
}

bool BatchAutorouter::runBatchLoop() {
  board->awaitPostLoad();
  return batchLoop_->run();
}

std::string BatchAutorouter::buildUnroutedConnectionsReport() { return AutorouteUnroutedReport::build(board.get()); }

void BatchAutorouter::removeTails(Item::StopConnectionOption stopConnectionOption) {
  auto tailRemovalStart = std::chrono::steady_clock::now();
  board->startMarkingChangedArea();
  board->removeTraceTails(-1, stopConnectionOption);
  auto pullTightStart = std::chrono::steady_clock::now();
  board->optChangedArea({}, nullptr, tracePullTightAccuracy, &traceCosts, thread.get());
  if (BENCHMARK_PROFILE_ENABLED) {
    auto now = std::chrono::steady_clock::now();
    profileTailRemovalNanos += std::chrono::duration_cast<std::chrono::nanoseconds>(now - tailRemovalStart).count();
    profileOptChangedAreaNanos += std::chrono::duration_cast<std::chrono::nanoseconds>(now - pullTightStart).count();
  }
}

AutorouteAttemptResult BatchAutorouter::autorouteItem(Item& item, int routeNetNo, ItemSet& rippedItemList,
                                                      maze::RipupCosts& ripupCosts, int ripupPassNo) {
  return connectionRouter_->route(item, routeNetNo, rippedItemList, ripupCosts, ripupPassNo);
}

int BatchAutorouter::calculateIncompleteCount(RoutingBoard& routingBoard, std::set<int>* incompleteNets) {
  auto drcStart = std::chrono::steady_clock::now();
  int incompleteCount = routingBoard.routingLedger().incompleteCount();
  if (BENCHMARK_PROFILE_ENABLED) {
    profileIncompleteDrcNanos +=
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - drcStart).count();
  }
  if (incompleteNets != nullptr) {
    auto nets = routingBoard.routingLedger().incompleteNetNumbers();
    incompleteNets->insert(nets.begin(), nets.end());
  }
  return incompleteCount;
}

}  // namespace freerouting::autoroute::pipeline
