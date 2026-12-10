#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"

#include "freerouting/autoroute/DesignBlocks.hpp"
#include "freerouting/autoroute/RoutingFailureLog.hpp"
#include "freerouting/autoroute/pipeline/AutorouteSupport.hpp"
#include "freerouting/autoroute/pipeline/LastMileBlockerRipup.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/drc/NetIncompletes.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cstdio>

namespace freerouting::autoroute::pipeline {

using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using geometry::planar::IntBoxPtr;
using logger::FRLogger;

namespace {

int64_t nanoTime() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

int64_t currentTimeMillis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
      .count();
}

const char* designBlockedDescription() {
  return "Connection is blocked by the board design (e.g. pin overlapping foreign copper).";
}

}  // namespace

std::optional<AutoroutePassRunner::FailedConnectionPair> AutoroutePassRunner::FailedConnectionPair::of(Item& item,
                                                                                                     int netNo) {
  ItemSet connected = item.getConnectedSet(netNo);
  ItemSet unconnected = item.getUnconnectedSet(netNo);
  if (connected.empty() || unconnected.empty()) return std::nullopt;
  std::set<int> a;
  for (Item* it : connected) a.insert(it->getId());
  std::set<int> b;
  for (Item* it : unconnected) b.insert(it->getId());
  if (*a.begin() <= *b.begin()) return FailedConnectionPair{netNo, std::move(a), std::move(b)};
  return FailedConnectionPair{netNo, std::move(b), std::move(a)};
}

bool AutoroutePassRunner::runSingleThread(int passNo) {
  router_.retiredBoards.clear();
  try {
    return runSingleThreadImpl(passNo);
  } catch (const std::exception& e) {
    router_.job->logError("Something went wrong during the auto-routing", &e);
    router_.airLine.reset();
    return false;
  }
}

bool AutoroutePassRunner::runSingleThreadImpl(int passNo) {
  const bool profile = BatchAutorouter::isBenchmarkProfileEnabled();
  int64_t passStartTime = currentTimeMillis();
  if (profile) router_.resetPassProfile();
  int64_t itemSelectionStart = profile ? nanoTime() : 0;
  std::vector<Item*> autorouteItemList = router_.getAutorouteItems(*router_.board);
  dropDesignBlockedItems(autorouteItemList);
  if (profile) router_.profileItemSelectionNanos += nanoTime() - itemSelectionStart;
  if (autorouteItemList.empty()) {
    router_.airLine.reset();
    return false;
  }
  if (passNo > 1) {
    reorderSingleThreadItems(autorouteItemList, passNo);
  } else if (router_.settings->autorouter && router_.settings->autorouter->planeAsPriority.value_or(false)) {
    std::vector<Item*> planeItems;
    std::vector<Item*> others;
    for (Item* item : autorouteItemList) {
      (router_.isPlaneItem(item, router_.board.get()) ? planeItems : others).push_back(item);
    }
    planeItems.insert(planeItems.end(), others.begin(), others.end());
    autorouteItemList = std::move(planeItems);
  }
  priorityItemsFirst(autorouteItemList);
  if (passNo == 1 && router_.getBallEscapeOrder() != nullptr) {
    int moved = router_.getBallEscapeOrder()->moveToFront(autorouteItemList);
    if (router_.job != nullptr) {
      router_.job->logDebug("Pass #1: the ball escape order puts " + std::to_string(moved) + " ball(s) first.");
    }
  }
  int64_t initialProgressStatisticsStart = profile ? nanoTime() : 0;
  router_.progressStatistics =
      router_.hasBoardStatisticsReaders()
          ? std::make_shared<core::scoring::BoardStatistics>(*router_.board, std::nullopt, false)
          : nullptr;
  router_.progressItemsSinceStatistics = 0;
  const std::shared_ptr<core::scoring::BoardStatistics> stats = router_.progressStatistics;
  if (profile) router_.profileBoardStatisticsNanos += nanoTime() - initialProgressStatisticsStart;
  int itemsToGoCount = static_cast<int>(autorouteItemList.size());
  core::RouterCounters routerCounters;
  routerCounters.phase = "autoroute";
  routerCounters.passCount = passNo;
  routerCounters.queuedToBeRoutedCount = itemsToGoCount;
  routerCounters.skippedCount = 0;
  routerCounters.rippedCount = 0;
  routerCounters.failedToBeRoutedCount = 0;
  routerCounters.routedCount = 0;
  int64_t statisticsStart = profile ? nanoTime() : 0;
  routerCounters.incompleteCount = router_.calculateIncompleteCount(*router_.board);
  if (profile) router_.profileIntermediateStatisticsNanos += nanoTime() - statisticsStart;
  logIncompleteDetails(passNo, itemsToGoCount, routerCounters);
  router_.fireBoardUpdatedEvent(stats.get(), routerCounters, router_.board.get());
  int rippedItemCount = 0;
  int notRouted = 0;
  int routed = 0;
  int skipped = 0;
  std::map<int, IntBoxPtr> netCandidateBounds = buildPaddedNetBounds(autorouteItemList);
  ZeroRipupPairs zeroRipupFailedPairs;
  std::set<int> keptAwayNetsAttemptedInPass;
  std::vector<NetPassProfile> netProfiles;  // LinkedHashMap by net number, in insertion order
  std::vector<ItemPassProfile> slowItemProfiles;
  std::vector<LengthClassProfile> lengthProfiles(LENGTH_CLASS_COUNT);
  const double boardUnitsPerMm =
      router_.board->communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  const auto& autorouterSettings = router_.settings->autorouter;
  for (Item* currentItem : autorouteItemList) {
    if (router_.thread->isStopAutoRouterRequested()) break;
    for (int i = 0; i < currentItem->netCount(); i++) {
      if (router_.thread->isStopAutoRouterRequested()) break;
      if (autorouterSettings && autorouterSettings->maxItems && *autorouterSettings->maxItems > 0 &&
          router_.totalItemsRouted >= *autorouterSettings->maxItems) {
        router_.job->logInfo("Max items limit reached (" + std::to_string(*autorouterSettings->maxItems) +
                             "). Stopping auto-router.");
        router_.thread->requestStop();
        break;
      }
      router_.totalItemsRouted++;
      RoutingBoard& board = *router_.board;
      board.startMarkingChangedArea();
      ItemSet rippedItemList;
      maze::RipupCosts rippedItemCosts;
      int currentNetNo = currentItem->getNetNumber(i);
      if (profile) {
        router_.profileRouteItemCount++;
        rules::Net* routeNet = board.rules->nets.get(currentNetNo);
        if (routeNet != nullptr && routeNet->containsPlane()) router_.profilePlaneItemCount++;
      }
      // The airline is only shown, not used for routing: cleared here, it tells the connection length.
      if (profile) router_.airLine.reset();
      int64_t routeItemStart = profile ? nanoTime() : 0;
      PerformanceProfiler::start("autoroute_item");
      rules::Net* currentRouteNet = board.rules->nets.get(currentNetNo);
      std::optional<FailedConnectionPair> failedPairKey;
      if (currentRouteNet != nullptr && !currentRouteNet->containsPlane()) {
        failedPairKey = FailedConnectionPair::of(*currentItem, currentNetNo);
      }
      std::optional<AutorouteAttemptResult> attempt;
      if (failedPairKey && zeroRipupFailedPairs.count(*failedPairKey) > 0) {
        attempt = AutorouteAttemptResult(AutorouteAttemptState::FAILED,
                                         "Skipped reverse attempt in same pass (pair already failed with 0 ripups).");
      } else {
        attempt = router_.autorouteItem(*currentItem, currentNetNo, rippedItemList, rippedItemCosts, passNo);
      }
      const AutorouteAttemptResult autorouterResult = *attempt;
      PerformanceProfiler::end("autoroute_item");
      if (!rippedItemList.empty()) {
        invalidateZeroRipupPairs(zeroRipupFailedPairs, rippedItemList);
      } else if (failedPairKey && autorouterResult.state == AutorouteAttemptState::FAILED) {
        auto bounds = netCandidateBounds.find(currentNetNo);
        zeroRipupFailedPairs[*failedPairKey] = bounds != netCandidateBounds.end() ? bounds->second : nullptr;
      }
      // The strict DRC check may have replaced the board.
      RoutingBoard& currentBoard = *router_.board;
      if (profile) {
        int64_t itemElapsedNanos = nanoTime() - routeItemStart;
        router_.profileAutorouteItemNanos += itemElapsedNanos;
        std::string name = netName(currentNetNo);
        auto np = std::find_if(netProfiles.begin(), netProfiles.end(),
                               [&](const NetPassProfile& p) { return p.netNo == currentNetNo; });
        if (np == netProfiles.end()) {
          netProfiles.push_back(NetPassProfile{currentNetNo, name});
          np = netProfiles.end() - 1;
        }
        np->totalNanos += itemElapsedNanos;
        np->attempts++;
        np->ripped += static_cast<int>(rippedItemList.size());
        if (autorouterResult.state == AutorouteAttemptState::ROUTED) {
          np->routed++;
        } else if (autorouterResult.state == AutorouteAttemptState::FAILED ||
                   autorouterResult.state == AutorouteAttemptState::INSERT_ERROR) {
          np->failed++;
        } else {
          np->skipped++;
        }
        {
          std::optional<geometry::planar::FloatLine> line = router_.getAirLine();
          size_t lengthClass = 0;  // no airline: already connected, skipped or failed before the search
          if (currentRouteNet != nullptr && currentRouteNet->containsPlane()) {
            lengthClass = 1;
          } else if (line) {
            double lengthMm = line->a.distance(line->b) / boardUnitsPerMm;
            lengthClass = 2;
            while (lengthClass < LENGTH_CLASS_COUNT - 1 && lengthMm > LENGTH_CLASS_LIMITS_MM[lengthClass - 2]) {
              lengthClass++;
            }
          }
          LengthClassProfile& lp = lengthProfiles[lengthClass];
          lp.totalNanos += itemElapsedNanos;
          lp.attempts++;
          lp.ripped += static_cast<int>(rippedItemList.size());
          if (autorouterResult.state == AutorouteAttemptState::ROUTED) lp.routed++;
          else if (autorouterResult.state == AutorouteAttemptState::FAILED ||
                   autorouterResult.state == AutorouteAttemptState::INSERT_ERROR) lp.failed++;
        }
        slowItemProfiles.push_back(ItemPassProfile{itemElapsedNanos, currentNetNo, name,
                                                   simpleClassName(*currentItem), currentItem->getId(),
                                                   autorouterResult.state, static_cast<int>(rippedItemList.size())});
      }
      if (router_.ripupMemory.isKeptAway(currentNetNo)) keptAwayNetsAttemptedInPass.insert(currentNetNo);
      rememberRipups(currentNetNo, rippedItemList, passNo);
      if (autorouterResult.state == AutorouteAttemptState::ROUTED) {
        std::string name = netName(currentNetNo);
        currentBoard.failureLog->recordSuccess(currentItem, &name);
        ++routed;
      } else if (autorouterResult.state == AutorouteAttemptState::ALREADY_CONNECTED ||
                 autorouterResult.state == AutorouteAttemptState::NO_UNCONNECTED_NETS ||
                 autorouterResult.state == AutorouteAttemptState::CONNECTED_TO_PLANE) {
        std::string name = netName(currentNetNo);
        currentBoard.failureLog->recordSuccess(currentItem, &name);
        ++skipped;
      } else {
        std::string name = netName(currentNetNo);
        currentBoard.failureLog->recordFailure(currentItem, passNo, autorouterResult.state,
                                               autorouterResult.details.empty() ? nullptr : &autorouterResult.details,
                                               autorouterResult.failureReason ? &*autorouterResult.failureReason
                                                                              : nullptr,
                                               &name);
        router_.job->logDebug("Autorouter " + (autorouterResult.details.empty() ? std::string("null") : autorouterResult.details));
        int failureCount = currentBoard.failureLog->getFailureCount(currentItem);
        if (failureCount >= 2) {
          if (designBlocked(currentBoard, *currentItem, currentNetNo)) {
            FailureReason reason(FailureReason::FailureType::DESIGN_BLOCKED, designBlockedDescription());
            currentBoard.failureLog->recordNetFailure(&name, &reason);
          } else {
            std::vector<Item*> tracesToRip = failedNetRipItems(currentBoard, *currentItem, currentNetNo);
            if (!tracesToRip.empty()) {
              currentBoard.removeItems(tracesToRip);
              invalidateZeroRipupPairs(zeroRipupFailedPairs, tracesToRip);
            }
          }
        }
        if (itemsToGoCount <= 5 || failureCount >= 3) {
          router_.job->logDebug("Pass #" + std::to_string(passNo) + ": Failed to route " +
                                simpleClassName(*currentItem) + " on net '" + name + "' (" +
                                std::to_string(itemsToGoCount) + " items remaining, " + std::to_string(failureCount) +
                                " failures). State: " + toString(autorouterResult.state));
        }
        ++notRouted;
      }
      --itemsToGoCount;
      rippedItemCount += static_cast<int>(rippedItemList.size());
      updateProgress(routerCounters, itemsToGoCount, rippedItemCount, notRouted, routed, skipped);
    }
  }
  if (router_.removeUnconnectedVias) {
    router_.removeTails(Item::StopConnectionOption::NONE);
  } else {
    router_.removeTails(Item::StopConnectionOption::FANOUT_VIA);
  }
  int64_t finalStatisticsStart = profile ? nanoTime() : 0;
  std::shared_ptr<core::scoring::BoardStatistics> boardStatistics =
      router_.hasBoardStatisticsReaders() ? std::make_shared<core::scoring::BoardStatistics>(*router_.board)
                                          : nullptr;
  if (profile) {
    int64_t elapsed = nanoTime() - finalStatisticsStart;
    router_.profileBoardStatisticsNanos += elapsed;
    router_.profileIntermediateStatisticsNanos += elapsed;
  }
  routerCounters.passCount = passNo;
  routerCounters.queuedToBeRoutedCount = itemsToGoCount;
  routerCounters.skippedCount = skipped;
  routerCounters.rippedCount = rippedItemCount;
  routerCounters.failedToBeRoutedCount = notRouted;
  routerCounters.routedCount = routed;
  std::set<int> currentIncompleteNets;
  routerCounters.incompleteCount = router_.calculateIncompleteCount(*router_.board, &currentIncompleteNets);
  if (!router_.thread->isStopAutoRouterRequested()) {
    resolveKeptAwayOutcomes(keptAwayNetsAttemptedInPass, currentIncompleteNets, routerCounters, passNo);
  }
  router_.fireBoardUpdatedEvent(boardStatistics.get(), routerCounters, router_.board.get());
  int incompleteCount = routerCounters.incompleteCount.value_or(0);
  if (previousIncompleteCount_ >= 0 && incompleteCount >= previousIncompleteCount_) {
    stagnationCount_++;
  } else {
    stagnationCount_ = 0;
  }
  previousIncompleteCount_ = incompleteCount;
  previousIncompleteNets_ = std::move(currentIncompleteNets);
  int64_t passDuration = currentTimeMillis() - passStartTime;
  int currentRipupCost = router_.startRipupCosts * passNo;
  PerformanceProfiler::recordPass(passNo, incompleteCount, passDuration, currentRipupCost);
  router_.logBenchmarkProfile(passNo);
  if (profile) {
    logPassBreakdownProfile(passNo, netProfiles, slowItemProfiles);
    logLengthClassProfile(passNo, lengthProfiles);
  }
  router_.airLine.reset();
  return routed > 0 || notRouted > 0;
}

std::map<int, IntBoxPtr> AutoroutePassRunner::buildPaddedNetBounds(const std::vector<Item*>& autorouteItemList) {
  std::map<int, IntBoxPtr> bounds;
  for (Item* item : autorouteItemList) {
    IntBoxPtr box = item->boundingBox();
    for (int i = 0; i < item->netCount(); i++) {
      int netNo = item->getNetNumber(i);
      auto it = bounds.find(netNo);
      if (it == bounds.end()) {
        bounds.emplace(netNo, box);
      } else {
        it->second = it->second->unionWith(*box);
      }
    }
  }
  for (auto& [netNo, box] : bounds) {
    int pad = std::max(100000, std::max(box->width(), box->height()) / 2);
    box = box->offset(pad);
  }
  return bounds;
}

void AutoroutePassRunner::invalidateZeroRipupPairsImpl(ZeroRipupPairs& zeroRipupFailedPairs,
                                                       const std::vector<Item*>& rippedItems) {
  if (zeroRipupFailedPairs.empty() || rippedItems.empty()) return;
  for (auto it = zeroRipupFailedPairs.begin(); it != zeroRipupFailedPairs.end();) {
    const IntBoxPtr& region = it->second;
    bool remove = region == nullptr;
    if (!remove) {
      for (Item* ripped : rippedItems) {
        if (ripped->boundingBox()->intersects(*region)) {
          remove = true;
          break;
        }
      }
    }
    it = remove ? zeroRipupFailedPairs.erase(it) : std::next(it);
  }
}

int AutoroutePassRunner::componentPinCount(RoutingBoard* board, Item& item) {
  int componentId = item.getComponentId();
  if (componentId <= 0 || board == nullptr) return 0;
  auto* component = board->components.get(componentId);
  if (component == nullptr || component->getPackage() == nullptr) return 0;
  return component->getPackage()->pinCount();
}

bool AutoroutePassRunner::deterministicItemLess(RoutingBoard* board, Item* a, Item* b) {
  int netA = a->netCount() > 0 ? a->getNetNumber(0) : 0;
  int netB = b->netCount() > 0 ? b->getNetNumber(0) : 0;
  if (netA != netB) return netA < netB;
  int pinsA = componentPinCount(board, *a);
  int pinsB = componentPinCount(board, *b);
  if (pinsA != pinsB) return pinsA > pinsB;
  return a->getId() < b->getId();
}

void AutoroutePassRunner::reorderSingleThreadItems(std::vector<Item*>& autorouteItemList, int passNo) {
  std::vector<Item*> planeItems;
  std::vector<Item*> signalItems;
  for (Item* item : autorouteItemList) {
    (router_.isPlaneItem(item, router_.board.get()) ? planeItems : signalItems).push_back(item);
  }
  if (signalItems.empty()) return;
  RoutingBoard* board = router_.board.get();
  auto less = [board](Item* a, Item* b) { return deterministicItemLess(board, a, b); };
  std::optional<int> orderSeed =
      router_.settings->autorouter ? router_.settings->autorouter->itemOrderSeed : std::nullopt;
  if (stagnationCount_ >= 2 || orderSeed) {
    std::stable_sort(signalItems.begin(), signalItems.end(), less);
    int64_t seed = static_cast<int64_t>(passNo) * 1000003LL + board->rules->nets.maxNetNumber();
    if (orderSeed) seed = seed * 31LL + *orderSeed;
    JavaRandom random(seed);
    javaShuffle(signalItems, random);
    router_.job->logDebug("Pass #" + std::to_string(passNo) + ": applied deterministic permutation to " +
                          std::to_string(signalItems.size()) + " signal items (stagnation count: " +
                          std::to_string(stagnationCount_) + ").");
  } else if (!previousIncompleteNets_.empty()) {
    std::vector<Item*> persistentItems;
    std::vector<Item*> otherItems;
    for (Item* item : signalItems) {
      bool isPersistent = false;
      for (int i = 0; i < item->netCount(); i++) {
        if (previousIncompleteNets_.count(item->getNetNumber(i)) > 0) {
          isPersistent = true;
          break;
        }
      }
      (isPersistent ? persistentItems : otherItems).push_back(item);
    }
    std::stable_sort(persistentItems.begin(), persistentItems.end(), less);
    std::stable_sort(otherItems.begin(), otherItems.end(), less);
    signalItems = std::move(persistentItems);
    signalItems.insert(signalItems.end(), otherItems.begin(), otherItems.end());
  } else {
    std::stable_sort(signalItems.begin(), signalItems.end(), less);
  }
  keptAwayNetsLast(signalItems);
  autorouteItemList = std::move(planeItems);
  autorouteItemList.insert(autorouteItemList.end(), signalItems.begin(), signalItems.end());
}

void AutoroutePassRunner::priorityItemsFirst(std::vector<Item*>& autorouteItemList) {
  std::vector<Item*> planeItems;
  std::vector<Item*> priorityItems;
  std::vector<Item*> otherItems;
  for (Item* item : autorouteItemList) {
    if (router_.isPlaneItem(item, router_.board.get())) {
      planeItems.push_back(item);
    } else if (isRoutedFirst(*item)) {
      priorityItems.push_back(item);
    } else {
      otherItems.push_back(item);
    }
  }
  if (priorityItems.empty()) return;
  autorouteItemList = std::move(planeItems);
  autorouteItemList.insert(autorouteItemList.end(), priorityItems.begin(), priorityItems.end());
  autorouteItemList.insert(autorouteItemList.end(), otherItems.begin(), otherItems.end());
}

bool AutoroutePassRunner::isRoutedFirst(Item& item) {
  for (int i = 0; i < item.netCount(); i++) {
    rules::Net* net = router_.board->rules->nets.get(item.getNetNumber(i));
    if (net != nullptr && net->isRoutedFirst()) return true;
  }
  return false;
}

void AutoroutePassRunner::keptAwayNetsLast(std::vector<Item*>& signalItems) {
  if (router_.ripupMemory.activeCount() == 0) return;
  std::vector<Item*> keptAway;
  std::vector<Item*> others;
  for (Item* item : signalItems) {
    bool isKeptAway = false;
    for (int i = 0; i < item->netCount(); i++) {
      if (router_.ripupMemory.isKeptAway(item->getNetNumber(i))) {
        isKeptAway = true;
        break;
      }
    }
    (isKeptAway ? keptAway : others).push_back(item);
  }
  signalItems = std::move(others);
  signalItems.insert(signalItems.end(), keptAway.begin(), keptAway.end());
}

void AutoroutePassRunner::rememberRipups(int netNo, const ItemSet& rippedItemList, int passNo) {
  if (rippedItemList.empty()) return;
  std::set<int> started = router_.ripupMemory.recordRipup(netNo, rippedItemList, passNo);
  if (!started.empty()) {
    logDebug(passNo, "net '" + netName(netNo) + "' moved " + netNames(started) +
                         " aside a second time; they will not rip it back.");
  }
}

void AutoroutePassRunner::resolveKeptAwayOutcomes(const std::set<int>& keptAwayNetsAttempted,
                                                  const std::set<int>& incompleteNets,
                                                  core::RouterCounters& routerCounters, int passNo) {
  if (keptAwayNetsAttempted.empty()) return;
  int itemsRemovedByFlip = 0;
  for (int netNo : keptAwayNetsAttempted) {
    std::set<int> keptAwayFrom = router_.ripupMemory.netsNotToRip(netNo);
    if (keptAwayFrom.empty()) continue;
    bool routed = incompleteNets.count(netNo) == 0;
    for (int keptFromNet : keptAwayFrom) {
      RipupMemory::Outcome outcome = router_.ripupMemory.recordOutcome(netNo, keptFromNet, routed, passNo);
      std::string message;
      switch (outcome) {
        case RipupMemory::Outcome::RESOLVED:
          message = "routed without ripping '" + netName(keptFromNet) + "'.";
          break;
        case RipupMemory::Outcome::FLIPPED: {
          int ripped = ripInCorridors(keptFromNet, netNo);
          itemsRemovedByFlip += ripped;
          message = "failed again without ripping '" + netName(keptFromNet) + "'; " + std::to_string(ripped) +
                    " item(s) of it removed from its way, '" + netName(keptFromNet) + "' is now kept away from it.";
          break;
        }
        case RipupMemory::Outcome::RETIRED:
          recordMaxRipupDepthFailure(netNo, keptFromNet, incompleteNets);
          message = "failed again while '" + netName(keptFromNet) + "' was kept away; the pair is released.";
          break;
        case RipupMemory::Outcome::NONE:
          message = "failed without ripping '" + netName(keptFromNet) + "'.";
          break;
      }
      logDebug(passNo, "net '" + netName(netNo) + "' " + message);
    }
  }
  if (itemsRemovedByFlip > 0) {
    routerCounters.incompleteCount = router_.calculateIncompleteCount(*router_.board);
  }
}

void AutoroutePassRunner::recordMaxRipupDepthFailure(int netNo, int keptFromNet, const std::set<int>& incompleteNets) {
  auto& failureLog = router_.board->failureLog;
  if (failureLog == nullptr) return;
  std::string name = netName(netNo);
  std::string keptFromName = netName(keptFromNet);
  std::string depth = std::to_string(RipupMemory::MAX_FAILURES_WHILE_KEPT_AWAY);
  FailureReason reason(FailureReason::FailureType::MAX_RIPUP_DEPTH_REACHED,
                       "Cyclic rip-up conflict with net '" + keptFromName +
                           "' exhausted anti-oscillation retry depth (" + depth + " failed passes in each direction).");
  failureLog->recordNetFailure(&name, &reason);
  if (incompleteNets.count(keptFromNet) > 0) {
    FailureReason other(FailureReason::FailureType::MAX_RIPUP_DEPTH_REACHED,
                        "Cyclic rip-up conflict with net '" + name + "' exhausted anti-oscillation retry depth (" +
                            depth + " failed passes in each direction).");
    failureLog->recordNetFailure(&keptFromName, &other);
  }
}

int AutoroutePassRunner::ripInCorridors(int netNo, int failedNetNo) {
  RoutingBoard& board = *router_.board;
  std::vector<drc::AirLine> airlines = drc::DesignRulesChecker(board).getAllAirlines();
  ItemSet inTheWay;
  for (const auto& airline : airlines) {
    if (airline.net == nullptr || airline.net->netNumber != failedNetNo) continue;
    IntBoxPtr corridor = LastMileBlockerRipup::corridor(airline.fromCorner, airline.toCorner);
    for (auto* object : board.overlappingObjects(*corridor, -1)) {
      auto* item = fastCast<Item>(object);
      if (item != nullptr && item->containsNet(netNo) && LastMileBlockerRipup::isRemovableBlocker(*item, failedNetNo)) {
        inTheWay.insert(item);
      }
    }
  }
  if (!inTheWay.empty()) {
    board.removeItems(std::vector<Item*>(inTheWay.begin(), inTheWay.end()));
  }
  return static_cast<int>(inTheWay.size());
}

void AutoroutePassRunner::logDebug(int passNo, const std::string& message) {
  if (router_.job != nullptr) router_.job->logDebug("Pass #" + std::to_string(passNo) + ": " + message);
}

std::string AutoroutePassRunner::netName(int netNo) {
  rules::Net* net = router_.board->rules->nets.get(netNo);
  return net != nullptr ? net->name : "net#" + std::to_string(netNo);
}

std::string AutoroutePassRunner::netNames(const std::set<int>& netNumbers) {
  std::string names;
  for (int netNo : netNumbers) {
    if (!names.empty()) names += ", ";
    names += '\'' + netName(netNo) + '\'';
  }
  return names;
}

void AutoroutePassRunner::resetAntiOscillationState() {
  previousIncompleteNets_.clear();
  previousIncompleteCount_ = -1;
  stagnationCount_ = 0;
}

void AutoroutePassRunner::logIncompleteDetails(int passNo, int itemsToGoCount, const core::RouterCounters& counters) {
  int incompleteCount = counters.incompleteCount.value_or(0);
  if (incompleteCount <= 0) return;
  router_.job->logDebug("Pass #" + std::to_string(passNo) + ": " + std::to_string(incompleteCount) +
                        " incompletes across " + std::to_string(itemsToGoCount) + " items to route");
  RoutingBoard& board = *router_.board;
  for (int netNumber = 1; netNumber <= board.rules->nets.maxNetNumber(); netNumber++) {
    int netIncompletes = board.routingLedger().incompleteCount(netNumber);
    if (netIncompletes > 0) {
      router_.job->logDebug("  Net '" + netName(netNumber) + "' has " + std::to_string(netIncompletes) +
                            " incomplete(s)");
    }
  }
}

void AutoroutePassRunner::updateProgress(core::RouterCounters& counters, int itemsToGoCount, int rippedItemCount,
                                         int notRouted, int routed, int skipped) {
  router_.progressItemsSinceStatistics++;
  if (router_.progressItemsSinceStatistics >= BatchAutorouter::PROGRESS_STATISTICS_ITEM_INTERVAL &&
      router_.hasBoardStatisticsReaders()) {
    int64_t progressStatisticsStart = BatchAutorouter::isBenchmarkProfileEnabled() ? nanoTime() : 0;
    router_.progressStatistics = std::make_shared<core::scoring::BoardStatistics>(*router_.board, std::nullopt, false);
    router_.progressItemsSinceStatistics = 0;
    if (BatchAutorouter::isBenchmarkProfileEnabled()) {
      router_.profileBoardStatisticsNanos += nanoTime() - progressStatisticsStart;
    }
  }
  if (router_.shouldFireBoardUpdate()) {
    counters.queuedToBeRoutedCount = itemsToGoCount;
    counters.skippedCount = skipped;
    counters.rippedCount = rippedItemCount;
    counters.failedToBeRoutedCount = notRouted;
    counters.routedCount = routed;
    counters.incompleteCount = router_.calculateIncompleteCount(*router_.board);
    router_.fireBoardUpdatedEvent(router_.progressStatistics.get(), counters, router_.board.get());
  }
}

void AutoroutePassRunner::dropDesignBlockedItems(std::vector<Item*>& items) {
  size_t before = items.size();
  RoutingBoard& board = *router_.board;
  std::optional<std::set<int>> blockedNets = ruleBlockedNets(board);
  std::vector<Item*> kept;
  for (Item* item : items) {
    bool blocked = (board.failureLog->getFailureCount(item) > 0 ||
                    (blockedNets && item->netCount() == 1 && blockedNets->count(item->getNetNumber(0)) > 0)) &&
                   designBlocked(board, *item, item->netCount() > 0 ? item->getNetNumber(0) : -1);
    if (blocked && item->netCount() == 1) {
      std::string name = netName(item->getNetNumber(0));
      FailureReason reason(FailureReason::FailureType::DESIGN_BLOCKED, designBlockedDescription());
      board.failureLog->recordNetFailure(&name, &reason);
    }
    if (!blocked) kept.push_back(item);
  }
  items = std::move(kept);
  if (items.size() < before && router_.job != nullptr) {
    router_.job->logDebug("Not retrying " + std::to_string(before - items.size()) +
                          " item(s) whose open connections the design blocks (pins on foreign copper).");
  }
}

std::optional<std::set<int>> AutoroutePassRunner::ruleBlockedNets(RoutingBoard& board) {
  if (!board.ruleBlockedPins || board.ruleBlockedPins->empty()) return std::nullopt;
  std::set<int> nets;
  for (Pin* pin : board.getPins()) {
    if (pin->netCount() == 1 && board.ruleBlockedPins->count(pin->getId()) > 0) {
      nets.insert(pin->getNetNumber(0));
    }
  }
  if (nets.empty()) return std::nullopt;
  return nets;
}

bool AutoroutePassRunner::designBlocked(RoutingBoard& board, Item& item, int netNumber) {
  return item.netCount() == 1 && DesignBlocks::connectionsBlocked(board, item, netNumber);
}

std::vector<Item*> AutoroutePassRunner::failedNetRipItems(RoutingBoard& board, Item& failedItem, int netNumber) {
  std::vector<Item*> items = board.getConnectableItems(netNumber);
  int64_t pinCount = std::count_if(items.begin(), items.end(), [](Item* i) { return dynamic_cast<Pin*>(i) != nullptr; });
  bool branched = pinCount > 2;
  double scaled = board::model::structure::scale(1500, board::model::structure::Unit::UM, board.communication->unit);
  int offset = static_cast<int>(javaRound(board.communication->coordinateTransform.value().dsnToBoard(scaled)));
  IntBoxPtr region = failedItem.boundingBox()->offset(offset);
  std::vector<Item*> result;
  for (Item* i : items) {
    if ((dynamic_cast<Trace*>(i) != nullptr || dynamic_cast<Via*>(i) != nullptr) && !i->isUserFixed() &&
        i->netCount() == 1 && (!branched || region->intersects(*i->boundingBox()))) {
      result.push_back(i);
    }
  }
  return result;
}

void AutoroutePassRunner::logLengthClassProfile(int passNo, const std::vector<LengthClassProfile>& lengthProfiles) {
  int64_t totalNanos = 0;
  for (const LengthClassProfile& lp : lengthProfiles) totalNanos += lp.totalNanos;
  std::string sb = "BENCHMARK_PROFILE_LENGTH pass=" + std::to_string(passNo) + " total_ms=" +
                   std::to_string(totalNanos / 1000000);
  char buffer[256];
  for (size_t c = 0; c < lengthProfiles.size(); c++) {
    const LengthClassProfile& lp = lengthProfiles[c];
    std::string label;
    if (c == 0) label = "no-airline";
    else if (c == 1) label = "plane";
    else if (c - 2 < LENGTH_CLASS_LIMITS_MM.size()) label = "<=" + std::to_string(static_cast<int>(LENGTH_CLASS_LIMITS_MM[c - 2])) + "mm";
    else label = ">" + std::to_string(static_cast<int>(LENGTH_CLASS_LIMITS_MM.back())) + "mm";
    std::snprintf(buffer, sizeof(buffer), " | %s att=%d ms=%.1f (%.1f%%) avg_ms=%.2f ok=%d fail=%d rip=%d",
                  label.c_str(), lp.attempts, lp.totalNanos / 1000000.0,
                  totalNanos > 0 ? 100.0 * static_cast<double>(lp.totalNanos) / static_cast<double>(totalNanos) : 0.0,
                  lp.attempts > 0 ? lp.totalNanos / 1000000.0 / lp.attempts : 0.0, lp.routed, lp.failed, lp.ripped);
    sb += buffer;
  }
  FRLogger::info(sb);
}

void AutoroutePassRunner::logPassBreakdownProfile(int passNo, std::vector<NetPassProfile>& netProfiles,
                                                  std::vector<ItemPassProfile>& slowItemProfiles) {
  char buffer[512];
  if (!netProfiles.empty()) {
    std::stable_sort(netProfiles.begin(), netProfiles.end(),
                     [](const NetPassProfile& a, const NetPassProfile& b) { return a.totalNanos > b.totalNanos; });
    std::string sb = "BENCHMARK_PROFILE_NETS pass=" + std::to_string(passNo);
    size_t limit = std::min<size_t>(10, netProfiles.size());
    for (size_t idx = 0; idx < limit; idx++) {
      const auto& np = netProfiles[idx];
      std::snprintf(buffer, sizeof(buffer), " | #%d net=%s(%d) ms=%.1f att=%d ok=%d fail=%d skip=%d rip=%d",
                    static_cast<int>(idx + 1), np.netName.c_str(), np.netNo, np.totalNanos / 1000000.0, np.attempts,
                    np.routed, np.failed, np.skipped, np.ripped);
      sb += buffer;
    }
    FRLogger::info(sb);
  }
  if (!slowItemProfiles.empty()) {
    std::stable_sort(slowItemProfiles.begin(), slowItemProfiles.end(),
                     [](const ItemPassProfile& a, const ItemPassProfile& b) { return a.elapsedNanos > b.elapsedNanos; });
    std::string sb = "BENCHMARK_PROFILE_SLOW_ITEMS pass=" + std::to_string(passNo);
    size_t limit = std::min<size_t>(10, slowItemProfiles.size());
    for (size_t idx = 0; idx < limit; idx++) {
      const auto& ip = slowItemProfiles[idx];
      std::snprintf(buffer, sizeof(buffer), " | #%d %s#%d net=%s(%d) ms=%.1f state=%s rip=%d",
                    static_cast<int>(idx + 1), ip.itemType.c_str(), ip.itemId, ip.netName.c_str(), ip.netNo,
                    ip.elapsedNanos / 1000000.0, toString(ip.state), ip.ripped);
      sb += buffer;
    }
    FRLogger::info(sb);
  }
}

}  // namespace freerouting::autoroute::pipeline
