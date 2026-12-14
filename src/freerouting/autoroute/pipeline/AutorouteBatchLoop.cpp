#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"

#include "freerouting/autoroute/BoardHistory.hpp"
#include "freerouting/autoroute/RoutingFailureLog.hpp"
#include "freerouting/autoroute/pipeline/AutorouteSupport.hpp"
#include "freerouting/autoroute/pipeline/BatchFanout.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/autoroute/pipeline/LastMileBlockerRipup.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/debugview/DebugPublisher.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <cstdio>
#include <limits>
#include <stdexcept>

namespace freerouting::autoroute::pipeline {

using board::facade::RoutingBoard;
using board::model::items::Item;
using core::scoring::BoardStatistics;
using logger::FRLogger;

namespace {

template <typename... Args>
std::string format(const char* fmt, Args... args) {
  int size = std::snprintf(nullptr, 0, fmt, args...);
  std::string result(static_cast<size_t>(size) + 1, '\0');
  std::snprintf(result.data(), result.size(), fmt, args...);
  result.resize(static_cast<size_t>(size));
  return result;
}

double secondsSince(std::chrono::system_clock::time_point start) {
  auto millis =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now() - start).count();
  return static_cast<double>(millis) / 1000.0;
}

int incompleteOf(const BoardStatistics& statistics) { return statistics.connections.incompleteCount.value_or(0); }
int violationsOf(const BoardStatistics& statistics) { return statistics.clearanceViolations.totalCount.value_or(0); }

}  // namespace

void AutorouteBatchLoop::runFanoutStage(core::RoutingJob& job) {
  RoutingBoard& board = *router_.board;
  const float fanoutCpuSecondsStart = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
  const float fanoutAllocatedMbStart = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
  float fanoutPeakHeapMbObserved = AutorouteRuntimeMetrics::currentHeapUsageMb();
  int netConnectedSmdPins = 0;
  int alreadyConnectedAtStart = 0;
  int ignoredSmdPins = 0;
  std::vector<board::model::items::Pin*> smdPins = board.getSmdPins();
  for (auto* pin : smdPins) {
    if (pin->netCount() > 0) {
      if (pin->hasIgnoredNets()) {
        ignoredSmdPins++;
      } else {
        netConnectedSmdPins++;
        if (pin->getUnconnectedSet(pin->getNetNumber(0)).empty()) alreadyConnectedAtStart++;
      }
    }
  }
  int smdPinCount = static_cast<int>(smdPins.size());
  int pinsToFanout = netConnectedSmdPins - alreadyConnectedAtStart;
  int netlessPins = smdPinCount - netConnectedSmdPins - ignoredSmdPins;
  job.logInfo("Fanout stage started on board '" + board.getHash() + "' with " + std::to_string(pinsToFanout) +
              " of " + std::to_string(smdPinCount) + " SMD pins needing fanout (" +
              std::to_string(alreadyConnectedAtStart) + " already connected, " + std::to_string(netlessPins) +
              " netless, " + std::to_string(ignoredSmdPins) + " ignored).");
  auto progress = [&](const BatchFanout::FanoutPassStatus& status) {
    fanoutPeakHeapMbObserved = std::max(fanoutPeakHeapMbObserved, AutorouteRuntimeMetrics::currentHeapUsageMb());
    core::RouterCounters fanoutCounters;
    fanoutCounters.phase = "fanout";
    fanoutCounters.passCount = status.passNo;
    fanoutCounters.queuedToBeRoutedCount = status.pinsToGo;
    fanoutCounters.routedCount = status.routedCount;
    fanoutCounters.skippedCount = 0;
    fanoutCounters.rippedCount = 0;
    fanoutCounters.failedToBeRoutedCount = status.notRoutedCount + status.insertErrorCount;
    fanoutCounters.incompleteCount =
        status.boardStatistics != nullptr ? status.boardStatistics->connections.incompleteCount : std::nullopt;
    fanoutCounters.fanoutExtraViasCount = status.extraViasThisPass;
    router_.fireBoardUpdatedEvent(status.boardStatistics.get(), fanoutCounters, router_.board.get());
    debugview::DebugPublisher::publish(
        job.debug, *router_.board,
        {"fanout", status.passNo,
         "fanout pass " + std::to_string(status.passNo) + ", " + std::to_string(status.pinsToGo) + " pins to go",
         false, std::nullopt,
         {{"pinsToGo", static_cast<double>(status.pinsToGo)}, {"fanouted", static_cast<double>(status.routedCount)}}});
    if (status.passCompleted) {
      job.logInfo(format("Fanout pass #%d on board '%s' completed in %.2f seconds with %d SMD pin%s fanouted, %d not "
                         "routed, %d insert error%s, +%d extra via%s (%d SMD pin%s still to check in pass, ripup "
                         "costs=%d).",
                         status.passNo, router_.board->getHash().c_str(), status.passDurationMillis / 1000.0,
                         status.routedCount, status.routedCount == 1 ? "" : "s", status.notRoutedCount,
                         status.insertErrorCount, status.insertErrorCount == 1 ? "" : "s", status.extraViasThisPass,
                         status.extraViasThisPass == 1 ? "" : "s", status.pinsToGo, status.pinsToGo == 1 ? "" : "s",
                         status.ripupCosts));
    }
  };
  auto infoLogger = [&job](const std::string& message) { job.logInfo(message); };
  BatchFanout::FanoutRunSummary fanoutSummary =
      BatchFanout::fanoutBoard(board, *router_.settings, router_.thread.get(), progress, infoLogger);
  router_.fanoutTimedOut = fanoutSummary.isTimedOut;
  float fanoutCpuSecondsEnd = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
  float fanoutAllocatedMbEnd = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
  float fanoutCpuSecondsUsed;
  if (fanoutCpuSecondsStart >= 0.0F && fanoutCpuSecondsEnd >= fanoutCpuSecondsStart) {
    fanoutCpuSecondsUsed = fanoutCpuSecondsEnd - fanoutCpuSecondsStart;
  } else {
    float snapshot = AutorouteRuntimeMetrics::cpuSecondsSnapshot(&job);
    fanoutCpuSecondsUsed =
        snapshot > 0.0F ? snapshot : ((fanoutCpuSecondsStart < 0.0F || fanoutCpuSecondsEnd < 0.0F) ? -1.0F : 0.0F);
  }
  float fanoutAllocatedMb;
  if (fanoutAllocatedMbStart >= 0.0F && fanoutAllocatedMbEnd >= fanoutAllocatedMbStart) {
    fanoutAllocatedMb = fanoutAllocatedMbEnd - fanoutAllocatedMbStart;
  } else {
    float snapshot = AutorouteRuntimeMetrics::allocatedMemoryMbSnapshot(&job);
    fanoutAllocatedMb = snapshot > 0.0F
                            ? snapshot
                            : ((fanoutAllocatedMbStart < 0.0F || fanoutAllocatedMbEnd < 0.0F) ? -1.0F : 0.0F);
  }
  float fanoutPeakHeapMb = std::max(fanoutPeakHeapMbObserved, AutorouteRuntimeMetrics::currentHeapUsageMb());
  fanoutPeakHeapMb = std::max(fanoutPeakHeapMb, AutorouteRuntimeMetrics::peakHeapMbSnapshot(&job));
  const BatchFanout::EscapeStatistics& finalEscape = fanoutSummary.escapeStatistics;
  const char* fanoutCompletionStatus =
      fanoutSummary.isTimedOut ? "completed with timeout:"
                               : (router_.thread->isStopAutoRouterRequested() ? "interrupted:" : "completed:");
  job.logInfo(format("Fanout stage %s started with %d total SMD pins, completed in %.2f seconds, escaped pins: %d/%d "
                     "(%.1f%%), using %s total CPU seconds, %s GB total allocated, and %.1f MB peak heap usage.",
                     fanoutCompletionStatus, finalEscape.totalSmdPins, fanoutSummary.totalDurationMillis / 1000.0,
                     finalEscape.escapedCount, finalEscape.totalSmdPins, finalEscape.escapedPercentage,
                     AutorouteRuntimeMetrics::formatOptionalMetric(fanoutCpuSecondsUsed, "%.2f").c_str(),
                     AutorouteRuntimeMetrics::formatOptionalMetric(
                         fanoutAllocatedMb < 0.0F ? -1.0F : fanoutAllocatedMb / 1024.0F, "%.2f")
                         .c_str(),
                     static_cast<double>(fanoutPeakHeapMb)));
}

bool AutorouteBatchLoop::run() {
  if (router_.job == nullptr) throw std::invalid_argument("routing job");
  core::RoutingJob& job = *router_.job;
  settings::RouterSettings& settings = *router_.settings;
  core::StoppableThread& thread = *router_.thread;
  const bool isOptimizerAutorouter = router_.isOptimizerAutorouter;
  bool anyRoutable = false;
  for (int i = 0; i < settings.getLayerCount(); i++) {
    if (settings.getLayerActive(i) && router_.board->layerStructure->layers[static_cast<size_t>(i)].isSignal) {
      anyRoutable = true;
      break;
    }
  }
  if (!anyRoutable) {
    FRLogger::warn("Cannot start autorouter: all layers are disabled.");
    router_.fireTaskStateChangedEvent({&router_, TaskState::CANCELLED, 0, router_.board->getHash()});
    throw std::invalid_argument("Cannot start autorouter: all layers are disabled.");
  }
  router_.fireTaskStateChangedEvent({&router_, TaskState::STARTED, 0, router_.board->getHash()});
  int optimizerThreads = settings.getOptimizerMaxThreads();
  job.logInfo("Pipeline thread limits: autorouter pass is single-threaded, optimizer.max_threads=" +
              std::to_string(optimizerThreads) + ".");
  router_.sessionStartTime = std::chrono::system_clock::now();
  router_.initialUnroutedCount = router_.calculateIncompleteCount(*router_.board);
  router_.resetAntiOscillationState();
  router_.lastStopReason.reset();
  router_.board->failureLog->clear();
  BoardHistory bh(job.routerSettings);
  if (settings.getLayerCount() > 0) {
    int layerCount = settings.getLayerCount();
    std::vector<double> prefCosts(static_cast<size_t>(layerCount));
    std::vector<double> againstCosts(static_cast<size_t>(layerCount));
    for (int i = 0; i < layerCount; i++) {
      prefCosts[static_cast<size_t>(i)] = settings.getPreferredDirectionTraceCosts(i);
      againstCosts[static_cast<size_t>(i)] = settings.getAgainstPreferredDirectionTraceCosts(i);
    }
    PerformanceProfiler::recordConfiguration(settings.getViaCosts(), settings.getPlaneViaCosts(), prefCosts,
                                             againstCosts);
  }
  job.logDebug(std::string("Checking fanout pre-pass. settings.fanout.enabled=") +
               (settings.isFanoutEnabled() ? "true" : "false") +
               ", smdPins=" + std::to_string(router_.board->getSmdPins().size()));
  std::chrono::system_clock::time_point fanoutStageStart{};
  float fanoutStageCpuStart = -1.0F;
  std::shared_ptr<BoardStatistics> fanoutBeforeStats;
  if (settings.isFanoutEnabled()) {
    fanoutStageStart = std::chrono::system_clock::now();
    fanoutStageCpuStart = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
    fanoutBeforeStats = std::make_shared<BoardStatistics>(*router_.board);
    if (router_.board->getSmdPins().empty()) {
      job.logInfo("Fanout stage is enabled but skipped because the board has no SMD pins.");
    } else {
      runFanoutStage(job);
    }
  }
  if (fanoutBeforeStats != nullptr) {
    auto fanoutAfterStats = std::make_shared<BoardStatistics>(*router_.board);
    core::PhaseDetail& phase = job.resultPhaseMetrics.fanout;
    phase.before = core::PhaseSnapshot{};
    phase.before->boardStatistics = fanoutBeforeStats;
    phase.before->scoreSource = "not_applicable";
    phase.after = core::PhaseSnapshot{};
    phase.after->boardStatistics = fanoutAfterStats;
    phase.after->scoreSource = "not_applicable";
    phase.durationSeconds = static_cast<float>(secondsSince(fanoutStageStart));
    float fanoutStageCpuEnd = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
    if (fanoutStageCpuStart >= 0.0F && fanoutStageCpuEnd >= fanoutStageCpuStart) {
      phase.cpuSeconds = fanoutStageCpuEnd - fanoutStageCpuStart;
    }
  }
  int currentUnrouted = router_.calculateIncompleteCount(*router_.board);
  auto routerEnabled = [&settings]() {
    return settings.getRunRouter() && (!settings.autorouter->maxPasses || *settings.autorouter->maxPasses >= 0);
  };
  const bool isRouterEnabled = routerEnabled();
  std::chrono::system_clock::time_point autorouterStageStart{};
  float autorouterCpuStart = -1.0F;
  float autorouterAllocatedStart = -1.0F;
  std::shared_ptr<BoardStatistics> autorouterBeforeStats;
  if (isRouterEnabled) {
    autorouterStageStart = std::chrono::system_clock::now();
    autorouterCpuStart = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
    autorouterAllocatedStart = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
    autorouterBeforeStats = std::make_shared<BoardStatistics>(*router_.board);
    float routerScoreBefore = BoardStatistics(*router_.board).getRouterScore(job.routerSettings.get());
    job.logInfo(format("Auto-routing stage started on board '%s' with baseline score %.2f for %d unrouted item%s.",
                       router_.board->getHash().c_str(), static_cast<double>(routerScoreBefore), currentUnrouted,
                       currentUnrouted == 1 ? "" : "s"));
  }
  bool continueAutorouting = isRouterEnabled;
  if (isRouterEnabled) {
    router_.passLoopStartHash = router_.board->getHash();
    if (router_.repeatsEarlierPassLoop(router_.passLoopStartHash)) {
      router_.lastStopReason = BatchAutorouter::StopReason::REPEATED;
      continueAutorouting = false;
      job.logInfo(
          "Pass loop skipped: fanout left the board an earlier pass loop with the same settings started on.");
    }
  }
  auto stopFor = [this](BatchAutorouter::StopReason reason) {
    if (!router_.lastStopReason) router_.lastStopReason = reason;
    router_.thread->requestStopAutoRouter();
  };
  int currentPass = 1;
  int consecutiveNoImprovementPasses = 0;
  bool fanoutRecoveryApplied = false;
  int lastMileAttempts = 0;
  float lastBestScore = -std::numeric_limits<float>::infinity();
  float globalBestScore = -std::numeric_limits<float>::infinity();
  int passOfBestScore = 0;
  int incompleteCountAtBestScore = 0;
  const int stagnationPassLimit = settings.autorouter && settings.autorouter->stagnationPassLimit
                                      ? *settings.autorouter->stagnationPassLimit
                                      : BatchAutorouter::STAGNATION_PASS_LIMIT;
  while (continueAutorouting && !thread.isStopAutoRouterRequested()) {
    if (job.state == core::RoutingJobState::TIMED_OUT) {
      stopFor(BatchAutorouter::StopReason::TIMED_OUT);
    }
    std::string currentBoardHash = router_.board->getHash();
    if (settings.autorouter->maxPasses && *settings.autorouter->maxPasses > 0 &&
        currentPass > *settings.autorouter->maxPasses) {
      stopFor(BatchAutorouter::StopReason::MAX_PASSES);
      break;
    }
    job.setCurrentPass(currentPass);
    router_.fireTaskStateChangedEvent({&router_, TaskState::RUNNING, currentPass, currentBoardHash});
    bh.add(*router_.board);
    const std::string passStartBoardHash = currentBoardHash;
    const std::string perfId =
        "BatchAutorouter.autoroute_pass #" + std::to_string(currentPass) + " on board '" + passStartBoardHash + "'";
    FRLogger::traceEntry(perfId);
    continueAutorouting = router_.autoroutePass(currentPass);
    auto boardStatisticsAfter = std::make_shared<BoardStatistics>(*router_.board);
    float boardScoreAfter = boardStatisticsAfter->getRouterScore(job.routerSettings.get());
    if (bh.size() >= BatchAutorouter::STOP_AT_PASS_MINIMUM || thread.isStopAutoRouterRequested()) {
      if ((currentPass % BatchAutorouter::STOP_AT_PASS_MODULO == 0 &&
           currentPass >= BatchAutorouter::STOP_AT_PASS_MINIMUM) ||
          thread.isStopAutoRouterRequested()) {
        if (bh.getMaxScore() > boardScoreAfter) {
          auto boardToRestore = bh.restoreBoard(BatchAutorouter::MAXIMUM_TRIES_ON_THE_SAME_BOARD);
          if (boardToRestore == nullptr) {
            job.logInfo("The router was not able to improve the board, stopping the auto-router.");
            stopFor(BatchAutorouter::StopReason::NO_IMPROVEMENT);
            break;
          }
          int boardToRestoreRank = bh.getRank(*boardToRestore);
          if (stagnationPassLimit > 0 && boardToRestoreRank > BatchAutorouter::BOARD_RANK_LIMIT) {
            stopFor(BatchAutorouter::StopReason::STAGNATION);
            break;
          }
          router_.board = boardToRestore;
          router_.resetAntiOscillationState();
          consecutiveNoImprovementPasses = 0;
          boardStatisticsAfter = std::make_shared<BoardStatistics>(*router_.board);
          boardScoreAfter = boardStatisticsAfter->getRouterScore(job.routerSettings.get());
          lastBestScore = boardScoreAfter;
          currentBoardHash = router_.board->getHash();
          job.logDebug("Restoring an earlier board that has the score of " +
                       FRLogger::formatScore(boardScoreAfter, incompleteOf(*boardStatisticsAfter),
                                             violationsOf(*boardStatisticsAfter)) +
                       ".");
        }
      }
    }
    double autorouterPassDuration = FRLogger::traceExit(perfId);
    std::string strategyTag = router_.getStrategyName() ? " [" + *router_.getStrategyName() + "]" : "";
    std::string passCompletedMessage =
        format("Auto-routing pass #%d%s on board '%s' was completed in %.2f seconds with score %s", currentPass,
               strategyTag.c_str(), currentBoardHash.c_str(), autorouterPassDuration,
               FRLogger::formatScore(boardScoreAfter, incompleteOf(*boardStatisticsAfter),
                                     violationsOf(*boardStatisticsAfter))
                   .c_str());
    if (job.resourceUsage.cpuTimeUsed > 0) {
      passCompletedMessage += format(", using %.2f CPU seconds and the job allocated %.2f GB of memory so far.",
                                     static_cast<double>(job.resourceUsage.cpuTimeUsed),
                                     static_cast<double>(job.resourceUsage.maxMemoryUsed / 1024.0F));
    } else {
      passCompletedMessage += ".";
    }
    if (!isOptimizerAutorouter) {
      job.logInfo(passCompletedMessage);
      debugview::DebugPublisher::publish(job.debug, *router_.board,
                                         {"routing", currentPass, "pass " + std::to_string(currentPass), false,
                                          boardScoreAfter, {}});
    }
    if (settings.autorouter->saveIntermediateStages.value_or(false)) {
      router_.fireBoardSnapshotEvent(router_.board.get());
    }
    int incompleteNow = incompleteOf(*boardStatisticsAfter);
    if (currentPass >= BatchAutorouter::STOP_AT_PASS_MINIMUM && continueAutorouting) {
      if (boardScoreAfter > lastBestScore + BatchAutorouter::STAGNATION_SCORE_THRESHOLD) {
        consecutiveNoImprovementPasses = 0;
        lastBestScore = boardScoreAfter;
      } else {
        consecutiveNoImprovementPasses++;
        if (settings.isFanoutEnabled() && !fanoutRecoveryApplied && incompleteOf(*boardStatisticsAfter) > 0 &&
            consecutiveNoImprovementPasses >= BatchAutorouter::FANOUT_RECOVERY_STAGNATION_PASSES) {
          const int incompletesBeforeRecovery = incompleteOf(*boardStatisticsAfter);
          router_.removeTails(Item::StopConnectionOption::NONE);
          boardStatisticsAfter = std::make_shared<BoardStatistics>(*router_.board);
          boardScoreAfter = boardStatisticsAfter->getRouterScore(job.routerSettings.get());
          lastBestScore = boardScoreAfter;
          consecutiveNoImprovementPasses = 0;
          passOfBestScore = currentPass;
          fanoutRecoveryApplied = true;
          job.logDebug("Applied one-time fanout recovery cleanup (removed fanout tails/vias). Incompletes: " +
                       std::to_string(incompletesBeforeRecovery) + " -> " +
                       std::to_string(incompleteOf(*boardStatisticsAfter)) + ".");
        }
        incompleteNow = incompleteOf(*boardStatisticsAfter);
        if (incompleteNow > 0 && incompleteNow <= BatchAutorouter::LAST_MILE_INCOMPLETE_LIMIT &&
            lastMileAttempts < BatchAutorouter::LAST_MILE_MAX_ATTEMPTS &&
            consecutiveNoImprovementPasses >= BatchAutorouter::LAST_MILE_STAGNATION_PASSES) {
          int removed = LastMileBlockerRipup::ripBlockers(*router_.board, &router_.ripupMemory);
          lastMileAttempts++;
          if (removed > 0) {
            boardStatisticsAfter = std::make_shared<BoardStatistics>(*router_.board);
            boardScoreAfter = boardStatisticsAfter->getRouterScore(job.routerSettings.get());
            lastBestScore = boardScoreAfter;
            consecutiveNoImprovementPasses = 0;
            job.logInfo("Last-mile rip-up removed " + std::to_string(removed) +
                        " blocking trace(s) or via(s) around " + std::to_string(incompleteNow) +
                        " remaining connection(s).");
          }
        }
        if (stagnationPassLimit > 0 && consecutiveNoImprovementPasses >= stagnationPassLimit) {
          std::string report = router_.buildUnroutedConnectionsReport();
          int incomplete = incompleteOf(*boardStatisticsAfter);
          job.logInfo("The router's score (" + FRLogger::formatFloat(boardScoreAfter) +
                      ") has not improved by more than 0.5 points in the last " +
                      std::to_string(stagnationPassLimit) + " passes (" + std::to_string(incomplete) + " item" +
                      (incomplete == 1 ? "" : "s") +
                      " still unconnected). Stopping the auto-router.\n"
                      "The following connections could not be routed -- please review your design "
                      "(e.g. check pad clearances, trace width rules, and available routing space):\n" +
                      report);
          stopFor(BatchAutorouter::StopReason::STAGNATION);
          break;
        }
      }
      if (boardScoreAfter > globalBestScore + BatchAutorouter::STAGNATION_SCORE_THRESHOLD) {
        globalBestScore = boardScoreAfter;
        passOfBestScore = currentPass;
        incompleteCountAtBestScore = incompleteOf(*boardStatisticsAfter);
      } else if (stagnationPassLimit > 0 && (currentPass - passOfBestScore) >= stagnationPassLimit) {
        std::string report = router_.buildUnroutedConnectionsReport();
        job.logInfo("The router's best score (" + FRLogger::formatFloat(globalBestScore) +
                    ") has not improved by more than 0.5 points since pass #" + std::to_string(passOfBestScore) +
                    ". Stopping the auto-router after " + std::to_string(currentPass) + " passes (" +
                    std::to_string(incompleteCountAtBestScore) + " item" +
                    (incompleteCountAtBestScore == 1 ? "" : "s") +
                    " still unconnected).\n"
                    "The following connections could not be routed -- please review your design "
                    "(e.g. check pad clearances, trace width rules, and available routing space):\n" +
                    report);
        stopFor(BatchAutorouter::StopReason::STAGNATION);
        break;
      }
    } else if (incompleteOf(*boardStatisticsAfter) == 0 &&
               boardScoreAfter > BatchAutorouter::STAGNATION_SCORE_THRESHOLD) {
      consecutiveNoImprovementPasses = 0;
      lastBestScore = boardScoreAfter;
    }
    if (continueAutorouting && !thread.isStopAutoRouterRequested()) {
      currentPass++;
    }
  }
  float currentFinalScore = BoardStatistics(*router_.board).getRouterScore(job.routerSettings.get());
  float bestHistoryScore = bh.getMaxScore();
  if (bestHistoryScore > currentFinalScore) {
    auto bestBoard = bh.restoreBestBoard();
    if (bestBoard != nullptr) {
      BoardStatistics currentStats(*router_.board);
      router_.board = bestBoard;
      BoardStatistics bestStats(*router_.board);
      job.logDebug("The final board state (score " +
                   FRLogger::formatScore(currentFinalScore, incompleteOf(currentStats), violationsOf(currentStats)) +
                   ") is worse than the best board seen during routing (score " +
                   FRLogger::formatScore(bestStats.getRouterScore(job.routerSettings.get()), incompleteOf(bestStats),
                                         violationsOf(bestStats)) +
                   "). Restoring the best board as the final result.");
    }
  }
  job.board = router_.board;
  if (!isOptimizerAutorouter) {
    debugview::DebugPublisher::publish(job.debug, *router_.board,
                                       {"routing", currentPass, "routing ended after pass " + std::to_string(currentPass),
                                        true, std::nullopt, {}});
  }
  if (!router_.lastStopReason) {
    if (job.state == core::RoutingJobState::TIMED_OUT) {
      router_.lastStopReason = BatchAutorouter::StopReason::TIMED_OUT;
    } else if (thread.isStopRequested()) {
      router_.lastStopReason = BatchAutorouter::StopReason::CANCELLED;
    } else if (thread.isStopAutoRouterRequested()) {
      router_.lastStopReason = BatchAutorouter::StopReason::STAGNATION;
    } else {
      router_.lastStopReason = BatchAutorouter::StopReason::COMPLETED;
    }
  }
  if (routerEnabled() && !thread.isStopAutoRouterRequested() &&
      router_.lastStopReason != BatchAutorouter::StopReason::REPEATED) {
    router_.removeTails(Item::StopConnectionOption::NONE);
  }
  if (isRouterEnabled && autorouterBeforeStats != nullptr) {
    auto autorouterAfterStats = std::make_shared<BoardStatistics>(*router_.board);
    core::PhaseDetail& phase = job.resultPhaseMetrics.autorouter;
    phase.before = core::PhaseSnapshot::fromBoardStatistics(autorouterBeforeStats, job.routerSettings.get(), "current");
    phase.before->score = phase.before->routerScore;
    phase.after = core::PhaseSnapshot::fromBoardStatistics(autorouterAfterStats, job.routerSettings.get(), "current");
    phase.after->score = phase.after->routerScore;
    phase.passesCompleted = std::max(0, currentPass);
    phase.durationSeconds = static_cast<float>(secondsSince(autorouterStageStart));
    float autorouterCpuEnd = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
    if (autorouterCpuStart >= 0.0F && autorouterCpuEnd >= autorouterCpuStart) {
      phase.cpuSeconds = autorouterCpuEnd - autorouterCpuStart;
    }
    float autorouterAllocatedEnd = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
    if (autorouterAllocatedStart >= 0.0F && autorouterAllocatedEnd >= autorouterAllocatedStart) {
      phase.totalAllocatedGb = (autorouterAllocatedEnd - autorouterAllocatedStart) / 1024.0F;
    }
    phase.peakHeapMb = AutorouteRuntimeMetrics::peakHeapMbSnapshot(&job);
  }
  bh.clear();
  if (router_.startNeckedRouted + router_.startNeckedFailed > 0) {
    job.logInfo("Start necked: " + std::to_string(router_.startNeckedRouted) +
                " connection(s) of nets that needed the neck before routed at the neck width without a class-width "
                "search, " +
                std::to_string(router_.startNeckedFailed) + " did not route.");
  }
  PerformanceProfiler::printResults();
  PerformanceProfiler::reset();
  if (!thread.isStopAutoRouterRequested()) {
    router_.fireTaskStateChangedEvent({&router_, TaskState::FINISHED, currentPass, router_.board->getHash()});
  } else {
    bool isTimedOut = job.state == core::RoutingJobState::TIMED_OUT;
    router_.fireTaskStateChangedEvent({&router_, isTimedOut ? TaskState::TIMED_OUT : TaskState::CANCELLED,
                                       currentPass, router_.board->getHash()});
  }
  return !thread.isStopAutoRouterRequested();
}

}  // namespace freerouting::autoroute::pipeline
