#include "freerouting/autoroute/pipeline/BatchOptimizer.hpp"

#include "freerouting/autoroute/pipeline/AutorouteSupport.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"
#include "freerouting/autoroute/pipeline/BatchFanout.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/optimize/StepSlider.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/core/RouterCounters.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <stdexcept>

namespace freerouting::autoroute {

// ---------------------------------------------------------------------------------------------
// ItemRouteResult

ItemRouteResult::ItemRouteResult(int itemId) : ItemRouteResult(itemId, 0, 0, 0, 0, 0, 1) { improved_ = false; }

ItemRouteResult::ItemRouteResult(int itemId, int viaCountBefore, int viaCountAfter, double traceLengthBefore,
                                 double traceLengthAfter, int incompleteCountBefore, int incompleteCountAfter)
    : itemId_(itemId),
      viaCountBefore_(viaCountBefore),
      viaCountAfter_(viaCountAfter),
      traceLengthBefore_(traceLengthBefore),
      traceLengthAfter_(traceLengthAfter),
      incompleteCountBefore_(incompleteCountBefore),
      incompleteCountAfter_(incompleteCountAfter) {
  if (incompleteCountAfter < incompleteCountBefore) {
    improved_ = true;
  } else if (incompleteCountAfter > incompleteCountBefore) {
    improved_ = false;
  } else if (viaCountAfter < viaCountBefore) {
    improved_ = true;
  } else if (viaCountAfter > viaCountBefore) {
    improved_ = false;
  } else {
    improved_ = traceLengthAfter < traceLengthBefore;
  }
  improvementPercentage_ = static_cast<float>(
      viaCountBefore != 0 && traceLengthBefore != 0
          ? 1.0 - ((static_cast<double>(viaCountAfter) / viaCountBefore + traceLengthAfter / traceLengthBefore) / 2)
          : 0);
}

int ItemRouteResult::compareTo(const ItemRouteResult& r) const {
  if (incompleteCountAfter_ < r.incompleteCountAfter_) return -1;
  if (incompleteCountAfter_ > r.incompleteCountAfter_) return 1;
  if (viaCountAfter_ < r.viaCountAfter_) return -1;
  if (viaCountAfter_ > r.viaCountAfter_) return 1;
  if (traceLengthAfter_ < r.traceLengthAfter_) return -1;
  if (traceLengthAfter_ > r.traceLengthAfter_) return 1;
  return itemId_ < r.itemId_ ? -1 : (itemId_ == r.itemId_ ? 0 : 1);
}

namespace pipeline {

using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using core::scoring::BoardStatistics;
using geometry::planar::FloatPoint;
using logger::FRLogger;

namespace {

std::string format(const char* fmt, ...) {
  char buffer[1024];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  return buffer;
}

int64_t currentTimeMillis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
      .count();
}

int64_t nanoTime() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

/// Java "%(,.2f": grouping separators, negative numbers in parentheses.
std::string groupedTwoDecimals(double value) {
  std::string digits = format("%.2f", std::abs(value));
  size_t dot = digits.find('.');
  std::string integerPart = digits.substr(0, dot);
  std::string grouped;
  int count = 0;
  for (size_t i = integerPart.size(); i-- > 0;) {
    grouped.insert(grouped.begin(), integerPart[i]);
    if (++count % 3 == 0 && i > 0) grouped.insert(grouped.begin(), ',');
  }
  std::string result = grouped + digits.substr(dot);
  return value < 0 ? "(" + result + ")" : result;
}

int incompleteOf(const BoardStatistics& stats) { return stats.connections.incompleteCount.value_or(0); }
int violationsOf(const BoardStatistics& stats) { return stats.clearanceViolations.totalCount.value_or(0); }

settings::OptimizerPatience patienceOf(const settings::RouterSettings& settings) {
  return settings.optimizer && settings.optimizer->patience ? *settings.optimizer->patience
                                                            : settings::OptimizerPatience::BALANCED;
}

}  // namespace

BatchOptimizer::BatchOptimizer(core::RoutingJob& job)
    : NamedAlgorithm(job.thread, job.board, job.routerSettings), job_(job) {}

std::unique_ptr<BatchOptimizer> BatchOptimizer::create(core::RoutingJob& job) {
  auto optimizer = std::make_unique<BatchOptimizer>(job);
  normalizeAlgorithm(job, *optimizer);
  return optimizer;
}

void BatchOptimizer::normalizeAlgorithm(core::RoutingJob& job, BatchOptimizer& optimizer) {
  if (!job.routerSettings->optimizer) job.routerSettings->optimizer.emplace();
  auto& algorithm = job.routerSettings->optimizer->algorithm;
  if (!algorithm || *algorithm != optimizer.getId()) {
    job.logWarning("The algorithm '" + algorithm.value_or("null") +
                   "' is not supported by the batch autorouter. The default algorithm '" + optimizer.getId() +
                   "' will be used instead.");
    algorithm = optimizer.getId();
  }
}

bool BatchOptimizer::containsOnlyUnfixedTraces(const board::model::items::ItemSet& itemList) {
  for (Item* currentItem : itemList) {
    if (currentItem->isUserFixed() || dynamic_cast<Trace*>(currentItem) == nullptr) return false;
  }
  return true;
}

std::optional<std::string> BatchOptimizer::evaluatePreFlightGuards(BoardStatistics& stats) {
  if (settings->optimizer && settings->optimizer->enablePreflightGuards == std::optional<bool>(false)) {
    return std::nullopt;
  }
  float initialScore = stats.getOptimizerScore(job_.routerSettings.get());
  const auto& bounds = stats.bounds;
  bool haveMinLength = bounds.minTraceLengthMm && *bounds.minTraceLengthMm > 0 && stats.traces.totalLengthMm;
  if (stats.vias.totalCount.value_or(0) == 0) {
    if (initialScore >= 950.0f) {
      return format("the board has no vias to eliminate and initial optimizer score (%.2f) is already >= 950.00",
                    static_cast<double>(initialScore));
    }
    if (haveMinLength && *stats.traces.totalLengthMm <= *bounds.minTraceLengthMm * 1.05f) {
      return format(
          "the board has no vias to eliminate and trace length (%.2f mm) is within 5%% of theoretical minimum (%.2f "
          "mm)",
          static_cast<double>(*stats.traces.totalLengthMm), static_cast<double>(*bounds.minTraceLengthMm));
    }
  }
  if (initialScore >= 995.0f) {
    return format("the initial optimizer score (%.2f) is already at or near theoretical maximum (995.00)",
                  static_cast<double>(initialScore));
  }
  if (haveMinLength && *stats.traces.totalLengthMm <= *bounds.minTraceLengthMm * 1.02f &&
      (!bounds.minViaCount || stats.vias.totalCount.value_or(0) <= *bounds.minViaCount)) {
    return format("total trace length (%.2f mm) is already within 2%% of the theoretical minimum (%.2f mm)",
                  static_cast<double>(*stats.traces.totalLengthMm), static_cast<double>(*bounds.minTraceLengthMm));
  }
  if (board && haveMinLength && *stats.traces.totalLengthMm <= *bounds.minTraceLengthMm * 1.05f &&
      areAllViasMandatoryLayerTransitions(*board)) {
    return format(
        "all vias on the board are mandatory layer transitions between SMD pins that cannot be eliminated and trace "
        "length (%.2f mm) is within 5%% of theoretical minimum (%.2f mm)",
        static_cast<double>(*stats.traces.totalLengthMm), static_cast<double>(*bounds.minTraceLengthMm));
  }
  return std::nullopt;
}

bool BatchOptimizer::areAllViasMandatoryLayerTransitions(RoutingBoard& routingBoard) {
  std::vector<Via*> vias = routingBoard.getVias();
  if (vias.empty()) return false;
  int examinedViaCount = 0;
  for (Via* via : vias) {
    if (via->isUserFixed()) continue;
    examinedViaCount++;
    if (via->netCount() == 0) return false;
    int netNo = via->getNetNumber(0);
    board::model::items::ItemSet connected = via->getConnectedSet(netNo, true);
    std::vector<Pin*> smdPins;
    bool onlySmdPinsAndTraces = true;
    for (Item* item : connected) {
      if (auto* pin = dynamic_cast<Pin*>(item)) {
        if (pin->firstLayer() == pin->lastLayer()) {
          smdPins.push_back(pin);
        } else {
          onlySmdPinsAndTraces = false;
          break;
        }
      } else if (auto* v = dynamic_cast<Via*>(item)) {
        if (v != via) {
          onlySmdPinsAndTraces = false;
          break;
        }
      } else if (dynamic_cast<Trace*>(item) == nullptr) {
        onlySmdPinsAndTraces = false;
        break;
      }
    }
    if (!onlySmdPinsAndTraces || smdPins.size() < 2) return false;
    int firstLayer = smdPins[0]->firstLayer();
    bool crossesLayers = false;
    for (Pin* pin : smdPins) {
      if (pin->firstLayer() != firstLayer) {
        crossesLayers = true;
        break;
      }
    }
    if (!crossesLayers) return false;
  }
  return examinedViaCount > 0;
}

void BatchOptimizer::runBatchLoop() {
  if (job_.board) board = job_.board;
  if (thread) thread->resetStopAutoRouterRequest();
  job_.logDebug("Before optimization: Via count: " + std::to_string(board->getViaCount()) +
                ", trace length: " + std::to_string(javaRound(board->cumulativeTraceLength())));
  useIncreasedRipupCosts_ = true;
  BoardStatistics initialStats(*board);
  float initialRouterScore = initialStats.getRouterScore(job_.routerSettings.get());
  float initialOptimizerScore = initialStats.getOptimizerRank(job_.routerSettings.get());
  core::PhaseDetail& phase = job_.resultPhaseMetrics.optimizer;
  phase.before = core::PhaseSnapshot::fromBoardStatistics(std::make_shared<BoardStatistics>(initialStats),
                                                          job_.routerSettings.get(), "current");
  phase.before->score = phase.before->optimizerScore;
  int initialIncomplete = incompleteOf(initialStats);
  int initialViolations = violationsOf(initialStats);
  std::optional<std::string> bypassReason = evaluatePreFlightGuards(initialStats);
  if (bypassReason) {
    job_.logInfo("Skipping optimization stage: " + *bypassReason + ".");
    int64_t bypassStartNanos = nanoTime();
    float bypassCpuStart = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
    float bypassAllocStart = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
    if (slideSteps()) initialStats = BoardStatistics(*board);
    float bypassCpuEnd = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
    float bypassAllocEnd = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
    phase.durationSeconds = static_cast<float>((nanoTime() - bypassStartNanos) / 1e9);
    phase.cpuSeconds =
        (bypassCpuStart >= 0.0f && bypassCpuEnd >= bypassCpuStart) ? bypassCpuEnd - bypassCpuStart : 0.0f;
    phase.totalAllocatedGb =
        (bypassAllocStart >= 0.0f && bypassAllocEnd >= bypassAllocStart) ? (bypassAllocEnd - bypassAllocStart) / 1024.0f
                                                                         : 0.0f;
    phase.peakHeapMb = AutorouteRuntimeMetrics::currentHeapUsageMb();
    phase.after = core::PhaseSnapshot::fromBoardStatistics(std::make_shared<BoardStatistics>(initialStats),
                                                           job_.routerSettings.get(), "current");
    phase.after->score = phase.after->optimizerScore;
    phase.passesCompleted = 0;
    fireTaskStateChangedEvent(TaskStateChangedEvent{this, TaskState::FINISHED, 0, board->getHash()});
    return;
  }
  bestBoard_ = board->deepCopy();
  bestScore_ = initialOptimizerScore;
  bestIncompleteCount_ = initialIncomplete;
  bestClearanceViolationCount_ = initialViolations;
  job_.logInfo(format("Optimization stage started on board '%s'. Baseline router score: %.2f, optimizer score: %.2f, "
                      "incomplete connections: %d, clearance violations: %d.",
                      board->getHash().c_str(), static_cast<double>(initialRouterScore),
                      static_cast<double>(initialOptimizerScore), initialIncomplete, initialViolations));
  int64_t sessionStartMs = currentTimeMillis();
  const float cpuSecondsStart = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
  const float allocMbStart = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
  float peakHeapMb = AutorouteRuntimeMetrics::currentHeapUsageMb();
  workerCpuNanos_ = 0;
  workerAllocBytes_ = 0;
  if (settings->optimizer && settings->optimizer->timeoutString) {
    std::optional<int64_t> timeoutSeconds = parseTimespanString(settings->optimizer->timeoutString);
    if (timeoutSeconds) deadlineMs_ = sessionStartMs + *timeoutSeconds * 1000;
  }
  const settings::OptimizerPatienceInfo& patience = settings::optimizerPatienceInfo(patienceOf(*settings));
  float defaultThreshold = patience.defaultImprovementThreshold;
  float effectiveImprovementThreshold = defaultThreshold;
  if (settings->optimizer && settings->optimizer->optimizationImprovementThreshold) {
    float threshold = *settings->optimizer->optimizationImprovementThreshold;
    if (std::isnan(threshold) || std::isinf(threshold) || threshold < 0.0f) {
      job_.logWarning(format("Invalid optimizer improvement threshold: %.4f. Resetting to default %.2f%%.",
                             static_cast<double>(threshold), static_cast<double>(defaultThreshold)));
      effectiveImprovementThreshold = defaultThreshold;
    } else if (threshold > 0.0f && threshold < 0.1f) {
      float scaled = threshold * 100.0f;
      job_.logInfo(format("Optimizer improvement threshold appears to be specified as a fraction (%.4f). "
                          "Auto-scaling to percentage (%.2f%%).",
                          static_cast<double>(threshold), static_cast<double>(scaled)));
      effectiveImprovementThreshold = scaled;
    } else {
      effectiveImprovementThreshold = threshold;
    }
  }
  fireTaskStateChangedEvent(TaskStateChangedEvent{this, TaskState::STARTED, 0, board->getHash()});
  double scoreImprovement = -1;
  int currentPass = 0;
  int passesWithoutGainInARow = 0;
  const std::optional<int> maxPasses = settings->optimizer ? settings->optimizer->maxPasses : std::nullopt;
  const std::optional<int> maxItems = settings->optimizer ? settings->optimizer->maxItems : std::nullopt;
  while ((!maxPasses || *maxPasses <= 0 || currentPass < *maxPasses) &&
         (!maxItems || totalItemsOptimized_ < *maxItems) && !thread->isStopRequested()) {
    if (deadlineMs_ && currentTimeMillis() >= *deadlineMs_) {
      isTimedOut_ = true;
      job_.logInfo("Optimizer stage timed out before starting pass #" + std::to_string(currentPass + 1));
      break;
    }
    ++currentPass;
    float scoreBeforePass = BoardStatistics(*board).getOptimizerRank(job_.routerSettings.get());
    std::string currentBoardHash = board->getHash();
    fireTaskStateChangedEvent(TaskStateChangedEvent{this, TaskState::RUNNING, currentPass, currentBoardHash});
    bool withPreferredDirections = currentPass % 2 != 0;  // to create more variations
    optRoutePass(currentPass, withPreferredDirections);
    peakHeapMb = std::max(peakHeapMb, AutorouteRuntimeMetrics::currentHeapUsageMb());
    if (isTimedOut_) break;
    BoardStatistics passStats(*board);
    float scoreAfterPass = passStats.getOptimizerRank(job_.routerSettings.get());
    std::optional<std::string> rejectionReason = optimizerCandidateRejectionReason(
        bestIncompleteCount_, bestClearanceViolationCount_, bestScore_, passStats, scoreAfterPass);
    if (!rejectionReason) {
      bestScore_ = scoreAfterPass;
      bestIncompleteCount_ = incompleteOf(passStats);
      bestClearanceViolationCount_ = violationsOf(passStats);
      bestBoard_ = board->deepCopy();
    } else {
      job_.logInfo(format("Optimizer pass #%d candidate rejected: %s. Restoring incumbent (optimizer score %.2f, "
                          "incomplete connections: %d, clearance violations: %d).",
                          currentPass, rejectionReason->c_str(), static_cast<double>(bestScore_), bestIncompleteCount_,
                          bestClearanceViolationCount_));
      restoreIncumbentBoard();
    }
    float effectiveScoreAfterPass = !rejectionReason ? scoreAfterPass : bestScore_;
    bool effectiveConnectionsOpen = !rejectionReason ? incompleteOf(passStats) > 0 : bestIncompleteCount_ > 0;
    StopRuleView stopRuleView = stopRuleScores(scoreBeforePass, effectiveScoreAfterPass, effectiveConnectionsOpen);
    double passImprovementPercent = scoreImprovementPercent(scoreBeforePass, scoreAfterPass);
    const char* passOutcome =
        scoreAfterPass > scoreBeforePass ? "IMPROVED" : (scoreAfterPass < scoreBeforePass ? "REGRESSED" : "UNCHANGED");
    std::string passImprovementPercentStr =
        format("%.4f%%", passImprovementPercent) + (scoreBeforePass > 0 ? "" : " of the excess");
    job_.logInfo(format("Optimizer pass #%d: optimizer score %.2f -> %.2f (%s, %s), router score: %.2f, incomplete "
                        "connections: %d, clearance violations: %d.",
                        currentPass, static_cast<double>(scoreBeforePass), static_cast<double>(scoreAfterPass),
                        passOutcome, passImprovementPercentStr.c_str(),
                        static_cast<double>(passStats.getRouterScore(job_.routerSettings.get())),
                        incompleteOf(passStats), violationsOf(passStats)));
    bool passHadGain = hasPassGain(rejectionReason, scoreBeforePass, scoreAfterPass);
    if (useIncreasedRipupCosts_ && !passHadGain) {
      ++passesWithoutGainInARow;
      useIncreasedRipupCosts_ = increasedRipupCostsAfterPassWithoutGain(job_.routerSettings->optimizer);
      if (shouldStopAfterConsecutivePassesWithoutGain(job_.routerSettings->optimizer, passesWithoutGainInARow)) {
        job_.logInfo(format("Stopping optimizer after %d consecutive passes without gain with increased ripup costs.",
                            passesWithoutGainInARow));
        break;
      }
      scoreImprovement = -1;
    } else {
      passesWithoutGainInARow = 0;
      scoreImprovement = stopRuleView.percent;
    }
    if (scoreImprovement != -1 && effectiveImprovementThreshold > 0.0f &&
        scoreImprovement < effectiveImprovementThreshold) {
      job_.logInfo(format("Stopping optimizer because the improvement in this pass (%.4f%%) is below the threshold "
                          "(%.2f%%).",
                          scoreImprovement, static_cast<double>(effectiveImprovementThreshold)));
      break;
    }
  }
  currentPosition_.reset();
  BoardStatistics endStats(*board);
  float finalBoardScore = endStats.getOptimizerRank(job_.routerSettings.get());
  int finalIncomplete = incompleteOf(endStats);
  int finalViolations = violationsOf(endStats);
  bool regressed = finalBoardRegressed(bestScore_, bestIncompleteCount_, bestClearanceViolationCount_, finalBoardScore,
                                       finalIncomplete, finalViolations);
  if (regressed && bestBoard_) {
    job_.logInfo(format("Restoring best board achieved (score %.2f vs final %.2f, incomplete connections %d vs %d, "
                        "clearance violations %d vs %d).",
                        static_cast<double>(bestScore_), static_cast<double>(finalBoardScore), bestIncompleteCount_,
                        finalIncomplete, bestClearanceViolationCount_, finalViolations));
    restoreIncumbentBoard();
  }
  bestBoard_.reset();
  nudgeVias();
  slideSteps();
  fireTaskStateChangedEvent(TaskStateChangedEvent{this, TaskState::FINISHED, currentPass, board->getHash()});
  double sessionDurationSeconds = (currentTimeMillis() - sessionStartMs) / 1000.0;
  float cpuSecondsEnd = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
  float allocMbEnd = AutorouteRuntimeMetrics::currentThreadAllocatedMb();
  bool cpuSupported = cpuSecondsStart >= 0.0f && cpuSecondsEnd >= cpuSecondsStart;
  bool allocSupported = allocMbStart >= 0.0f && allocMbEnd >= allocMbStart;
  float cpuSecondsMain = cpuSupported ? cpuSecondsEnd - cpuSecondsStart : 0.0f;
  float allocMbMain = allocSupported ? allocMbEnd - allocMbStart : 0.0f;
  // The candidates run on this thread (Java: worker threads), so the main thread CPU time already
  // contains them; adding workerCpuNanos_ as Java does would count them twice.
  float cpuSecondsUsed = cpuSupported ? cpuSecondsMain : static_cast<float>(workerCpuNanos_) / 1000000000.0f;
  float allocMbUsed = allocMbMain + (static_cast<float>(workerAllocBytes_) / (1024.0f * 1024.0f));
  peakHeapMb = std::max(peakHeapMb, AutorouteRuntimeMetrics::currentHeapUsageMb());
  phase.durationSeconds = static_cast<float>(sessionDurationSeconds);
  phase.cpuSeconds = cpuSecondsUsed;
  phase.totalAllocatedGb = allocMbUsed / 1024.0f;
  phase.peakHeapMb = peakHeapMb;
  auto finalStats = std::make_shared<BoardStatistics>(*board);
  float finalRouterScore = finalStats->getRouterScore(job_.routerSettings.get());
  float finalOptimizerScore = finalStats->getOptimizerScore(job_.routerSettings.get());
  phase.after = core::PhaseSnapshot::fromBoardStatistics(finalStats, job_.routerSettings.get(), "current");
  phase.after->score = phase.after->optimizerScore;
  phase.passesCompleted = currentPass;
  std::string completionStatus =
      isTimedOut_ ? "completed with timeout:" : (thread->isStopRequested() ? "interrupted:" : "completed:");
  std::string cpuSummary = AutorouteRuntimeMetrics::formatOptionalMetric(
      (!cpuSupported && workerCpuNanos_ == 0) ? -1.0f : cpuSecondsUsed, "%.2f");
  std::string allocSummary = AutorouteRuntimeMetrics::formatOptionalMetric(
      (!allocSupported && workerAllocBytes_ == 0) ? -1.0f : allocMbUsed / 1024.0f, "%.2f");
  job_.logInfo(format("Optimization stage %s. Baseline router score: %.2f, baseline optimizer score: %.2f, final router "
                      "score: %.2f, final optimizer score: %.2f, completed in %.2f seconds, using %s total CPU "
                      "seconds, %s GB total allocated, and %.1f MB peak heap usage.",
                      completionStatus.c_str(), static_cast<double>(initialRouterScore),
                      static_cast<double>(initialOptimizerScore), static_cast<double>(finalRouterScore),
                      static_cast<double>(finalOptimizerScore), sessionDurationSeconds, cpuSummary.c_str(),
                      allocSummary.c_str(), static_cast<double>(peakHeapMb)));
}

bool BatchOptimizer::viaNudgeEnabled(const std::optional<settings::OptimizerSettings>& optimizerSettings) {
  return optimizerSettings && optimizerSettings->viaNudgeEnabled == std::optional<bool>(true);
}

void BatchOptimizer::nudgeVias() {
  if (!viaNudgeEnabled(job_.routerSettings->optimizer) || isTimedOut_ || thread->isStopRequested()) return;
  job_.logWarning("Via nudge is not available in this build (ViaNudger is not ported); skipping it.");
}

bool BatchOptimizer::stepSlideEnabled(const std::optional<settings::OptimizerSettings>& optimizerSettings) {
  return !optimizerSettings || optimizerSettings->stepSlideEnabled != std::optional<bool>(false);
}

bool BatchOptimizer::slideSteps() {
  if (!stepSlideEnabled(job_.routerSettings->optimizer) || isTimedOut_ || thread->isStopRequested()) return false;
  int64_t startNanos = nanoTime();
  float cpuStart = AutorouteRuntimeMetrics::currentThreadCpuSeconds();
  board::optimize::StepSlider::Result result = board::optimize::StepSlider::run(
      *board, job_.routerSettings->tracePullTightAccuracy.value_or(500), thread.get());
  double toMm = board->communication->getResolution(board::model::structure::Unit::MM);
  job_.logInfo(format("Step slide: %d of %d tried moves kept in %d passes, trace length %.2f -> %.2f mm, bends %d -> "
                      "%d, vias %d -> %d, incomplete connections %d -> %d, clearance violations %d -> %d, in %.2f "
                      "seconds using %.2f CPU seconds.",
                      result.acceptedMoves, result.triedMoves, result.passes, result.lengthBefore / toMm,
                      result.lengthAfter / toMm, result.bendsBefore, result.bendsAfter, result.viasBefore,
                      result.viasAfter, result.incompleteBefore, result.incompleteAfter, result.violationsBefore,
                      result.violationsAfter, (nanoTime() - startNanos) / 1e9,
                      static_cast<double>(AutorouteRuntimeMetrics::currentThreadCpuSeconds() - cpuStart)));
  if (result.acceptedMoves == 0) return false;
  BoardStatistics stats(*board);
  fireBoardUpdatedEvent(&stats, core::RouterCounters{}, board.get());
  return true;
}

void BatchOptimizer::restoreIncumbentBoard() {
  board = bestBoard_->deepCopy();
  job_.board = board;
  BoardStatistics stats(*board);
  fireBoardUpdatedEvent(&stats, core::RouterCounters{}, board.get());
}

std::optional<std::string> BatchOptimizer::optimizerCandidateRejectionReason(
    int incumbentIncompleteCount, int incumbentClearanceViolationCount, float incumbentOptimizerScore,
    const BoardStatistics& candidate, float candidateOptimizerScore) {
  if (incompleteOf(candidate) > incumbentIncompleteCount) return std::string("CONNECTIVITY_REGRESSION");
  if (violationsOf(candidate) > incumbentClearanceViolationCount) return std::string("DRC_COUNT_REGRESSION");
  if (!(candidateOptimizerScore > incumbentOptimizerScore)) return std::string("OPTIMIZER_SCORE_NOT_IMPROVED");
  return std::nullopt;
}

double BatchOptimizer::scoreImprovementPercent(float before, float after) {
  double fraction = before > 0 ? static_cast<double>(after - before) / before
                               : static_cast<double>(after - before) / (1000.0 - before);
  return fraction * 100.0;
}

BatchOptimizer::StopRuleView BatchOptimizer::stopRuleScores(float before, float after, bool connectionsOpen) {
  if (connectionsOpen && before <= 0) return StopRuleView{0.0f, std::max(0.0f, after), 0.0};
  return StopRuleView{before, after, scoreImprovementPercent(before, after)};
}

bool BatchOptimizer::finalBoardRegressed(float bestScore, int bestIncomplete, int bestViolations, float finalScore,
                                         int finalIncomplete, int finalViolations) {
  return finalScore < bestScore || finalIncomplete > bestIncomplete || finalViolations > bestViolations;
}

std::vector<int> BatchOptimizer::prepareCandidateItems() {
  std::vector<int> itemIds;
  minItemCoor_ = FloatPoint(INT32_MIN, INT32_MIN);
  minItemLayer_ = -1;
  for (Item* item = nextSortedRouteItem(); item != nullptr; item = nextSortedRouteItem()) {
    itemIds.push_back(item->getId());
  }
  resultMap_.clear();
  return itemIds;
}

float BatchOptimizer::optRoutePass(int passNo, bool withPreferredDirections) {
  BoardStatistics boardStatisticsBefore(*board);
  core::RouterCounters routerCounters;
  routerCounters.passCount = passNo;
  fireBoardUpdatedEvent(&boardStatisticsBefore, routerCounters, board.get());
  minCumulativeTraceLength_ = boardStatisticsBefore.traces.totalWeightedLength.value_or(0.0f);
  std::vector<int> candidateItemIds = prepareCandidateItems();
  if (settings->optimizer && settings->optimizer->maxItems && *settings->optimizer->maxItems > 0) {
    int remaining = *settings->optimizer->maxItems - totalItemsOptimized_;
    if (remaining <= 0) {
      job_.logInfo("Max items limit reached (" + std::to_string(*settings->optimizer->maxItems) +
                   "). Stopping optimizer.");
      return 0.0f;
    }
    if (static_cast<int>(candidateItemIds.size()) > remaining) candidateItemIds.resize(static_cast<size_t>(remaining));
  }
  if (candidateItemIds.empty()) return 0.0f;
  int threadPoolSize = std::max(1, settings->getOptimizerMaxThreads());
  std::string optimizationPassId = "BatchOptRoute.opt_route_pass #" + std::to_string(passNo) + " with " +
                                   std::to_string(candidateItemIds.size()) + " items, " +
                                   std::to_string(boardStatisticsBefore.items.viaCount.value_or(0)) + " vias and " +
                                   groupedTwoDecimals(boardStatisticsBefore.traces.totalLength.value_or(0.0f)) +
                                   " trace length running on " + std::to_string(threadPoolSize) + " thread(s).";
  FRLogger::traceEntry(optimizationPassId);
  std::optional<CandidateResult> winningCandidate;
  bool stoppedOrTimedOut = false;
  int consecutiveFailures = 0;
  const settings::OptimizerPatienceInfo& patience = settings::optimizerPatienceInfo(patienceOf(*settings));
  int maxConsecutiveFailures =
      passNo == 1 ? (settings->optimizer && settings->optimizer->maxConsecutiveFailuresPass1
                         ? *settings->optimizer->maxConsecutiveFailuresPass1
                         : patience.defaultMaxConsecutiveFailuresPass1)
                  : (settings->optimizer && settings->optimizer->maxConsecutiveFailures
                         ? *settings->optimizer->maxConsecutiveFailures
                         : patience.defaultMaxConsecutiveFailures);
  BoardStatistics::OptimizerMetrics baselineMetrics = BoardStatistics::OptimizerMetrics::of(*board);
  std::shared_ptr<RoutingBoard> passBoard = board;
  for (int itemId : candidateItemIds) {
    if (deadlineMs_ && currentTimeMillis() >= *deadlineMs_) {
      job_.logInfo("Optimizer stage timed out.");
      isTimedOut_ = true;
      stoppedOrTimedOut = true;
      break;
    }
    if (thread && thread->isStopRequested()) {
      stoppedOrTimedOut = true;
      break;
    }
    std::optional<CandidateResult> candidate;
    try {
      candidate = runCandidate(passBoard, itemId, withPreferredDirections, deadlineMs_, &baselineMetrics, false);
    } catch (const std::exception& e) {
      // Java: ExecutionException of the task; logged and the pass goes on (not counted).
      job_.logError("Error in candidate optimization task", &e);
      continue;
    }
    const CandidateResult& res = *candidate;
    totalItemsOptimized_++;
    workerCpuNanos_ += res.cpuUsedNanos;
    workerAllocBytes_ += res.allocUsedBytes;
    resultMap_.insert_or_assign(res.result.itemId(), res.result);
    if (res.itemPosition) currentPosition_ = res.itemPosition;
    if (res.result.improved()) {
      consecutiveFailures = 0;
      if (!winningCandidate || res.result.improvedOver(winningCandidate->result)) winningCandidate = res;
    } else {
      consecutiveFailures++;
      if (maxConsecutiveFailures > 0 && consecutiveFailures >= maxConsecutiveFailures) {
        job_.logInfo(format("Stopping optimization pass #%d early after %d consecutive items could not be improved.",
                            passNo, consecutiveFailures));
        break;
      }
    }
  }
  float routeImproved = 0.0f;
  if (!stoppedOrTimedOut && winningCandidate && winningCandidate->result.improved()) {
    winningCandidate = replayWinner(*winningCandidate, withPreferredDirections, baselineMetrics);
  }
  if (!stoppedOrTimedOut && winningCandidate && winningCandidate->result.improved() && winningCandidate->board) {
    board = winningCandidate->board;
    job_.board = board;
    BoardStatistics boardStatisticsAfter(*board);
    minCumulativeTraceLength_ = boardStatisticsAfter.traces.totalWeightedLength.value_or(0.0f);
    fireBoardUpdatedEvent(&boardStatisticsAfter, routerCounters, board.get());
    routeImproved = winningCandidate->result.improvementPercentage();
  }
  double routeoptimizerPassDuration = FRLogger::traceExit(optimizationPassId);
  BoardStatistics boardStatisticsAfter(*board);
  fireBoardUpdatedEvent(&boardStatisticsAfter, routerCounters, board.get());
  job_.logInfo(format("Optimizer pass #%d on board '%s' was completed in %.2f seconds with the score of %s.", passNo,
                      board->getHash().c_str(), routeoptimizerPassDuration,
                      FRLogger::formatScore(boardStatisticsAfter.getOptimizerRank(job_.routerSettings.get()),
                                            incompleteOf(boardStatisticsAfter), violationsOf(boardStatisticsAfter))
                          .c_str()));
  return routeImproved;
}

ItemRouteResult BatchOptimizer::optRouteItemOnBoard(core::RoutingJob& job,
                                                    const std::shared_ptr<RoutingBoard>& routingBoard, Item& item,
                                                    double baselineTraceLength, bool withPreferredDirections,
                                                    bool useIncreasedRipupCosts, core::StoppableThread* thread,
                                                    std::optional<int64_t> deadlineMs,
                                                    const BoardStatistics::OptimizerMetrics* baselineMetrics) {
  BoardStatistics::OptimizerMetrics metricsBefore =
      baselineMetrics != nullptr ? *baselineMetrics : BoardStatistics::OptimizerMetrics::of(*routingBoard);
  double baseline = baselineTraceLength > 0 ? baselineTraceLength : metricsBefore.totalWeightedLength;
  if (item.hasIgnoredNets()) return ItemRouteResult(item.getId());
  int incompleteBefore = calculateIncompleteCount(*routingBoard);
  const std::set<int> leftUnrouted = netsLeftUnrouted(*routingBoard, item);
  board::model::items::ItemSet rippedItems;
  rippedItems.insert(&item);
  if (auto* currentTrace = dynamic_cast<Trace*>(&item)) {
    board::model::items::ItemSet currentContactList = currentTrace->getStartContacts();
    for (int i = 0; i < 2; i++) {
      if (containsOnlyUnfixedTraces(currentContactList)) {
        rippedItems.insert(currentContactList.begin(), currentContactList.end());
      }
      currentContactList = currentTrace->getEndContacts();
    }
  }
  board::model::items::ItemSet rippedConnections;
  for (Item* currentItem : rippedItems) {
    board::model::items::ItemSet connection = currentItem->getConnectionItems(Item::StopConnectionOption::NONE);
    rippedConnections.insert(connection.begin(), connection.end());
  }
  for (Item* currentItem : rippedConnections) {
    if (currentItem->isUserFixed() || currentItem->hasIgnoredNets()) return ItemRouteResult(item.getId());
  }
  std::vector<int> itemNets;
  for (int i = 0; i < item.netCount(); i++) itemNets.push_back(item.getNetNumber(i));
  const int itemId = item.getId();
  routingBoard->removeItems(rippedConnections);
  for (int net : itemNets) routingBoard->combineTraces(net);
  int ripupCosts = job.routerSettings->getStartRipupCosts();
  const auto& optimizer = job.routerSettings->optimizer;
  if (useIncreasedRipupCosts && optimizer) ripupCosts *= optimizer->additionalRipupCostFactorAtStart.value_or(1);
  if (dynamic_cast<Trace*>(&item) != nullptr && optimizer) {
    ripupCosts = static_cast<int>(
        javaRound(static_cast<double>(optimizer->traceRipupCostFactor.value_or(1.0f)) * static_cast<double>(ripupCosts)));
  }
  int maxAutoroutePasses = optimizer ? optimizer->maxAutoroutePasses.value_or(1) : 1;
  BatchAutorouter::autoroutePassesForOptimizingItem(job, maxAutoroutePasses, ripupCosts,
                                                    job.routerSettings->tracePullTightAccuracy.value_or(500),
                                                    withPreferredDirections, routingBoard, job.routerSettings,
                                                    leftUnrouted);
  BoardStatistics::OptimizerMetrics metricsAfter = BoardStatistics::OptimizerMetrics::of(*routingBoard);
  int incompleteAfter = calculateIncompleteCount(*routingBoard);
  ItemRouteResult result(itemId, metricsBefore.viaCount, metricsAfter.viaCount, baseline,
                         metricsAfter.totalWeightedLength, incompleteBefore, incompleteAfter);
  bool routeImproved = (thread == nullptr || !thread->isStopRequested()) &&
                       (!deadlineMs || currentTimeMillis() < *deadlineMs) && result.improved();
  result.updateImproved(routeImproved);
  return result;
}

std::set<int> BatchOptimizer::netsLeftUnrouted(RoutingBoard& routingBoard, Item& item) {
  std::set<int> result = routingBoard.routingLedger().incompleteNetNumbers();
  for (int i = 0; i < item.netCount(); i++) result.erase(item.getNetNumber(i));
  return result;
}

std::optional<FloatPoint> BatchOptimizer::getItemPosition(Item& item) {
  if (auto* via = dynamic_cast<Via*>(&item)) return via->getCenter()->toFloat();
  if (auto* trace = dynamic_cast<Trace*>(&item)) return trace->firstCorner()->toFloat();
  return std::nullopt;
}

BatchOptimizer::CandidateResult BatchOptimizer::unimprovedCandidate(int itemId) {
  return CandidateResult{ItemRouteResult(itemId), nullptr, std::nullopt, 0, 0};
}

BatchOptimizer::CandidateResult BatchOptimizer::runCandidate(const std::shared_ptr<RoutingBoard>& baselineBoard,
                                                             int itemId, bool withPreferredDirections,
                                                             std::optional<int64_t> deadlineMs,
                                                             const BoardStatistics::OptimizerMetrics* baselineMetrics,
                                                             bool keepBoard) {
  // Java OptimizeCandidateTask.call with a WorkerBoardState: a fresh deep copy of the baseline
  // board per candidate (the state is discarded after every candidate that is not kept).
  if ((thread && thread->isStopRequested()) || (deadlineMs && currentTimeMillis() >= *deadlineMs)) {
    return unimprovedCandidate(itemId);
  }
  int64_t cpuStart = AutorouteRuntimeMetrics::currentThreadCpuNanos();
  std::shared_ptr<RoutingBoard> workerBoard = baselineBoard->deepCopy();
  workerBoard->generateSnapshot();
  Item* item = workerBoard->getItem(itemId);
  if (item == nullptr) return unimprovedCandidate(itemId);
  std::optional<FloatPoint> position = getItemPosition(*item);
  core::RoutingJob candidateJob;
  candidateJob.name = job_.name;
  candidateJob.shortName = job_.shortName;
  candidateJob.routerSettings = std::make_shared<settings::RouterSettings>(job_.routerSettings->clone());
  candidateJob.thread = thread;
  candidateJob.board = workerBoard;
  candidateJob.timeoutAt = job_.timeoutAt;
  candidateJob.kicadNarrowestTraceWidthUm = job_.kicadNarrowestTraceWidthUm;
  double baselineTraceLength = minCumulativeTraceLength_;
  ItemRouteResult result =
      optRouteItemOnBoard(candidateJob, workerBoard, *item, baselineTraceLength, withPreferredDirections,
                          useIncreasedRipupCosts_, thread.get(), deadlineMs, baselineMetrics);
  int64_t cpuUsed = 0;
  if (cpuStart >= 0) {
    int64_t cpuEnd = AutorouteRuntimeMetrics::currentThreadCpuNanos();
    if (cpuEnd >= cpuStart) cpuUsed = cpuEnd - cpuStart;
  }
  bool improved = result.improved() && keepBoard;
  if (improved) {
    if (!workerBoard->popSnapshot()) FRLogger::warn("BatchOptimizer: failed to restore the worker-board snapshot");
    workerBoard->clearTransientAutorouteState();
    return CandidateResult{result, workerBoard, position, cpuUsed, 0};
  }
  return CandidateResult{result, nullptr, position, cpuUsed, 0};
}

std::optional<BatchOptimizer::CandidateResult> BatchOptimizer::replayWinner(
    const CandidateResult& winner, bool withPreferredDirections,
    const BoardStatistics::OptimizerMetrics& baselineMetrics) {
  CandidateResult replay =
      runCandidate(board, winner.result.itemId(), withPreferredDirections, std::nullopt, &baselineMetrics, true);
  if (!replay.board || replay.result.compareTo(winner.result) != 0 ||
      replay.result.improvementPercentage() != winner.result.improvementPercentage()) {
    job_.logWarning("Optimizer: replaying the winning candidate (item " + std::to_string(winner.result.itemId()) +
                    ") did not give the same result; the pass keeps the current board.");
    return std::nullopt;
  }
  return replay;
}

int BatchOptimizer::calculateIncompleteCount(RoutingBoard& board) { return board.routingLedger().incompleteCount(); }

Item* BatchOptimizer::nextSortedRouteItem() {
  // Java ReadSortedRouteItems.next(): the via, then the trace, with the smallest position after
  // the previous one (x, then y, then layer).
  Item* result = nullptr;
  FloatPoint currentMinCoor(INT32_MAX, INT32_MAX);
  int currentMinLayer = INT32_MAX;
  auto it = board->itemList.startReadObject();
  for (;;) {
    auto storable = board->itemList.readObject(it);
    if (!storable) break;
    auto* currentVia = dynamic_cast<Via*>(storable.get());
    if (currentVia == nullptr || currentVia->isUserFixed() || currentVia->hasIgnoredNets()) continue;
    FloatPoint c = currentVia->getCenter()->toFloat();
    int layer = currentVia->firstLayer();
    if (c.x > minItemCoor_.x || (c.x == minItemCoor_.x && (c.y > minItemCoor_.y || (c.y == minItemCoor_.y && layer > minItemLayer_)))) {
      if (c.x < currentMinCoor.x ||
          (c.x == currentMinCoor.x && (c.y < currentMinCoor.y || (c.y == currentMinCoor.y && layer < currentMinLayer)))) {
        currentMinCoor = c;
        currentMinLayer = layer;
        result = currentVia;
      }
    }
  }
  it = board->itemList.startReadObject();
  for (;;) {
    auto storable = board->itemList.readObject(it);
    if (!storable) break;
    auto* currentTrace = dynamic_cast<Trace*>(storable.get());
    if (currentTrace == nullptr || currentTrace->isShoveFixed() || currentTrace->hasIgnoredNets()) continue;
    FloatPoint firstCorner = currentTrace->firstCorner()->toFloat();
    FloatPoint lastCorner = currentTrace->lastCorner()->toFloat();
    FloatPoint compareCorner =
        (firstCorner.x < lastCorner.x || (firstCorner.x == lastCorner.x && firstCorner.y < lastCorner.y)) ? lastCorner
                                                                                                         : firstCorner;
    int layer = currentTrace->getLayer();
    if (compareCorner.x > minItemCoor_.x ||
        (compareCorner.x == minItemCoor_.x &&
         (compareCorner.y > minItemCoor_.y || (compareCorner.y == minItemCoor_.y && layer > minItemLayer_)))) {
      if (compareCorner.x < currentMinCoor.x ||
          (compareCorner.x == currentMinCoor.x &&
           (compareCorner.y < currentMinCoor.y || (compareCorner.y == currentMinCoor.y && layer < currentMinLayer)))) {
        bool isConnectedToVia = false;
        for (Item* currentContact : currentTrace->getNormalContacts()) {
          if (dynamic_cast<Via*>(currentContact) != nullptr && !currentContact->isUserFixed()) {
            isConnectedToVia = true;
            break;
          }
        }
        if (!isConnectedToVia) {
          currentMinCoor = compareCorner;
          currentMinLayer = layer;
          result = currentTrace;
        }
      }
    }
  }
  minItemCoor_ = currentMinCoor;
  minItemLayer_ = currentMinLayer;
  return result;
}

bool BatchOptimizer::increasedRipupCostsAfterPassWithoutGain(const std::optional<settings::OptimizerSettings>& s) {
  return s && s->keepIncreasedRipupCosts == std::optional<bool>(true);
}

bool BatchOptimizer::continueAfterPassWithoutGain(const std::optional<settings::OptimizerSettings>& s,
                                                  int passesWithoutGainInARow) {
  return !increasedRipupCostsAfterPassWithoutGain(s) || passesWithoutGainInARow < 2;
}

bool BatchOptimizer::hasPassGain(const std::optional<std::string>& rejectionReason, float scoreBeforePass,
                                 float scoreAfterPass) {
  return !rejectionReason && scoreAfterPass > scoreBeforePass;
}

bool BatchOptimizer::shouldStopAfterConsecutivePassesWithoutGain(const std::optional<settings::OptimizerSettings>& s,
                                                                 int passesWithoutGainInARow) {
  return !continueAfterPassWithoutGain(s, passesWithoutGainInARow);
}

}  // namespace pipeline
}  // namespace freerouting::autoroute
