#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/pipeline/RoutingFallback.hpp"

#include "freerouting/autoroute/DesignBlocks.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/drc/ClearanceBaseline.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

namespace freerouting::autoroute::pipeline {

using board::facade::BasicBoard;
using board::facade::RoutingBoard;
using settings::RouterSettings;

namespace {

std::string trim(const std::string& s) {
  size_t b = 0, e = s.size();
  while (b < e && static_cast<unsigned char>(s[b]) <= ' ') b++;
  while (e > b && static_cast<unsigned char>(s[e - 1]) <= ' ') e--;
  return s.substr(b, e - b);
}

bool equalsIgnoreCase(const std::string& a, const std::string& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); i++) {
    if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
  }
  return true;
}

bool isBlank(const std::string& s) { return trim(s).empty(); }

std::vector<std::string> splitComma(const std::string& s) {
  std::vector<std::string> parts;
  std::string cur;
  for (char c : s) {
    if (c == ',') {
      parts.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  parts.push_back(cur);
  return parts;
}

settings::FanoutSettings& fanoutOf(RouterSettings& s) {
  if (!s.fanout) s.fanout.emplace();
  return *s.fanout;
}

settings::AutorouterSettings& autorouterOf(RouterSettings& s) {
  if (!s.autorouter) s.autorouter.emplace();
  return *s.autorouter;
}

std::vector<drc::ClearanceViolation> violationsOf(RoutingBoard& board) {
  return drc::DesignRulesChecker(board).getAllClearanceViolations();
}

std::shared_ptr<drc::ClearanceBaseline> exemptionBaseline(const std::shared_ptr<drc::ClearanceBaseline>& incumbent,
                                                          const std::shared_ptr<drc::ClearanceBaseline>& boardBaseline) {
  return incumbent ? incumbent : boardBaseline;
}

int newOrChangedCount(int violationCount, const std::shared_ptr<drc::ClearanceBaseline>& baseline,
                      RoutingBoard& board) {
  if (violationCount == 0) return 0;
  if (!baseline) return violationCount;
  return baseline->countNewOrChanged(violationsOf(board));
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// RoutingFallback

const std::vector<RoutingFallback::Strategy>& RoutingFallback::known() {
  static const std::vector<Strategy> KNOWN = {
      {"no-neck", false, [](RouterSettings& s) { s.setNeckWidthUm(0); }, false, false},
      {"continue-auto-neck", false, [](RouterSettings& s) { s.setNeckWidthUm(150); }, false, false},
      {"continue-fine-neck", false, [](RouterSettings& s) { s.setNeckWidthUm(std::min(s.getNeckWidthUm(), 100.0)); },
       true, false},
      {"fanout-retry", true, [](RouterSettings& s) { fanoutOf(s).retryWithoutEscapeWindow = true; }, false, true},
      {"short-escape", true, [](RouterSettings& s) { fanoutOf(s).minEscapeLengthMm = 0.0; }, false, true},
      {"open-escape", true,
       [](RouterSettings& s) {
         fanoutOf(s).minEscapeLengthMm = 0.0;
         fanoutOf(s).maxEscapeLengthMm = 1000.0;
         autorouterOf(s).smdNetViaCostFactor = 1.0;
       },
       false, false},
      {"direct-first", true, [](RouterSettings& s) { fanoutOf(s).strategy = std::string("direct_first"); }, false,
       false},
      {"no-fanout", true, [](RouterSettings& s) { s.setFanoutEnabled(false); }, false, false},
      {"continue", false, [](RouterSettings&) {}, false, false},
      {"continue-no-neck", false, [](RouterSettings& s) { s.setNeckWidthUm(0); }, false, false},
  };
  return KNOWN;
}

std::vector<const RoutingFallback::Strategy*> RoutingFallback::applicable(
    const std::vector<const Strategy*>& strategies, const RouterSettings& settings, bool fanoutRuns) {
  bool necking = settings.getNeckWidthUm() > 0;
  std::vector<const Strategy*> result;
  for (const Strategy* strategy : strategies) {
    if (strategy->needsFanout && !fanoutRuns) continue;
    if (strategy->name == "no-neck" && !necking) continue;
    if (strategy->name == "continue-fine-neck" && settings.getNeckWidthUm() <= 100) continue;
    if (strategy->name == "continue-no-neck" && !necking) continue;
    if (strategy->name == "continue-auto-neck" && (necking || !settings.getAutomaticNeckdown())) continue;
    result.push_back(strategy);
  }
  return result;
}

std::vector<const RoutingFallback::Strategy*> RoutingFallback::parse(
    const RouterSettings& settings, const std::function<void(const std::string&)>& unknown) {
  std::vector<const Strategy*> result;
  std::optional<std::string> spec;
  if (settings.autorouter) spec = settings.autorouter->fallbackStrategies;
  if (!spec || isBlank(*spec)) return result;
  for (const std::string& raw : splitComma(*spec)) {
    std::string name = trim(raw);
    if (name.empty()) continue;
    if (equalsIgnoreCase(name, "none")) return {};
    const Strategy* k = find(name);
    if (k == nullptr) {
      if (unknown) unknown(name);
    } else if (std::find(result.begin(), result.end(), k) == result.end()) {
      result.push_back(k);
    }
  }
  return result;
}

const RoutingFallback::Strategy* RoutingFallback::find(const std::string& name) {
  for (const Strategy& strategy : known()) {
    if (equalsIgnoreCase(strategy.name, name)) return &strategy;
  }
  return nullptr;
}

bool RoutingFallback::isRetryable(std::optional<StopReason> reason) {
  return reason == StopReason::STAGNATION || reason == StopReason::NO_IMPROVEMENT ||
         reason == StopReason::COMPLETED;
}

std::string RoutingFallback::describe(std::optional<StopReason> reason) {
  if (!reason) return "an unknown stop";
  switch (*reason) {
    case StopReason::COMPLETED: return "completed";
    case StopReason::MAX_PASSES: return "pass limit";
    case StopReason::STAGNATION: return "stagnation";
    case StopReason::NO_IMPROVEMENT: return "no improvement";
    case StopReason::TIMED_OUT: return "timeout";
    case StopReason::CANCELLED: return "cancelled";
    case StopReason::REPEATED: return "a repeat of an earlier pass loop";
  }
  return "an unknown stop";
}

RoutingFallback::Outcome RoutingFallback::Outcome::of(const std::string& strategy, RoutingBoard& board,
                                                      const RouterSettings* scoring,
                                                      const std::shared_ptr<drc::ClearanceBaseline>& incumbent) {
  core::scoring::BoardStatistics statistics(board);
  int incomplete = statistics.connections.incompleteCount.value_or(0);
  int blocked = 0;
  if (incomplete > 0) {
    blocked = static_cast<int>(DesignBlocks::blockedAirlines(drc::DesignRulesChecker(board).getAllAirlines()).size());
    statistics.connections.designBlockedCount = blocked > 0 ? std::optional<int>(blocked) : std::nullopt;
  }
  int violationCount = statistics.clearanceViolations.totalCount.value_or(0);
  int changed = newOrChangedCount(violationCount, exemptionBaseline(incumbent, board.clearanceBaseline), board);
  statistics.clearanceViolations.newOrChangedCount = changed;
  return Outcome{strategy, incomplete, changed, violationCount, statistics.getRouterScore(scoring), blocked};
}

bool RoutingFallback::Outcome::canReplace(const Outcome& candidate, const Outcome& incumbent,
                                          int changedSinceIncumbent) {
  return changedSinceIncumbent == 0 && candidate.newOrChanged <= incumbent.newOrChanged &&
         compare(candidate, incumbent) < 0;
}

int RoutingFallback::Outcome::compare(const Outcome& a, const Outcome& b) {
  auto cmpInt = [](int x, int y) { return x < y ? -1 : (x == y ? 0 : 1); };
  int order = cmpInt(a.unrouted, b.unrouted);
  if (order == 0) order = cmpInt(a.newOrChanged, b.newOrChanged);
  if (order == 0) order = cmpInt(a.violations, b.violations);
  if (order == 0) order = javaDoubleCompare(b.score, a.score);  // Float.compare on the same values
  return order;
}

std::string RoutingFallback::Outcome::toString() const {
  std::string blockedText =
      designBlocked > 0 ? " (" + std::to_string(designBlocked) + " blocked by the design)" : std::string();
  char scoreText[64];
  std::snprintf(scoreText, sizeof(scoreText), "%.2f", static_cast<double>(score));
  return std::to_string(unrouted) + " unrouted" + blockedText + ", " + std::to_string(newOrChanged) +
         " new violation" + (newOrChanged == 1 ? "" : "s") + " (" + std::to_string(violations) + " total), score " +
         scoreText;
}

std::shared_ptr<drc::ClearanceBaseline> RoutingFallback::captureClearance(RoutingBoard& board, int violations) {
  if (violations == 0) return nullptr;
  return std::make_shared<drc::ClearanceBaseline>(violationsOf(board));
}

int RoutingFallback::newOrChangedClearance(RoutingBoard& candidate, int violations,
                                           const std::shared_ptr<drc::ClearanceBaseline>& incumbent) {
  if (violations == 0) return 0;
  if (!incumbent) return violations;
  return incumbent->countNewOrChanged(violationsOf(candidate));
}

// ---------------------------------------------------------------------------------------------
// RetryNeighbourhood

RetryNeighbourhood::Reach RetryNeighbourhood::Reach::of(int attempt) {
  if (attempt <= 1) return Reach{RADIUS_MM, MAX_CONTENDERS, false};
  return Reach{std::min(RADIUS_MM * attempt, MAX_RADIUS_MM), std::min(MAX_CONTENDERS * attempt, MAX_WIDE_CONTENDERS),
               true};
}

int RetryNeighbourhood::ripNearOpenPins(BasicBoard& board, int attempt) {
  using board::model::items::Item;
  Reach reach = Reach::of(attempt);
  if (!reach.anyNet) return 0;
  int r = radius(board, reach.radiusMm);
  std::map<int, Item*> found;  // Java sorts the found items by id before removing them
  for (auto* pin : board.getPins()) {
    if (pin->netCount() != 1 || pin->hasIgnoredNets()) continue;
    int net = pin->getNetNumber(0);
    if (pin->getUnconnectedSet(net).empty()) continue;
    auto box = pin->boundingBox()->offset(r);
    for (int layer = 0; layer < board.getLayerCount(); layer++) {
      for (auto* object : board.overlappingObjects(*box, layer)) {
        auto* item = fastCast<Item>(object);
        if (item == nullptr) continue;
        if (dynamic_cast<board::model::items::Trace*>(item) == nullptr &&
            dynamic_cast<board::model::items::Via*>(item) == nullptr) {
          continue;
        }
        if (item->netCount() != 1 || item->containsNet(net)) continue;
        if (item->isUserFixed() || item->isDeletionForbidden()) continue;
        found.emplace(item->getId(), item);
      }
    }
  }
  int removed = 0;
  for (auto& entry : found) {
    board.removeItem(*entry.second);
    removed++;
  }
  return removed;
}

int RetryNeighbourhood::radius(BasicBoard& board, double mm) {
  return static_cast<int>(
      std::ceil(mm * 1000.0 * board.communication->getResolution(board::model::structure::Unit::UM)));
}

// ---------------------------------------------------------------------------------------------
// RoutingSupervisor

bool RoutingSupervisor::explores(const RouterSettings& settings) {
  std::optional<int> patience;
  if (settings.autorouter) patience = settings.autorouter->explorePatience;
  return patience && *patience > 0;
}

bool RoutingSupervisor::explorationExhausted(const RouterSettings& settings) const {
  int patience =
      settings.autorouter && settings.autorouter->explorePatience ? *settings.autorouter->explorePatience : 0;
  return attemptsWithoutGain_ >= patience;
}

int RoutingSupervisor::viaFactor(int attempt) {
  int clamped = std::min(std::max(attempt, 1), 3);
  return 1 << clamped;
}

std::optional<std::string> RoutingSupervisor::explorationFallback(const RouterSettings& jobSettings) {
  std::optional<std::string> keep;
  if (jobSettings.autorouter) keep = jobSettings.autorouter->exploreFallbackStrategies;
  if (!keep || isBlank(*keep)) {
    return jobSettings.autorouter ? jobSettings.autorouter->fallbackStrategies : std::nullopt;
  }
  std::vector<std::string> names;
  for (const std::string& raw : splitComma(*keep)) {
    std::string name = trim(raw);
    if (!name.empty()) names.push_back(name);
  }
  std::vector<std::string> kept;
  for (const RoutingFallback::Strategy* strategy : RoutingFallback::parse(jobSettings, {})) {
    for (const std::string& name : names) {
      if (equalsIgnoreCase(strategy->name, name)) {
        kept.push_back(strategy->name);
        break;
      }
    }
  }
  if (kept.empty()) return std::string("none");
  std::string joined;
  for (size_t i = 0; i < kept.size(); i++) joined += (i ? "," : "") + kept[i];
  return joined;
}

RoutingSupervisor::Attempt RoutingSupervisor::nextAttempt(int round, const RouterSettings& jobSettings,
                                                          BasicBoard* board) {
  std::vector<std::string> applicableList = applicableKinds(jobSettings, board);
  std::optional<std::string> choice;
  for (const std::string& kind : applicableList) {
    if (!attemptStats_.count(kind)) {
      choice = kind;
      break;
    }
  }
  if (!choice) {
    int total = 0;
    for (const auto& entry : attemptStats_) total += entry.second.tries;
    int totalTries = std::max(2, total);
    double bestScore = -std::numeric_limits<double>::infinity();
    for (const std::string& kind : applicableList) {
      const Stats& stats = attemptStats_.at(kind);
      double score = (stats.closed + 0.5) / stats.tries + std::sqrt(2 * std::log(totalTries) / stats.tries);
      if (score > bestScore) {
        bestScore = score;
        choice = kind;
      }
    }
  }
  auto it = attemptStats_.find(*choice);
  int attempt = (it != attemptStats_.end() ? it->second.tries : 0) + 1;
  std::string name =
      *choice + " (seed " + std::to_string(round) + (attempt > 1 ? ", try " + std::to_string(attempt) : "") + ")";
  return Attempt{*choice, name, round, attempt};
}

void RoutingSupervisor::apply(const Attempt& attempt, const RouterSettings& jobSettings, RouterSettings& settings) {
  if (settings.autorouter) {
    settings.autorouter->itemOrderSeed = attempt.seed;
    settings.autorouter->explorePatience = 0;
    settings.autorouter->fallbackStrategies = explorationFallback(jobSettings);
  }
  if (attempt.kind == "seed") {
    if (settings.fanout) {
      bool fanout = attempt.seed % 2 == 1 && jobSettings.isFanoutEnabled();
      settings.fanout->enabled = fanout;
    }
  } else if (attempt.kind == "neck-100um") {
    settings.setNeckWidthUm(100);
  } else if (attempt.kind == "vias-cheaper") {
    settings.setViaCosts(std::max(1, jobSettings.getViaCosts() / viaFactor(attempt.tryNumber)));
  } else if (attempt.kind == "vias-dearer") {
    settings.setViaCosts(jobSettings.getViaCosts() * viaFactor(attempt.tryNumber));
  }
}

void RoutingSupervisor::attemptDone(const Attempt& attempt, int openBefore, int openAfter, bool kept) {
  auto it = attemptStats_.find(attempt.kind);
  Stats stats = it != attemptStats_.end() ? it->second : Stats{0, 0};
  int gain = kept ? std::max(0, openBefore - openAfter) : 0;
  attemptStats_[attempt.kind] = Stats{stats.tries + 1, stats.closed + gain};
  attemptsWithoutGain_ = gain > 0 ? 0 : attemptsWithoutGain_ + 1;
}

bool RoutingSupervisor::residual(const RouterSettings& settings, int open) {
  int maxOpen = settings.autorouter && settings.autorouter->residualRepairMaxOpen
                    ? *settings.autorouter->residualRepairMaxOpen
                    : 0;
  return open > 0 && open <= maxOpen;
}

std::vector<std::string> RoutingSupervisor::applicableKinds(const RouterSettings& jobSettings, BasicBoard* board) {
  std::vector<std::string> kinds{"seed", "retry-plan", "neighbourhood"};
  if (neckApplies(jobSettings, board)) kinds.push_back("neck-100um");
  kinds.push_back("vias-cheaper");
  kinds.push_back("vias-dearer");
  return kinds;
}

bool RoutingSupervisor::neckApplies(const RouterSettings& jobSettings, BasicBoard* board) {
  if (jobSettings.getNeckWidthUm() <= 100 || board == nullptr) return false;
  double halfUm = board->rules->getMinAllowedTraceHalfWidth();
  double resolution = board->communication->getResolution(board::model::structure::Unit::UM);
  return halfUm <= 50.0 * resolution;
}

std::string RoutingSupervisor::toString() const {
  return "attemptsWithoutGain=" + std::to_string(attemptsWithoutGain_);
}

// ---------------------------------------------------------------------------------------------
// RoutingFallbackRunner

std::shared_ptr<BatchAutorouter> RoutingFallbackRunner::run(
    core::RoutingJob& job, std::shared_ptr<BatchAutorouter> defaultRouter,
    const std::vector<const RoutingFallback::Strategy*>& strategies, const std::shared_ptr<RoutingBoard>& input) {
  auto inputBaseline = job.board->clearanceBaseline;
  RoutingFallback::Outcome best = RoutingFallback::Outcome::of("default", *job.board, job.routerSettings.get());
  if (best.isCompleteAndClean()) return defaultRouter;
  auto reason = defaultRouter->lastStopReason;
  if (!RoutingFallback::isRetryable(reason)) {
    job.logInfo("Routing fallback skipped: the pass loop stopped at its " + RoutingFallback::describe(reason) +
                " with " + best.toString() + ".");
    return defaultRouter;
  }
  bool fanoutRuns = job.routerSettings->isFanoutEnabled() && !job.board->getSmdPins().empty();
  auto applicableList = RoutingFallback::applicable(strategies, *job.routerSettings, fanoutRuns);
  std::vector<const RoutingFallback::Strategy*> continuations;
  std::vector<const RoutingFallback::Strategy*> alternatives;
  for (const auto* strategy : applicableList) {
    (strategy->continueBest ? continuations : alternatives).push_back(strategy);
  }
  bool residual = RoutingSupervisor::residual(*job.routerSettings, best.unrouted);
  if (alternatives.empty() && continuations.empty() && !residual) return defaultRouter;
  job.logInfo("Routing fallback: the default configuration stopped at " + RoutingFallback::describe(reason) +
              " with " + best.toString() + "; trying " + std::to_string(alternatives.size()) + " alternative " +
              (alternatives.size() == 1 ? "strategy" : "strategies") +
              (residual ? ", then continuing the best board" : "") + ".");
  if (defaultRouter->passLoopStartHash) passLoopStarts_.insert_or_assign(*defaultRouter->passLoopStartHash, best);
  auto defaultClearance = RoutingFallback::captureClearance(*job.board, best.violations);
  Attempt bestAttempt{best, job.board, defaultRouter, defaultClearance};
  std::shared_ptr<RoutingBoard> continuedFrom;
  if (residual && !alternatives.empty()) {
    bestAttempt = runContinuations(job, bestAttempt, automaticContinuations(&job));
    continuedFrom = bestAttempt.board;
  }
  for (const auto* strategy : alternatives) {
    if (stopped(job) || bestAttempt.outcome.isCompleteAndClean()) break;
    auto attempt = runAttempt(job, input, *strategy, false, inputBaseline);
    if (!attempt) continue;
    auto stopReason = attempt->router->lastStopReason;
    if (stopReason == BatchAutorouter::StopReason::REPEATED) {
      const RoutingFallback::Outcome* repeated = nullptr;
      if (attempt->router->passLoopStartHash) {
        auto it = passLoopStarts_.find(*attempt->router->passLoopStartHash);
        if (it != passLoopStarts_.end()) repeated = &it->second;
      }
      job.logInfo("Routing fallback '" + strategy->name +
                  "': its fanout left the board an earlier pass loop started on; stopped after the fanout (" +
                  (repeated ? repeated->toString() : attempt->outcome.toString()) + ").");
      if (stopAlternatives(bestAttempt.outcome, stopReason)) break;
      continue;
    }
    if (strategy->fanoutOnly && attempt->router->passLoopStartHash &&
        stopReason != BatchAutorouter::StopReason::TIMED_OUT) {
      passLoopStarts_.emplace(*attempt->router->passLoopStartHash, attempt->outcome);
    }
    job.logInfo("Routing fallback '" + strategy->name + "': " + attempt->outcome.toString() + " after " +
                RoutingFallback::describe(stopReason) + ".");
    if (replaces(*attempt, bestAttempt)) {
      bestAttempt = std::move(*attempt);
    } else {
      job.board = bestAttempt.board;
    }
    if (stopAlternatives(bestAttempt.outcome, stopReason)) break;
  }
  std::vector<const RoutingFallback::Strategy*> after = continuations;
  if (continuedFrom && bestAttempt.board == continuedFrom) {
    if (!bestAttempt.outcome.isCompleteAndClean()) {
      job.logInfo(
          "Routing fallback: no alternative replaced the board the continuations ran on; not continuing it again.");
    }
  } else {
    auto automatic = automaticContinuations(&job);
    after.insert(after.end(), automatic.begin(), automatic.end());
  }
  if (!after.empty()) bestAttempt = runContinuations(job, bestAttempt, after);
  job.board = bestAttempt.board;
  job.logInfo("Routing fallback chose '" + bestAttempt.outcome.strategy + "': " + bestAttempt.outcome.toString() +
              ".");
  warnIfAutoNeckFallbackUsed(job, bestAttempt.outcome.strategy);
  return bestAttempt.router;
}

void RoutingFallbackRunner::warnIfAutoNeckFallbackUsed(core::RoutingJob& job, const std::string& strategy) {
  if (strategy == "continue-auto-neck" && job.routerSettings->getNeckWidthUm() <= 0) {
    job.logWarning(
        "Fallback auto-neckdown (neck_width_um=150.0) was used because routing remained incomplete with no explicit "
        "neck_width_um configured.");
  }
}

std::shared_ptr<BatchAutorouter> RoutingFallbackRunner::explore(core::RoutingJob& job,
                                                                std::shared_ptr<BatchAutorouter> incumbent) {
  if (!RoutingSupervisor::explores(*job.routerSettings) || stopped(job)) return incumbent;
  RoutingSupervisor supervisor;
  RoutingFallback::Outcome best = RoutingFallback::Outcome::of("incumbent", *job.board, job.routerSettings.get());
  Attempt bestAttempt{best, job.board, incumbent, nullptr};
  auto jobSettings = job.routerSettings;
  int round = 0;
  while (!bestAttempt.outcome.isCompleteAndClean() && !supervisor.explorationExhausted(*jobSettings) &&
         !stopped(job)) {
    round++;
    RoutingSupervisor::Attempt planned = supervisor.nextAttempt(round, *jobSettings, bestAttempt.board.get());
    auto settings = std::make_shared<RouterSettings>(jobSettings->clone());
    RoutingSupervisor::apply(planned, *jobSettings, *settings);
    std::shared_ptr<RoutingBoard> copy;
    try {
      copy = bestAttempt.board->deserializedCopy();
    } catch (const std::exception& e) {
      job.logWarning(std::string("Exploration stopped; the best board could not be saved: ") + e.what());
      break;
    }
    if (!copy->clearanceBaseline) copy->clearanceBaseline = bestAttempt.board->clearanceBaseline;
    if (planned.kind == "neighbourhood") {
      int ripped = RetryNeighbourhood::ripNearOpenPins(*copy, planned.tryNumber);
      std::ostringstream radius;
      radius << RetryNeighbourhood::Reach::of(planned.tryNumber).radiusMm;
      std::string radiusText = radius.str();
      if (radiusText.find('.') == std::string::npos) radiusText += ".0";  // Java Double.toString
      job.logInfo("Exploration '" + planned.name + "' ripped " + std::to_string(ripped) + " item(s) within " +
                  radiusText + " mm.");
    }
    job.logInfo("Exploration attempt '" + planned.name + "' from " + bestAttempt.outcome.toString() + ".");
    int openBefore = bestAttempt.outcome.unrouted;
    auto attempt = runPrepared(job, copy, settings, false, "explore-" + planned.kind);
    bool kept = false;
    if (attempt && replaces(*attempt, bestAttempt)) {
      bestAttempt = std::move(*attempt);
      kept = true;
    }
    int openAfter = bestAttempt.outcome.unrouted;
    supervisor.attemptDone(planned, openBefore, openAfter, kept);
  }
  job.board = bestAttempt.board;
  job.routerSettings = jobSettings;
  return bestAttempt.router;
}

RoutingFallbackRunner::Attempt RoutingFallbackRunner::runContinuations(
    core::RoutingJob& job, Attempt bestAttempt, const std::vector<const RoutingFallback::Strategy*>& continuations) {
  for (const auto* strategy : continuations) {
    if (bestAttempt.outcome.isCompleteAndClean() || stopped(job)) break;
    if (!strategy->continueBest &&
        !RoutingSupervisor::residual(*job.routerSettings, bestAttempt.outcome.unrouted)) {
      break;
    }
    auto copy = bestAttempt.board->deepCopy();
    auto settings = std::make_shared<RouterSettings>(job.routerSettings->clone());
    strategy->apply(*settings);
    settings->setFanoutEnabled(false);
    auto attempt = runPrepared(job, copy, settings, true, strategy->name);
    if (!attempt) break;
    job.logInfo("Routing fallback continuation '" + strategy->name + "': " + attempt->outcome.toString() +
                " after " + RoutingFallback::describe(attempt->router->lastStopReason) + ".");
    if (replaces(*attempt, bestAttempt)) {
      bestAttempt = std::move(*attempt);
    } else if (!strategy->continueBest) {
      job.board = bestAttempt.board;
      job.logInfo("Routing fallback: stopping residual continuations after '" + strategy->name +
                  "' did not improve the incumbent.");
      break;
    } else {
      job.board = bestAttempt.board;
    }
  }
  return bestAttempt;
}

std::optional<RoutingFallbackRunner::Attempt> RoutingFallbackRunner::runAttempt(
    core::RoutingJob& job, const std::shared_ptr<RoutingBoard>& input, const RoutingFallback::Strategy& strategy,
    bool keepFanoutVias, const std::shared_ptr<drc::ClearanceBaseline>& inputBaseline) {
  auto board = input->deserializedCopy();
  if (!board->clearanceBaseline) board->clearanceBaseline = inputBaseline;
  auto settings = std::make_shared<RouterSettings>(job.routerSettings->clone());
  strategy.apply(*settings);
  auto attempt = runPrepared(job, board, settings, keepFanoutVias, strategy.name);
  if (attempt && strategy.fanoutOnly && attempt->router->lastStopReason == BatchAutorouter::StopReason::REPEATED &&
      attempt->router->passLoopStartHash) {
    auto it = passLoopStarts_.find(*attempt->router->passLoopStartHash);
    if (it != passLoopStarts_.end()) {
      const RoutingFallback::Outcome& repeated = it->second;
      return Attempt{RoutingFallback::Outcome{strategy.name, repeated.unrouted, repeated.newOrChanged,
                                              repeated.violations, repeated.score, repeated.designBlocked},
                     job.board, attempt->router, attempt->baseline};
    }
  }
  return attempt;
}

std::optional<RoutingFallbackRunner::Attempt> RoutingFallbackRunner::runPrepared(
    core::RoutingJob& job, std::shared_ptr<RoutingBoard> board, std::shared_ptr<RouterSettings> settings,
    bool keepFanoutVias, const std::string& strategyName) {
  auto savedSettings = job.routerSettings;
  auto savedBoard = job.board;
  job.thread->resetAutoRouterStopRequest();
  job.board = board;
  job.routerSettings = settings;
  std::optional<Attempt> result;
  try {
    bool removeUnconnectedVias = !keepFanoutVias && !settings->isFanoutEnabled();
    std::shared_ptr<BatchAutorouter> router =
        BatchAutorouter::createAttempt(job, board, settings, removeUnconnectedVias);
    router->setStrategyName(strategyName);
    if (listenerSource_ != nullptr) router->copyListenersFrom(*listenerSource_);
    const RoutingFallback::Strategy* strategy = RoutingFallback::find(strategyName);
    if (strategy != nullptr && strategy->fanoutOnly) {
      router->setRepeatsPassLoop([this](const std::string& hash) { return passLoopStarts_.count(hash) > 0; });
    }
    router->runBatchLoop();
    RoutingFallback::Outcome outcome = RoutingFallback::Outcome::of(strategyName, *job.board, savedSettings.get());
    auto baseline = RoutingFallback::captureClearance(*job.board, outcome.violations);
    result = Attempt{outcome, job.board, router, baseline};
  } catch (const std::exception& e) {
    job.board = savedBoard;
    job.logError("Routing fallback attempt '" + strategyName + "' failed and was discarded.", &e);
    result.reset();
  }
  job.routerSettings = savedSettings;
  return result;
}

bool RoutingFallbackRunner::replaces(const Attempt& candidate, const Attempt& incumbent) {
  int changed =
      RoutingFallback::newOrChangedClearance(*candidate.board, candidate.outcome.violations, incumbent.baseline);
  return RoutingFallback::Outcome::canReplace(candidate.outcome, incumbent.outcome, changed);
}

bool RoutingFallbackRunner::stopAlternatives(const RoutingFallback::Outcome& best,
                                             std::optional<BatchAutorouter::StopReason> reason) {
  return best.isCompleteAndClean() || reason == BatchAutorouter::StopReason::TIMED_OUT ||
         reason == BatchAutorouter::StopReason::CANCELLED;
}

bool RoutingFallbackRunner::stopped(core::RoutingJob& job) {
  return job.thread->isStopRequested() || job.state == core::RoutingJobState::TIMED_OUT;
}

std::vector<const RoutingFallback::Strategy*> RoutingFallbackRunner::automaticContinuations(core::RoutingJob* job) {
  std::vector<const RoutingFallback::Strategy*> result;
  if (const auto* c = RoutingFallback::find("continue")) result.push_back(c);
  bool hasProjectMinTrackWidth = job != nullptr && job->kicadNarrowestTraceWidthUm.has_value();
  if (job != nullptr && job->routerSettings && job->routerSettings->getNeckWidthUm() > 0 &&
      !hasProjectMinTrackWidth) {
    if (const auto* noNeck = RoutingFallback::find("continue-no-neck")) result.push_back(noNeck);
  }
  return result;
}

}  // namespace freerouting::autoroute::pipeline
