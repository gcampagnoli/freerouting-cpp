#pragma once
// Port of app.freerouting.autoroute.pipeline.BatchOptimizer and app.freerouting.autoroute.ItemRouteResult.
//
// Java evaluates the candidates of a pass on a thread pool and consumes the results in submission
// order (FIFO), each candidate working on its own deep copy of the pass board. The port evaluates
// them one after another in the same order, which gives the same results. The candidate task
// factory hook (tests only) and the PRIORITIZED item selection strategy (a transient GUI setting)
// are not ported; items are taken in the SEQUENTIAL order. ViaNudger (off by default) is not ported
// yet: with optimizer.via_nudge_enabled the stage logs a warning and skips it.

#include "freerouting/autoroute/pipeline/NamedAlgorithm.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::core {
class RoutingJob;
class StoppableThread;
}  // namespace freerouting::core
namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::settings {
struct OptimizerSettings;
}

namespace freerouting::autoroute {

class ItemRouteResult {
 public:
  explicit ItemRouteResult(int itemId);
  ItemRouteResult(int itemId, int viaCountBefore, int viaCountAfter, double traceLengthBefore,
                  double traceLengthAfter, int incompleteCountBefore, int incompleteCountAfter);

  int compareTo(const ItemRouteResult& r) const;
  bool improvedOver(const ItemRouteResult& r) const { return compareTo(r) < 0; }
  int itemId() const { return itemId_; }
  bool improved() const { return improved_; }
  float improvementPercentage() const { return improvementPercentage_; }
  int viaCount() const { return viaCountAfter_; }
  double traceLength() const { return traceLengthAfter_; }
  int incompleteCount() const { return incompleteCountAfter_; }
  int viaCountReduced() const { return viaCountBefore_ - viaCountAfter_; }
  double lengthReduced() const { return traceLengthBefore_ - traceLengthAfter_; }
  void updateImproved(bool improved) { improved_ = improved; }
  int incompleteCountBefore() const { return incompleteCountBefore_; }

 private:
  int itemId_;
  float improvementPercentage_;
  int viaCountBefore_;
  int viaCountAfter_;
  double traceLengthBefore_;
  double traceLengthAfter_;
  int incompleteCountBefore_;
  int incompleteCountAfter_;
  bool improved_;
};

namespace pipeline {

class BatchOptimizer : public NamedAlgorithm {
 public:
  struct CandidateResult {
    ItemRouteResult result;
    std::shared_ptr<board::facade::RoutingBoard> board;  // nullptr unless kept
    std::optional<geometry::planar::FloatPoint> itemPosition;
    int64_t cpuUsedNanos = 0;
    int64_t allocUsedBytes = 0;
  };

  struct StopRuleView {
    float before;
    float after;
    double percent;
  };

  explicit BatchOptimizer(core::RoutingJob& job);
  static std::unique_ptr<BatchOptimizer> create(core::RoutingJob& job);

  std::string getId() const override { return "freerouting-optimizer"; }
  std::string getName() const override { return "Freerouting Optimizer"; }
  std::string getVersion() const override { return "1.0"; }
  std::string getDescription() const override { return "Freerouting Optimizer v1.0"; }
  NamedAlgorithmType getType() const override { return NamedAlgorithmType::OPTIMIZER; }

  bool isTimedOut() const { return isTimedOut_; }
  int getTotalItemsOptimized() const { return totalItemsOptimized_; }
  std::optional<geometry::planar::FloatPoint> getCurrentPosition() const { return currentPosition_; }

  /// nullopt (Java null) when the optimization should run.
  std::optional<std::string> evaluatePreFlightGuards(core::scoring::BoardStatistics& stats);
  static bool areAllViasMandatoryLayerTransitions(board::facade::RoutingBoard& routingBoard);
  void runBatchLoop();

  static bool containsOnlyUnfixedTraces(const board::model::items::ItemSet& itemList);
  static std::optional<std::string> optimizerCandidateRejectionReason(int incumbentIncompleteCount,
                                                                      int incumbentClearanceViolationCount,
                                                                      float incumbentOptimizerScore,
                                                                      const core::scoring::BoardStatistics& candidate,
                                                                      float candidateOptimizerScore);
  static double scoreImprovementPercent(float before, float after);
  static StopRuleView stopRuleScores(float before, float after, bool connectionsOpen);
  static bool finalBoardRegressed(float bestScore, int bestIncomplete, int bestViolations, float finalScore,
                                  int finalIncomplete, int finalViolations);
  static ItemRouteResult optRouteItemOnBoard(core::RoutingJob& job,
                                             const std::shared_ptr<board::facade::RoutingBoard>& routingBoard,
                                             board::model::items::Item& item, double baselineTraceLength,
                                             bool withPreferredDirections, bool useIncreasedRipupCosts,
                                             core::StoppableThread* thread, std::optional<int64_t> deadlineMs,
                                             const core::scoring::BoardStatistics::OptimizerMetrics* baselineMetrics);
  static CandidateResult unimprovedCandidate(int itemId);
  static bool viaNudgeEnabled(const std::optional<settings::OptimizerSettings>& optimizerSettings);
  static bool stepSlideEnabled(const std::optional<settings::OptimizerSettings>& optimizerSettings);
  static bool increasedRipupCostsAfterPassWithoutGain(const std::optional<settings::OptimizerSettings>& s);
  static bool continueAfterPassWithoutGain(const std::optional<settings::OptimizerSettings>& s,
                                           int passesWithoutGainInARow);
  static bool hasPassGain(const std::optional<std::string>& rejectionReason, float scoreBeforePass,
                          float scoreAfterPass);
  static bool shouldStopAfterConsecutivePassesWithoutGain(const std::optional<settings::OptimizerSettings>& s,
                                                          int passesWithoutGainInARow);

 private:
  static void normalizeAlgorithm(core::RoutingJob& job, BatchOptimizer& optimizer);
  void nudgeVias();
  bool slideSteps();
  void restoreIncumbentBoard();
  std::vector<int> prepareCandidateItems();
  float optRoutePass(int passNo, bool withPreferredDirections);
  CandidateResult runCandidate(const std::shared_ptr<board::facade::RoutingBoard>& baselineBoard, int itemId,
                               bool withPreferredDirections, std::optional<int64_t> deadlineMs,
                               const core::scoring::BoardStatistics::OptimizerMetrics* baselineMetrics,
                               bool keepBoard);
  std::optional<CandidateResult> replayWinner(const CandidateResult& winner, bool withPreferredDirections,
                                              const core::scoring::BoardStatistics::OptimizerMetrics& baselineMetrics);
  static std::set<int> netsLeftUnrouted(board::facade::RoutingBoard& routingBoard, board::model::items::Item& item);
  static std::optional<geometry::planar::FloatPoint> getItemPosition(board::model::items::Item& item);
  static int calculateIncompleteCount(board::facade::RoutingBoard& board);
  board::model::items::Item* nextSortedRouteItem();

  core::RoutingJob& job_;
  bool useIncreasedRipupCosts_ = false;
  double minCumulativeTraceLength_ = 0.0;
  int totalItemsOptimized_ = 0;
  std::optional<int64_t> deadlineMs_;
  bool isTimedOut_ = false;
  std::shared_ptr<board::facade::RoutingBoard> bestBoard_;
  float bestScore_ = 0;
  int bestIncompleteCount_ = 0;
  int bestClearanceViolationCount_ = 0;
  /// Java HashMap<Integer, ItemRouteResult>; only used by the (not ported) PRIORITIZED strategy.
  std::map<int, ItemRouteResult> resultMap_;
  int64_t workerCpuNanos_ = 0;
  int64_t workerAllocBytes_ = 0;
  std::optional<geometry::planar::FloatPoint> currentPosition_;
  // ReadSortedRouteItems state
  geometry::planar::FloatPoint minItemCoor_{0, 0};
  int minItemLayer_ = -1;
};

}  // namespace pipeline
}  // namespace freerouting::autoroute
