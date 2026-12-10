#pragma once
// Port of app.freerouting.autoroute.pipeline.BatchAutorouter and its package-private helpers
// AutorouteConnectionRouter, AutoroutePassRunner and AutorouteBatchLoop.
//
// The Java package-private fields the helpers use are public members here. The Java system
// properties freerouting.benchmark.profile / freerouting.benchmark.retain_autoroute_database are
// read from the environment variables FREEROUTING_BENCHMARK_PROFILE /
// FREEROUTING_BENCHMARK_RETAIN_AUTOROUTE_DATABASE ("true").

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"
#include "freerouting/autoroute/pipeline/BallFields.hpp"
#include "freerouting/autoroute/pipeline/NamedAlgorithm.hpp"
#include "freerouting/autoroute/pipeline/RipupMemory.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/java_compat.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::model::items {
class ConductionArea;
class Pin;
}  // namespace freerouting::board::model::items
namespace freerouting::core {
class RoutingJob;
}
namespace freerouting::core::scoring {
class BoardStatistics;
}
namespace freerouting::datastructures {
class TimeLimit;
}

namespace freerouting::autoroute::pipeline {

class BatchAutorouter;

/// Port of AutorouteConnectionRouter: routes one connection of an item.
class AutorouteConnectionRouter {
 public:
  explicit AutorouteConnectionRouter(BatchAutorouter& router) : router_(router) {}

  AutorouteAttemptResult route(board::model::items::Item& item, int routeNetNo,
                               board::model::items::ItemSet& rippedItemList, maze::RipupCosts& ripupCosts,
                               int ripupPassNo);

  static board::model::items::ItemSet withoutFracturedAreas(const board::model::items::ItemSet& items);

 private:
  AutorouteAttemptResult route(board::model::items::Item& item, int routeNetNo,
                               board::model::items::ItemSet& rippedItemList, maze::RipupCosts& ripupCosts,
                               int ripupPassNo, bool planeOnly);
  AutorouteAttemptResult routeImpl(board::model::items::Item& item, int routeNetNo,
                                   board::model::items::ItemSet& rippedItemList, maze::RipupCosts& ripupCosts,
                                   int ripupPassNo, bool planeOnly);
  void addSharablePads(board::model::items::Item& item, int netNo, board::model::items::ItemSet& destinations);
  board::model::items::ItemSet planeEscapeObstacles(board::model::items::Item& item, int netNo,
                                                    const board::model::items::ItemSet& connectedSet,
                                                    const board::model::items::ItemSet& destinations);
  static double boxGap(const geometry::planar::IntBox& a, const geometry::planar::IntBox& b);
  /// nullopt is the Java null result.
  std::optional<AutorouteAttemptResult> retryConnectionNecked(
      int routeNetNo, maze::AutorouteControl& originalControl, int viaCosts,
      const board::model::items::ItemSet& routeStartSet, const board::model::items::ItemSet& routeDestSet,
      board::model::items::ItemSet& rippedItemList, maze::RipupCosts& ripupCosts, int ripupPassNo,
      const datastructures::TimeLimit& timeLimit, bool planned, bool quiet);
  /// boardSnapshotBeforeRoute nullptr means strict DRC is off (Java null byte array).
  std::optional<AutorouteAttemptResult> applyStrictDrcAfterRoute(
      int routeNetNo, int maxItemIdBefore, const std::shared_ptr<board::facade::RoutingBoard>& boardSnapshotBeforeRoute,
      int ripupPassNo);

  BatchAutorouter& router_;
  bool aimedAtPlaneOnly_ = false;
};

/// Port of AutoroutePassRunner: one autoroute pass over all unrouted items.
class AutoroutePassRunner {
 public:
  explicit AutoroutePassRunner(BatchAutorouter& router) : router_(router) {}

  bool runSingleThread(int passNo);
  void resetAntiOscillationState();

  /// Java record FailedConnectionPair.
  struct FailedConnectionPair {
    int netNo;
    std::set<int> sideA;
    std::set<int> sideB;
    auto operator<=>(const FailedConnectionPair&) const = default;
    static std::optional<FailedConnectionPair> of(board::model::items::Item& item, int netNo);
  };
  /// Java LinkedHashMap<FailedConnectionPair, IntBox> (only looked up and filtered, so the order
  /// does not matter); a nullptr box is the Java null region.
  using ZeroRipupPairs = std::map<FailedConnectionPair, geometry::planar::IntBoxPtr>;

  static std::map<int, geometry::planar::IntBoxPtr> buildPaddedNetBounds(
      const std::vector<board::model::items::Item*>& autorouteItemList);
  template <typename Collection>
  static void invalidateZeroRipupPairs(ZeroRipupPairs& zeroRipupFailedPairs, const Collection& rippedItems) {
    std::vector<board::model::items::Item*> items(rippedItems.begin(), rippedItems.end());
    invalidateZeroRipupPairsImpl(zeroRipupFailedPairs, items);
  }
  static int componentPinCount(board::facade::RoutingBoard* board, board::model::items::Item& item);
  /// Java deterministicItemComparator: net number, component pin count (descending), id.
  static bool deterministicItemLess(board::facade::RoutingBoard* board, board::model::items::Item* a,
                                    board::model::items::Item* b);
  static std::optional<std::set<int>> ruleBlockedNets(board::facade::RoutingBoard& board);
  static bool designBlocked(board::facade::RoutingBoard& board, board::model::items::Item& item, int netNumber);
  static std::vector<board::model::items::Item*> failedNetRipItems(board::facade::RoutingBoard& board,
                                                                   board::model::items::Item& failedItem,
                                                                   int netNumber);

  void resolveKeptAwayOutcomes(const std::set<int>& keptAwayNetsAttempted, const std::set<int>& incompleteNets,
                               core::RouterCounters& routerCounters, int passNo);

 private:
  bool runSingleThreadImpl(int passNo);
  static void invalidateZeroRipupPairsImpl(ZeroRipupPairs& zeroRipupFailedPairs,
                                           const std::vector<board::model::items::Item*>& rippedItems);
  void reorderSingleThreadItems(std::vector<board::model::items::Item*>& autorouteItemList, int passNo);
  void priorityItemsFirst(std::vector<board::model::items::Item*>& autorouteItemList);
  bool isRoutedFirst(board::model::items::Item& item);
  void keptAwayNetsLast(std::vector<board::model::items::Item*>& signalItems);
  void rememberRipups(int netNo, const board::model::items::ItemSet& rippedItemList, int passNo);
  void recordMaxRipupDepthFailure(int netNo, int keptFromNet, const std::set<int>& incompleteNets);
  int ripInCorridors(int netNo, int failedNetNo);
  void logDebug(int passNo, const std::string& message);
  std::string netName(int netNo);
  std::string netNames(const std::set<int>& netNumbers);
  void logIncompleteDetails(int passNo, int itemsToGoCount, const core::RouterCounters& counters);
  void updateProgress(core::RouterCounters& counters, int itemsToGoCount, int rippedItemCount, int notRouted,
                      int routed, int skipped);
  void dropDesignBlockedItems(std::vector<board::model::items::Item*>& items);

  struct NetPassProfile {
    int netNo;
    std::string netName;
    int64_t totalNanos = 0;
    int attempts = 0;
    int routed = 0;
    int failed = 0;
    int skipped = 0;
    int ripped = 0;
  };
  struct ItemPassProfile {
    int64_t elapsedNanos;
    int netNo;
    std::string netName;
    std::string itemType;
    int itemId;
    AutorouteAttemptState state;
    int ripped;
  };
  void logPassBreakdownProfile(int passNo, std::vector<NetPassProfile>& netProfiles,
                               std::vector<ItemPassProfile>& slowItemProfiles);
  /// Benchmark profile by airline length of the routed connection: no airline, plane net, then the
  /// length classes up to each limit and above the last.
  static constexpr std::array<double, 4> LENGTH_CLASS_LIMITS_MM = {5, 10, 20, 40};
  static constexpr size_t LENGTH_CLASS_COUNT = LENGTH_CLASS_LIMITS_MM.size() + 3;
  struct LengthClassProfile {
    int64_t totalNanos = 0;
    int attempts = 0;
    int routed = 0;
    int failed = 0;
    int ripped = 0;
  };
  void logLengthClassProfile(int passNo, const std::vector<LengthClassProfile>& lengthProfiles);

  BatchAutorouter& router_;
  std::set<int> previousIncompleteNets_;
  int previousIncompleteCount_ = -1;
  int stagnationCount_ = 0;
};

/// Port of AutorouteBatchLoop: the fanout pre-pass and the loop of autoroute passes.
class AutorouteBatchLoop {
 public:
  explicit AutorouteBatchLoop(BatchAutorouter& router) : router_(router) {}
  bool run();

 private:
  void runFanoutStage(core::RoutingJob& job);
  BatchAutorouter& router_;
};

class BatchAutorouter : public NamedAlgorithm {
 public:
  static constexpr int BOARD_RANK_LIMIT = 30;  // BoardHistory.MAX_HISTORY_SIZE
  static constexpr int MAXIMUM_TRIES_ON_THE_SAME_BOARD = 3;
  static constexpr int STOP_AT_PASS_MINIMUM = 8;
  static constexpr int STOP_AT_PASS_MODULO = 4;
  static constexpr int STAGNATION_PASS_LIMIT = 10;
  static constexpr int FANOUT_RECOVERY_STAGNATION_PASSES = 3;
  static constexpr int LAST_MILE_INCOMPLETE_LIMIT = 8;
  static constexpr int LAST_MILE_STAGNATION_PASSES = 3;
  static constexpr int LAST_MILE_MAX_ATTEMPTS = 2;
  static constexpr int PROGRESS_STATISTICS_ITEM_INTERVAL = 10;
  static constexpr float STAGNATION_SCORE_THRESHOLD = 0.5F;

  enum class StopReason { COMPLETED, MAX_PASSES, STAGNATION, NO_IMPROVEMENT, TIMED_OUT, CANCELLED, REPEATED };
  static const char* toString(StopReason reason);

  explicit BatchAutorouter(core::RoutingJob& job);
  BatchAutorouter(std::shared_ptr<core::StoppableThread> thread, std::shared_ptr<board::facade::RoutingBoard> board,
                  std::shared_ptr<settings::RouterSettings> settings, bool removeUnconnectedVias,
                  bool withPreferredDirections, int startRipupCosts, int pullTightAccuracy);
  ~BatchAutorouter() override;

  static std::unique_ptr<BatchAutorouter> createAttempt(core::RoutingJob& job,
                                                        std::shared_ptr<board::facade::RoutingBoard> board,
                                                        std::shared_ptr<settings::RouterSettings> settings,
                                                        bool removeUnconnectedVias);
  static int autoroutePassesForOptimizingItem(core::RoutingJob& job, int maxPassCount, int ripupCosts,
                                              int tracePullTightAccuracy, bool withPreferredDirections,
                                              std::shared_ptr<board::facade::RoutingBoard> updatedRoutingBoard,
                                              std::shared_ptr<settings::RouterSettings> routerSettings,
                                              std::set<int> netsLeftUnrouted);
  static std::vector<geometry::planar::PointPtr> getImpactedPoints(board::model::items::Item& item);
  /// nullopt when the new items of the net have no clearance violations.
  static std::optional<AutorouteAttemptResult> enforceStrictDrc(board::facade::RoutingBoard& board, int routeNetNo,
                                                                int maxItemIdBefore);
  static bool isBenchmarkProfileEnabled();

  std::string getId() const override { return "freerouting-router"; }
  std::string getName() const override { return "Freerouting Auto-router"; }
  std::string getVersion() const override { return "1.0"; }
  std::string getDescription() const override { return "Freerouting Auto-router v1.0"; }
  NamedAlgorithmType getType() const override { return NamedAlgorithmType::ROUTER; }

  void setRepeatsPassLoop(std::function<bool(const std::string&)> repeatsPassLoop) {
    repeatsPassLoop_ = std::move(repeatsPassLoop);
  }
  bool repeatsEarlierPassLoop(const std::optional<std::string>& hash) const {
    return hash && repeatsPassLoop_ && repeatsPassLoop_(*hash);
  }
  void setStrategyName(std::optional<std::string> strategyName) { strategyName_ = std::move(strategyName); }
  const std::optional<std::string>& getStrategyName() const { return strategyName_; }

  BallEscapeOrder* getBallEscapeOrder();
  bool isFanoutTimedOut() const { return fanoutTimedOut; }
  bool shouldFireBoardUpdate();
  std::vector<board::model::items::Item*> getAutorouteItems(board::facade::RoutingBoard& board);

  struct NetPlanes {
    std::vector<board::model::items::ConductionArea*> all;
    std::vector<board::model::items::ConductionArea*> withPins;
    std::list<board::model::items::Pin*> fracturedIslandPins;
  };
  static bool coversAllPlanesOfNet(const board::model::items::ItemSet& connectedSet,
                                   std::map<int, NetPlanes>& planesByNet, board::facade::RoutingBoard& board,
                                   int netNo);
  bool isPlaneItem(board::model::items::Item* item, board::facade::RoutingBoard* board);
  bool autoroutePass(int passNo);
  void resetAntiOscillationState();
  int getInitialUnroutedCount() const { return initialUnroutedCount; }
  std::chrono::system_clock::time_point getSessionStartTime() const { return sessionStartTime; }
  bool runBatchLoop();
  std::string buildUnroutedConnectionsReport();
  void removeTails(board::model::items::Item::StopConnectionOption stopConnectionOption);
  AutorouteAttemptResult autorouteItem(board::model::items::Item& item, int routeNetNo,
                                       board::model::items::ItemSet& rippedItemList, maze::RipupCosts& ripupCosts,
                                       int ripupPassNo);
  /// Java getAirLine: nullopt when no airline is known.
  std::optional<geometry::planar::FloatLine> getAirLine() const { return airLine; }
  int calculateIncompleteCount(board::facade::RoutingBoard& board, std::set<int>* incompleteNets = nullptr);
  bool isStartNecked() const { return startNecked; }
  void setStartNecked(bool value) { startNecked = value; }
  const std::set<int>& getNeckedRouteNets() const { return neckedRouteNets; }
  int getStartNeckedRouted() const { return startNeckedRouted; }
  int getStartNeckedFailed() const { return startNeckedFailed; }

  std::set<int> netsNotToRipFor(int netNo);
  bool isRemoveUnconnectedVias() const { return removeUnconnectedVias; }
  const std::vector<maze::ExpansionCostFactor>& getTraceCosts() const { return traceCosts; }
  bool isRetainAutorouteDatabase() const { return retainAutorouteDatabase; }
  int getStartRipupCosts() const { return startRipupCosts; }
  int getTracePullTightAccuracy() const { return tracePullTightAccuracy; }
  void addProfileMazeSearchNanos(int64_t elapsedNanos) { profileMazeSearchNanos += elapsedNanos; }
  void addProfileOptChangedAreaNanos(int64_t elapsedNanos) { profileOptChangedAreaNanos += elapsedNanos; }
  void setAirLine(std::optional<geometry::planar::FloatLine> line) { airLine = std::move(line); }
  void resetPassProfile();
  void logBenchmarkProfile(int passNo);

  // --- Java package-private state ---------------------------------------------------------------
  const bool removeUnconnectedVias;
  const bool preferredDirections;
  std::vector<maze::ExpansionCostFactor> traceCosts;
  const bool retainAutorouteDatabase;
  const int startRipupCosts;
  const int tracePullTightAccuracy;
  RipupMemory ripupMemory;
  core::RoutingJob* job = nullptr;
  int totalItemsRouted = 0;
  bool fanoutTimedOut = false;
  JavaRandom random{0};
  std::optional<geometry::planar::FloatLine> airLine;
  int initialUnroutedCount = 0;
  std::chrono::system_clock::time_point sessionStartTime{};
  int64_t lastBoardUpdateTimestamp = 0;
  bool isOptimizerAutorouter = false;
  std::set<int> netsLeftUnrouted;
  int64_t profileItemSelectionNanos = 0;
  int64_t profileIntermediateStatisticsNanos = 0;
  int64_t profileBoardStatisticsNanos = 0;
  int64_t profileIncompleteDrcNanos = 0;
  int64_t profileAutorouteItemNanos = 0;
  int64_t profileMazeSearchNanos = 0;
  int64_t profileOptChangedAreaNanos = 0;
  int64_t profileTailRemovalNanos = 0;
  int profileRouteItemCount = 0;
  int profilePlaneItemCount = 0;
  std::shared_ptr<core::scoring::BoardStatistics> progressStatistics;
  int progressItemsSinceStatistics = 0;
  std::set<int> neckedRouteNets;
  bool startNecked = true;
  int startNeckedRouted = 0;
  int startNeckedFailed = 0;
  std::optional<StopReason> lastStopReason;
  std::optional<std::string> passLoopStartHash;
  /// Boards replaced by strict DRC rejections during the current pass. Java keeps using the items
  /// of the replaced board until the pass ends (the GC keeps it alive); they are released when the
  /// next pass starts.
  std::vector<std::shared_ptr<board::facade::RoutingBoard>> retiredBoards;

 private:
  std::optional<std::set<int>> routedFirstNets_;
  std::unique_ptr<BallEscapeOrder> ballEscapeOrder_;
  bool ballEscapeOrderFound_ = false;
  std::function<bool(const std::string&)> repeatsPassLoop_;
  std::optional<std::string> strategyName_;
  std::unique_ptr<AutorouteConnectionRouter> connectionRouter_;
  std::unique_ptr<AutoroutePassRunner> passRunner_;
  std::unique_ptr<AutorouteBatchLoop> batchLoop_;
};

}  // namespace freerouting::autoroute::pipeline
