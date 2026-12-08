#pragma once
// Ports of app.freerouting.autoroute.pipeline.RoutingFallback, RoutingFallbackRunner,
// RoutingSupervisor and RetryNeighbourhood: alternative router configurations tried when the
// default pass loop leaves connections open.
//
// The Java byte[] board snapshot (BasicBoard.serialize) is a frozen RoutingBoard copy here; each
// attempt deserializes it with deserializedCopy(). Strategies are compared by identity (pointers
// into KNOWN), as Java's List.contains on the immutable Strategy objects.

#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
class RoutingBoard;
}  // namespace freerouting::board::facade
namespace freerouting::drc {
class ClearanceBaseline;
class ClearanceViolation;
}  // namespace freerouting::drc
namespace freerouting::core {
class RoutingJob;
}
namespace freerouting::settings {
class RouterSettings;
}

namespace freerouting::autoroute::pipeline {

class RoutingFallback {
 public:
  using StopReason = BatchAutorouter::StopReason;

  struct Strategy {
    std::string name;
    bool needsFanout;
    std::function<void(settings::RouterSettings&)> applyFn;
    bool continueBest;
    bool fanoutOnly;
    void apply(settings::RouterSettings& settings) const { applyFn(settings); }
  };

  static const std::vector<Strategy>& known();
  static std::vector<const Strategy*> applicable(const std::vector<const Strategy*>& strategies,
                                                 const settings::RouterSettings& settings, bool fanoutRuns);
  /// unknown may be empty.
  static std::vector<const Strategy*> parse(const settings::RouterSettings& settings,
                                            const std::function<void(const std::string&)>& unknown);
  static const Strategy* find(const std::string& name);
  static bool isRetryable(std::optional<StopReason> reason);
  static std::string describe(std::optional<StopReason> reason);

  struct Outcome {
    std::string strategy;
    int unrouted;
    int newOrChanged;
    int violations;
    float score;
    int designBlocked;

    bool isCompleteAndClean() const { return unrouted - designBlocked == 0 && newOrChanged == 0; }
    static Outcome of(const std::string& strategy, board::facade::RoutingBoard& board,
                      const settings::RouterSettings* scoring,
                      const std::shared_ptr<drc::ClearanceBaseline>& incumbent = nullptr);
    static bool canReplace(const Outcome& candidate, const Outcome& incumbent, int changedSinceIncumbent);
    static int compare(const Outcome& a, const Outcome& b);
    std::string toString() const;
  };

  static std::shared_ptr<drc::ClearanceBaseline> captureClearance(board::facade::RoutingBoard& board, int violations);
  static int newOrChangedClearance(board::facade::RoutingBoard& candidate, int violations,
                                   const std::shared_ptr<drc::ClearanceBaseline>& incumbent);
};

class RetryNeighbourhood {
 public:
  static constexpr double RADIUS_MM = 1.5;
  static constexpr double MAX_RADIUS_MM = 12;
  static constexpr int MAX_CONTENDERS = 3;
  static constexpr int MAX_WIDE_CONTENDERS = 12;

  struct Reach {
    double radiusMm;
    int contenders;
    bool anyNet;
    static Reach of(int attempt);
  };

  static int ripNearOpenPins(board::facade::BasicBoard& board, int attempt);
  static int radius(board::facade::BasicBoard& board, double mm);
};

class RoutingSupervisor {
 public:
  struct Attempt {
    std::string kind;
    std::string name;
    int seed;
    int tryNumber;
  };

  static bool explores(const settings::RouterSettings& settings);
  bool explorationExhausted(const settings::RouterSettings& settings) const;
  static int viaFactor(int attempt);
  static std::optional<std::string> explorationFallback(const settings::RouterSettings& jobSettings);
  Attempt nextAttempt(int round, const settings::RouterSettings& jobSettings, board::facade::BasicBoard* board);
  static void apply(const Attempt& attempt, const settings::RouterSettings& jobSettings,
                    settings::RouterSettings& settings);
  void attemptDone(const Attempt& attempt, int openBefore, int openAfter, bool kept);
  static bool residual(const settings::RouterSettings& settings, int open);
  std::string toString() const;

 private:
  struct Stats {
    int tries;
    int closed;
  };
  static std::vector<std::string> applicableKinds(const settings::RouterSettings& jobSettings,
                                                  board::facade::BasicBoard* board);
  static bool neckApplies(const settings::RouterSettings& jobSettings, board::facade::BasicBoard* board);

  std::map<std::string, Stats> attemptStats_;
  int attemptsWithoutGain_ = 0;
};

class RoutingFallbackRunner {
 public:
  explicit RoutingFallbackRunner(BatchAutorouter* listenerSource) : listenerSource_(listenerSource) {}

  /// input is the frozen board the default router started from (Java: its serialized bytes).
  std::shared_ptr<BatchAutorouter> run(core::RoutingJob& job, std::shared_ptr<BatchAutorouter> defaultRouter,
                                       const std::vector<const RoutingFallback::Strategy*>& strategies,
                                       const std::shared_ptr<board::facade::RoutingBoard>& input);
  std::shared_ptr<BatchAutorouter> explore(core::RoutingJob& job, std::shared_ptr<BatchAutorouter> incumbent);

  static void warnIfAutoNeckFallbackUsed(core::RoutingJob& job, const std::string& strategy);
  static std::vector<const RoutingFallback::Strategy*> automaticContinuations(core::RoutingJob* job);

 private:
  struct Attempt {
    RoutingFallback::Outcome outcome;
    std::shared_ptr<board::facade::RoutingBoard> board;
    std::shared_ptr<BatchAutorouter> router;
    std::shared_ptr<drc::ClearanceBaseline> baseline;
  };

  Attempt runContinuations(core::RoutingJob& job, Attempt bestAttempt,
                           const std::vector<const RoutingFallback::Strategy*>& continuations);
  std::optional<Attempt> runAttempt(core::RoutingJob& job, const std::shared_ptr<board::facade::RoutingBoard>& input,
                                    const RoutingFallback::Strategy& strategy, bool keepFanoutVias,
                                    const std::shared_ptr<drc::ClearanceBaseline>& inputBaseline);
  std::optional<Attempt> runPrepared(core::RoutingJob& job, std::shared_ptr<board::facade::RoutingBoard> board,
                                     std::shared_ptr<settings::RouterSettings> settings, bool keepFanoutVias,
                                     const std::string& strategyName);
  static bool replaces(const Attempt& candidate, const Attempt& incumbent);
  static bool stopAlternatives(const RoutingFallback::Outcome& best, std::optional<BatchAutorouter::StopReason> reason);
  static bool stopped(core::RoutingJob& job);

  /// Java LinkedHashMap; only lookups and putIfAbsent are used, so the order does not matter.
  std::map<std::string, RoutingFallback::Outcome> passLoopStarts_;
  BatchAutorouter* listenerSource_;
};

}  // namespace freerouting::autoroute::pipeline
