#pragma once
// Port of app.freerouting.autoroute.pipeline.BatchFanout and DirectPinRouting (the fanout stage
// that runs before the autoroute passes), plus core.ProgressThrottler and
// util.TextManager.parseTimespanString.

#include "freerouting/autoroute/fanout/BgaEscape.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Pin;
}
namespace freerouting::core {
class StoppableThread;
}
namespace freerouting::core::scoring {
class BoardStatistics;
}
namespace freerouting::settings {
class RouterSettings;
}

namespace freerouting::autoroute::pipeline {

/// TextManager.parseTimespanString: "HH:mm:ss", "mm:ss" or "ss" to seconds; nullopt if invalid.
std::optional<int64_t> parseTimespanString(const std::optional<std::string>& timespanString);

class BatchFanout {
 public:
  struct EscapeStatistics {
    int totalSmdPins = 0;
    int escapedCount = 0;
    double escapedPercentage = 0.0;
    static EscapeStatistics fromBoardStatistics(const core::scoring::BoardStatistics& stats);
    std::string toString() const;
  };

  struct FanoutPassStatus {
    int passNo;
    int ripupCosts;
    int totalPins;
    int pinsToGo;
    int routedCount;
    int notRoutedCount;
    int insertErrorCount;
    int extraViasThisPass;
    int extraViasTotal;
    int64_t passDurationMillis;
    std::shared_ptr<core::scoring::BoardStatistics> boardStatistics;
    bool passCompleted;
    EscapeStatistics escapeStatistics;
  };

  struct FanoutRunSummary {
    int completedPassCount = 0;
    int64_t totalDurationMillis = 0;
    EscapeStatistics escapeStatistics;
    bool isTimedOut = false;
  };

  using FanoutProgressListener = std::function<void(const FanoutPassStatus&)>;

  /// progressListener and infoLogger may be empty; thread may be nullptr.
  static FanoutRunSummary fanoutBoard(board::facade::RoutingBoard& board, settings::RouterSettings& settings,
                                      core::StoppableThread* thread, const FanoutProgressListener& progressListener = {},
                                      const fanout::InfoLogger& infoLogger = {});

  static bool leftToPlaneRouting(board::facade::RoutingBoard& board, const settings::RouterSettings& settings,
                                 board::model::items::Pin& pin);
  static bool retryFanout(std::optional<int> failedGeneration, int currentGeneration) {
    return !failedGeneration || *failedGeneration != currentGeneration;
  }

  int totalItemsFanouted = 0;

 private:
  struct Component;

  BatchFanout(board::facade::RoutingBoard& board, settings::RouterSettings& settings, core::StoppableThread* thread,
              const std::set<board::model::items::Pin*>& bgaCommittedPins);
  int fanoutPass(int passNo, const FanoutProgressListener& progressListener);
  void maybePublishProgress(const FanoutProgressListener& progressListener, int passNo, int ripupCosts, int pinsToGo,
                            int routedCount, int notRoutedCount, int insertErrorCount, int extraViasThisPass,
                            bool passCompleted, int64_t passStart,
                            const std::shared_ptr<core::scoring::BoardStatistics>& progressStats);
  void publishProgress(const FanoutProgressListener& progressListener, int passNo, int ripupCosts, int pinsToGo,
                       int routedCount, int notRoutedCount, int insertErrorCount, int extraViasThisPass,
                       const EscapeStatistics& escapeStatistics, bool passCompleted, int64_t passStart,
                       const std::shared_ptr<core::scoring::BoardStatistics>& boardStatistics);

  core::StoppableThread* thread_;
  board::facade::RoutingBoard& routingBoard_;
  settings::RouterSettings& settings_;
  std::vector<std::shared_ptr<Component>> sortedComponents_;
  int totalSmdPinCount_ = 0;
  int alreadyConnectedPinCount_ = 0;
  int64_t throttlerLastUpdateMs_ = 0;
  int lastNotRoutedCount_ = 0;
  int extraViasTotal_ = 0;
  std::optional<int64_t> deadlineMs_;
  bool isTimedOut_ = false;
  std::map<int, int> failedPinGeneration_;
  std::map<int, int> componentGeneration_;
};

struct DirectPinRouting {
  static int fanoutItemLimit(const settings::RouterSettings& settings);
  static BatchFanout::FanoutRunSummary run(board::facade::RoutingBoard& board, settings::RouterSettings& settings,
                                           core::StoppableThread* thread);
};

}  // namespace freerouting::autoroute::pipeline
