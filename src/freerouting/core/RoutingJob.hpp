#pragma once
// Partial port of app.freerouting.core.RoutingJob: only the state used by the routing pipeline
// (board, settings, stop requests, logging, stage / state, resource usage and phase metrics).
// The job management parts of Java (ids, queues, file handling, JSON, KiCad project) are not
// ported; kicadProject is reduced to the narrowest trace width it reports.

#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::core::scoring {
class BoardStatistics;
}

namespace freerouting::core {

enum class RoutingJobState {
  INVALID,
  QUEUED,
  READY_TO_START,
  RUNNING,
  PAUSED,
  COMPLETED,
  TIMED_OUT,
  STOPPING,
  CANCELLED,
  TERMINATED
};

enum class RoutingStage { IDLE, ROUTING, OPTIMIZATION };

/// Port of RouterJobResourceUsage.
struct RouterJobResourceUsage {
  float cpuTimeUsed = 0.0F;
  float maxMemoryUsed = 0.0F;
  float peakMemoryUsed = 0.0F;
  float ioRead = 0.0F;
  float ioWrite = 0.0F;
};

/// Port of RoutingResultManifest.PhaseSnapshot / PhaseDetail / PhaseMetrics.
struct PhaseSnapshot {
  std::shared_ptr<scoring::BoardStatistics> boardStatistics;
  std::optional<float> score;
  std::optional<float> routerScore;
  std::optional<float> optimizerScore;
  std::optional<std::string> scoreSource;
  std::optional<float> currentRouterScore;
  std::optional<float> currentOptimizerScore;
  std::optional<std::string> currentScoreSource;

  /// statistics and settings may be nullptr.
  static PhaseSnapshot fromBoardStatistics(std::shared_ptr<scoring::BoardStatistics> statistics,
                                           const settings::RouterSettings* settings, std::string scoreSource);
};

struct PhaseDetail {
  std::optional<PhaseSnapshot> before;
  std::optional<PhaseSnapshot> after;
  std::optional<float> durationSeconds;
  std::optional<float> cpuSeconds;
  std::optional<int> passesCompleted;
  std::optional<float> totalAllocatedGb;
  std::optional<float> peakHeapMb;
};

struct PhaseMetrics {
  PhaseDetail fanout;
  PhaseDetail autorouter;
  PhaseDetail optimizer;
};

/// Debug view (debugview/DebugPublisher): a zone rectangle in mm.
struct DebugZoneRect {
  int id = 0;
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  std::string channel;  // the channel of the zone's own routing
};

/// Where the debug view gets this job's board snapshots. No channel: none are published.
struct DebugTag {
  std::string channel;
  std::string design;
  std::optional<DebugZoneRect> zone;  // the job's board is the copy of this zone
  std::vector<DebugZoneRect> zones;   // the zones a zoned job routes
  int firstNet = 0;  // > 0: count only the nets from this number on (the zone nets of a zone copy)
};

class RoutingJob {
 public:
  std::string shortName = "N/A";
  std::string name;
  std::atomic<RoutingJobState> state{RoutingJobState::INVALID};
  RoutingStage stage = RoutingStage::IDLE;
  std::shared_ptr<board::facade::RoutingBoard> board;
  std::shared_ptr<settings::RouterSettings> routerSettings;
  std::shared_ptr<StoppableThread> thread = std::make_shared<StoppableThread>();
  RouterJobResourceUsage resourceUsage;
  PhaseMetrics resultPhaseMetrics;
  std::optional<std::chrono::steady_clock::time_point> timeoutAt;
  /// KiCadProject.narrowestTraceWidthUm() of the Java job (nullopt without a KiCad project).
  std::optional<double> kicadNarrowestTraceWidthUm;
  /// Debug view publication (no effect on routing).
  DebugTag debug;

  void setCurrentPass(int pass) { currentPass_ = pass; }
  int getCurrentPass() const { return currentPass_; }

  void logInfo(const std::string& message) const { logger::FRLogger::info("[" + shortName + "] " + message); }
  void logWarning(const std::string& message) const { logger::FRLogger::warn("[" + shortName + "] " + message); }
  void logError(const std::string& message, const std::exception* ex) const {
    logger::FRLogger::error("[" + shortName + "] " + message, ex);
  }
  void logDebug(const std::string& message) const { logger::FRLogger::debug("[" + shortName + "] " + message); }

 private:
  int currentPass_ = 0;
};

}  // namespace freerouting::core
