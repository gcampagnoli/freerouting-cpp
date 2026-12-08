#pragma once
// Ports of app.freerouting.autoroute.pipeline.AutorouteAirlineCalculator (calculateAirline),
// AutorouteUnroutedReport and AutorouteRuntimeMetrics, plus app.freerouting.autoroute.PerformanceProfiler.

#include "freerouting/autoroute/FailureReason.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::core {
class RoutingJob;
}

namespace freerouting::autoroute::pipeline {

struct AutorouteAirlineCalculator {
  /// The shortest line between the drill items of the two collections; nullopt when Java would
  /// return a FloatLine with null corners.
  template <typename FromCollection, typename ToCollection>
  static std::optional<geometry::planar::FloatLine> calculateAirline(const FromCollection& fromItems,
                                                                     const ToCollection& toItems) {
    std::vector<board::model::items::Item*> from(fromItems.begin(), fromItems.end());
    std::vector<board::model::items::Item*> to(toItems.begin(), toItems.end());
    return calculateAirlineImpl(from, to);
  }

 private:
  static std::optional<geometry::planar::FloatLine> calculateAirlineImpl(
      const std::vector<board::model::items::Item*>& fromItems,
      const std::vector<board::model::items::Item*>& toItems);
};

struct AutorouteUnroutedReport {
  static std::string build(board::facade::RoutingBoard* board);
  static std::string build(board::facade::RoutingBoard* board,
                           const std::map<std::string, FailureReason>& netFailureReasons);
};

/// CPU and memory telemetry. Thread CPU time is measured; JVM allocation and heap figures have no
/// C++ counterpart and are reported as unavailable (-1, printed "N/A").
struct AutorouteRuntimeMetrics {
  static float cpuSecondsSnapshot(const core::RoutingJob* job);
  static float allocatedMemoryMbSnapshot(const core::RoutingJob* job);
  static float peakHeapMbSnapshot(const core::RoutingJob* job);
  static int64_t currentThreadCpuNanos();
  static float currentThreadCpuSeconds();
  static int64_t currentThreadAllocatedBytes() { return -1; }
  static float currentThreadAllocatedMb() { return -1.0F; }
  static float currentHeapUsageMb() { return -1.0F; }
  /// format is a printf format with one floating point conversion (Java String.format, Locale.US).
  static std::string formatOptionalMetric(float value, const char* format);
  static double nanosToMillis(int64_t nanos) { return static_cast<double>(nanos) / 1000000.0; }
};

class PerformanceProfiler {
 public:
  static void start(const std::string& section);
  static void end(const std::string& section);
  static void recordPass(int passNo, int unroutedItems, int64_t durationMs, int ripupCost);
  static void recordConfiguration(int viaCosts, int planeViaCosts, std::vector<double> preferredCosts,
                                  std::vector<double> againstCosts);
  static void printResults();
  static void reset();
};

}  // namespace freerouting::autoroute::pipeline
