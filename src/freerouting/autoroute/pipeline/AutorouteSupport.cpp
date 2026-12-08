#include "freerouting/autoroute/pipeline/AutorouteSupport.hpp"

#include "freerouting/autoroute/RoutingFailureLog.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/drc/NetIncompletes.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <limits>
#include <mutex>
#include <thread>

namespace freerouting::autoroute::pipeline {

using board::model::items::DrillItem;
using board::model::items::Item;
using board::model::items::Pin;
using geometry::planar::FloatLine;
using geometry::planar::FloatPoint;

// ---------------------------------------------------------------- AutorouteAirlineCalculator

std::optional<FloatLine> AutorouteAirlineCalculator::calculateAirlineImpl(const std::vector<Item*>& fromItems,
                                                                          const std::vector<Item*>& toItems) {
  std::optional<FloatPoint> fromCorner;
  std::optional<FloatPoint> toCorner;
  double minDistance = std::numeric_limits<double>::max();
  for (Item* currentFromItem : fromItems) {
    auto* fromDrill = dynamic_cast<DrillItem*>(currentFromItem);
    if (fromDrill == nullptr) continue;
    FloatPoint currentFromCorner = fromDrill->getCenter()->toFloat();
    for (Item* currentToItem : toItems) {
      auto* toDrill = dynamic_cast<DrillItem*>(currentToItem);
      if (toDrill == nullptr) continue;
      FloatPoint currentToCorner = toDrill->getCenter()->toFloat();
      double currentDistance = currentFromCorner.distanceSquare(currentToCorner);
      if (currentDistance < minDistance) {
        minDistance = currentDistance;
        fromCorner = currentFromCorner;
        toCorner = currentToCorner;
      }
    }
  }
  if (!fromCorner || !toCorner) return std::nullopt;
  return FloatLine(*fromCorner, *toCorner);
}

// ---------------------------------------------------------------- AutorouteUnroutedReport

namespace {

void appendInlineReason(std::string& result, const std::optional<FailureReason>& reason) {
  if (!reason) return;
  result += " [";
  result += FailureReason::name(reason->type);
  if (!reason->description.empty()) {
    result += ": " + reason->description;
  }
  result += ']';
}

void appendHistogram(std::string& result, const std::map<FailureReason::FailureType, int>& counts) {
  bool first = true;
  for (const auto& [type, count] : counts) {
    if (!first) result += ", ";
    result += FailureReason::name(type);
    result += '=' + std::to_string(count);
    first = false;
  }
}

std::string describeItem(board::facade::RoutingBoard* board, Item* item) {
  if (auto* pin = dynamic_cast<Pin*>(item); pin != nullptr && board != nullptr) {
    auto* component = board->components.get(pin->getComponentId());
    if (component != nullptr) {
      const auto* componentPackage = component->getPackage();
      if (componentPackage != nullptr) {
        const auto* packagePin = componentPackage->getPin(pin->pinIndex);
        if (packagePin != nullptr) {
          return component->name + "-" + packagePin->name;
        }
      }
      return component->name + " (pin #" + std::to_string(pin->pinIndex) + ")";
    }
  }
  return item != nullptr ? item->toString() : "(unknown)";
}

std::string buildReport(board::facade::RoutingBoard* board, const RoutingFailureLog* failureLog,
                        const std::map<std::string, FailureReason>& netFailureReasons) {
  drc::DesignRulesChecker tempDrc(*board);
  tempDrc.calculateAllIncompletes();
  std::vector<drc::AirLine> airlines = tempDrc.getAllAirlines();
  if (airlines.empty()) {
    return "  (no unrouted connections found)";
  }
  // LinkedHashMap: nets in the order of their first airline.
  std::vector<std::string> netOrder;
  std::map<std::string, std::vector<const drc::AirLine*>> byNet;
  for (const auto& airline : airlines) {
    std::string netName = airline.net != nullptr ? airline.net->name : "(unknown net)";
    auto [it, inserted] = byNet.try_emplace(netName);
    if (inserted) netOrder.push_back(netName);
    it->second.push_back(&airline);
  }
  std::string result;
  for (const auto& netName : netOrder) {
    const auto& netAirlines = byNet[netName];
    int count = static_cast<int>(netAirlines.size());
    std::optional<FailureReason> netReason;
    if (auto it = netFailureReasons.find(netName); it != netFailureReasons.end()) netReason = it->second;
    bool hasItemLevelReason = false;
    if (failureLog != nullptr) {
      for (const auto* airline : netAirlines) {
        if (failureLog->resolveItemFailureReason(airline->fromItem, airline->toItem, &netName)) {
          hasItemLevelReason = true;
          break;
        }
      }
    }
    result += "  Net '" + netName + "' (" + std::to_string(count) + " unrouted connection" +
              (count == 1 ? "" : "s") + "):\n";
    for (const auto* airline : netAirlines) {
      result += "    - " + describeItem(board, airline->fromItem) + "  ->  " + describeItem(board, airline->toItem);
      if (hasItemLevelReason) {
        auto itemReason = failureLog->resolveItemFailureReason(airline->fromItem, airline->toItem, &netName);
        appendInlineReason(result, itemReason ? itemReason : netReason);
      }
      result += '\n';
    }
    if (netReason) {
      result += std::string("    Last failure reason (") + FailureReason::name(netReason->type) +
                "): " + netReason->description + '\n';
    }
    if (failureLog != nullptr) {
      auto histogram = failureLog->getNetFailureCounts(&netName);
      if (!histogram.empty()) {
        result += "    Failure histogram: ";
        appendHistogram(result, histogram);
        result += '\n';
      }
    }
  }
  // String.stripTrailing
  size_t end = result.size();
  while (end > 0 && std::isspace(static_cast<unsigned char>(result[end - 1]))) --end;
  result.resize(end);
  return result;
}

}  // namespace

std::string AutorouteUnroutedReport::build(board::facade::RoutingBoard* board) {
  const RoutingFailureLog* failureLog = board != nullptr ? board->failureLog.get() : nullptr;
  std::map<std::string, FailureReason> reasons;
  if (failureLog != nullptr) reasons = failureLog->getNetFailureReasons();
  return buildReport(board, failureLog, reasons);
}

std::string AutorouteUnroutedReport::build(board::facade::RoutingBoard* board,
                                           const std::map<std::string, FailureReason>& netFailureReasons) {
  return buildReport(board, nullptr, netFailureReasons);
}

// ---------------------------------------------------------------- AutorouteRuntimeMetrics

float AutorouteRuntimeMetrics::cpuSecondsSnapshot(const core::RoutingJob* job) {
  return job == nullptr ? 0.0F : job->resourceUsage.cpuTimeUsed;
}

float AutorouteRuntimeMetrics::allocatedMemoryMbSnapshot(const core::RoutingJob* job) {
  return job == nullptr ? 0.0F : job->resourceUsage.maxMemoryUsed;
}

float AutorouteRuntimeMetrics::peakHeapMbSnapshot(const core::RoutingJob* job) {
  return job == nullptr ? 0.0F : job->resourceUsage.peakMemoryUsed;
}

int64_t AutorouteRuntimeMetrics::currentThreadCpuNanos() {
#if defined(CLOCK_THREAD_CPUTIME_ID)
  timespec ts{};
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0) {
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
  }
#endif
  return -1;
}

float AutorouteRuntimeMetrics::currentThreadCpuSeconds() {
  int64_t nanos = currentThreadCpuNanos();
  return nanos < 0 ? -1.0F : static_cast<float>(nanos / 1.0e9);
}

std::string AutorouteRuntimeMetrics::formatOptionalMetric(float value, const char* format) {
  if (value < 0.0F) return "N/A";
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), format, static_cast<double>(value));
  return buffer;
}

// ---------------------------------------------------------------- PerformanceProfiler

namespace {

struct Invocation {
  std::string name;
  std::chrono::steady_clock::time_point startTime;
};

struct PassInfo {
  int passNo;
  int unroutedItems;
  int64_t durationMs;
  int ripupCost;
};

struct ConfigInfo {
  int viaCosts;
  int planeViaCosts;
  std::vector<double> preferredCosts;
  std::vector<double> againstCosts;
};

struct ProfilerState {
  std::mutex mutex;
  std::map<std::string, int64_t> timings;  // nanoseconds
  std::map<std::string, int64_t> counts;
  std::vector<PassInfo> passHistory;
  std::optional<ConfigInfo> configInfo;
};

ProfilerState& profilerState() {
  static ProfilerState state;
  return state;
}

std::vector<Invocation>& invocationStack() {
  thread_local std::vector<Invocation> stack;
  return stack;
}

std::string format(const char* fmt, auto... args) {
  char buffer[256];
  std::snprintf(buffer, sizeof(buffer), fmt, args...);
  return buffer;
}

}  // namespace

void PerformanceProfiler::start(const std::string& section) {
  invocationStack().push_back({section, std::chrono::steady_clock::now()});
}

void PerformanceProfiler::end(const std::string& section) {
  auto& stack = invocationStack();
  if (stack.empty()) return;
  Invocation invocation = stack.back();
  stack.pop_back();
  if (invocation.name == section) {
    int64_t duration =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - invocation.startTime)
            .count();
    auto& state = profilerState();
    std::lock_guard<std::mutex> lock(state.mutex);
    state.timings[section] += duration;
    state.counts[section] += 1;
  }
}

void PerformanceProfiler::recordPass(int passNo, int unroutedItems, int64_t durationMs, int ripupCost) {
  auto& state = profilerState();
  std::lock_guard<std::mutex> lock(state.mutex);
  state.passHistory.push_back({passNo, unroutedItems, durationMs, ripupCost});
}

void PerformanceProfiler::recordConfiguration(int viaCosts, int planeViaCosts, std::vector<double> preferredCosts,
                                              std::vector<double> againstCosts) {
  auto& state = profilerState();
  std::lock_guard<std::mutex> lock(state.mutex);
  state.configInfo = ConfigInfo{viaCosts, planeViaCosts, std::move(preferredCosts), std::move(againstCosts)};
}

void PerformanceProfiler::printResults() {
  using logger::FRLogger;
  auto& state = profilerState();
  std::lock_guard<std::mutex> lock(state.mutex);
  FRLogger::debug("=== Performance Profile ===");
  if (state.configInfo) {
    const auto& config = *state.configInfo;
    FRLogger::debug("=== Routing Parameters ===");
    FRLogger::debug(format("  Via Costs: %d, Plane Via Costs: %d", config.viaCosts, config.planeViaCosts));
    FRLogger::debug("  Layer Costs (Preferred / Against):");
    for (size_t i = 0; i < config.preferredCosts.size(); ++i) {
      FRLogger::debug(format("    Layer %d: %.1f / %.1f", static_cast<int>(i + 1), config.preferredCosts[i],
                             config.againstCosts[i]));
    }
    FRLogger::debug("");
  }
  std::vector<std::pair<std::string, int64_t>> sorted(state.timings.begin(), state.timings.end());
  std::stable_sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
  for (const auto& [section, nanos] : sorted) {
    long long totalMs = nanos / 1000000;
    long long count = state.counts[section];
    long long avgMs = count > 0 ? totalMs / count : 0;
    FRLogger::debug(format("  %-40s: %8lld ms total, %8lld calls, %6lld ms avg", section.c_str(), totalMs, count,
                           avgMs));
  }
  if (!state.passHistory.empty()) {
    FRLogger::debug("");
    FRLogger::debug("=== Pass History ===");
    std::stable_sort(state.passHistory.begin(), state.passHistory.end(),
                     [](const PassInfo& a, const PassInfo& b) { return a.passNo < b.passNo; });
    for (const auto& pass : state.passHistory) {
      FRLogger::debug(format("  Pass %-3d: %4d unrouted items, %8.2f s, %5d ripup cost", pass.passNo,
                             pass.unroutedItems, static_cast<double>(pass.durationMs) / 1000.0, pass.ripupCost));
    }
  }
  FRLogger::debug("===========================");
}

void PerformanceProfiler::reset() {
  auto& state = profilerState();
  std::lock_guard<std::mutex> lock(state.mutex);
  state.timings.clear();
  state.counts.clear();
}

}  // namespace freerouting::autoroute::pipeline
