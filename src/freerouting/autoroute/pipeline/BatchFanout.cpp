#include "freerouting/autoroute/pipeline/BatchFanout.hpp"

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/datastructures/IdGenerator.hpp"
#include "freerouting/datastructures/TimeLimit.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/ViaInfo.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <climits>
#include <cstdio>
#include <limits>

namespace freerouting::autoroute::pipeline {

using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using core::scoring::BoardStatistics;
using geometry::planar::FloatPoint;
using logger::FRLogger;

namespace {

int64_t currentTimeMillis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
      .count();
}

int64_t nanoTime() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

/// Parses one ISO-8601 duration component (Java Duration.parse accepts an optional sign; seconds
/// may have a fraction).
std::optional<double> parseNumber(const std::string& text, bool allowFraction) {
  if (text.empty()) return std::nullopt;
  size_t i = 0;
  if (text[0] == '+' || text[0] == '-') i = 1;
  bool digits = false;
  bool dot = false;
  for (; i < text.size(); i++) {
    if (std::isdigit(static_cast<unsigned char>(text[i]))) {
      digits = true;
    } else if (text[i] == '.' && allowFraction && !dot) {
      dot = true;
    } else {
      return std::nullopt;
    }
  }
  if (!digits) return std::nullopt;
  return std::stod(text);
}

std::vector<std::string> splitColon(const std::string& text) {
  // Java String.split(":") drops trailing empty strings.
  std::vector<std::string> parts;
  size_t start = 0;
  for (;;) {
    size_t pos = text.find(':', start);
    parts.push_back(text.substr(start, pos == std::string::npos ? std::string::npos : pos - start));
    if (pos == std::string::npos) break;
    start = pos + 1;
  }
  while (!parts.empty() && parts.back().empty()) parts.pop_back();
  return parts;
}

}  // namespace

std::optional<int64_t> parseTimespanString(const std::optional<std::string>& timespanString) {
  if (!timespanString) return std::nullopt;
  bool blank = std::all_of(timespanString->begin(), timespanString->end(),
                           [](char c) { return std::isspace(static_cast<unsigned char>(c)); });
  if (blank) return std::nullopt;
  std::vector<std::string> parts = splitColon(*timespanString);
  double hours = 0;
  double minutes = 0;
  double seconds = 0;
  if (parts.size() == 3) {
    auto h = parseNumber(parts[0], false);
    auto m = parseNumber(parts[1], false);
    auto s = parseNumber(parts[2], true);
    if (!h || !m || !s) return std::nullopt;
    hours = *h;
    minutes = *m;
    seconds = *s;
  } else if (parts.size() == 2) {
    auto m = parseNumber(parts[0], false);
    auto s = parseNumber(parts[1], true);
    if (!m || !s) return std::nullopt;
    minutes = *m;
    seconds = *s;
  } else if (parts.size() == 1) {
    auto s = parseNumber(parts[0], true);
    if (!s) return std::nullopt;
    seconds = *s;
  } else {
    return std::nullopt;  // "PT" alone does not parse
  }
  double total = hours * 3600.0 + minutes * 60.0 + seconds;
  return static_cast<int64_t>(std::floor(total));  // Duration.getSeconds floors
}

BatchFanout::EscapeStatistics BatchFanout::EscapeStatistics::fromBoardStatistics(const BoardStatistics& stats) {
  double percentage =
      stats.fanout.totalSmdPins > 0 ? (stats.fanout.escapedCount * 100.0) / stats.fanout.totalSmdPins : 0.0;
  return EscapeStatistics{stats.fanout.totalSmdPins, stats.fanout.escapedCount, percentage};
}

std::string BatchFanout::EscapeStatistics::toString() const {
  char buffer[96];
  std::snprintf(buffer, sizeof(buffer), "%d/%d (%.1f%%)", escapedCount, totalSmdPins, escapedPercentage);
  return buffer;
}

// ---------------------------------------------------------------- components and pins

struct BatchFanout::Component {
  struct PinEntry {
    Pin* boardPin;
    double distanceToComponentCenter;
    double distanceToClosestOnNet;
    int surroundingsDensity;
  };

  board::model::structure::Component* boardComponent;
  int smdPinCount = 0;
  std::vector<PinEntry> smdPins;  // sorted like the Java TreeSet
  FloatPoint gravityCenterOfSmdPins;
  std::string pinSortingOrder;

  Component(board::model::structure::Component* component, const std::vector<Pin*>& boardSmdPinList,
            std::string sortingOrder, RoutingBoard& routingBoard)
      : boardComponent(component), pinSortingOrder(std::move(sortingOrder)) {
    std::vector<Pin*> currentPinList;
    for (Pin* pin : boardSmdPinList) {
      if (pin->getComponentId() == component->id) currentPinList.push_back(pin);
    }
    double x = 0;
    double y = 0;
    for (Pin* pin : currentPinList) {
      FloatPoint point = pin->getCenter()->toFloat();
      x += point.x;
      y += point.y;
    }
    smdPinCount = static_cast<int>(currentPinList.size());
    if (smdPinCount > 0) {
      x /= smdPinCount;
      y /= smdPinCount;
    }
    gravityCenterOfSmdPins = FloatPoint(x, y);
    std::vector<Pin*> allPins = routingBoard.getPins();
    double resolution = routingBoard.communication->getResolution(board::model::structure::Unit::UM);
    double maxDist = 20000.0 * resolution;  // 20 mm in board units
    for (Pin* boardPin : currentPinList) {
      FloatPoint pinLocation = boardPin->getCenter()->toFloat();
      PinEntry entry{boardPin, pinLocation.distance(gravityCenterOfSmdPins), std::numeric_limits<double>::max(), 0};
      int netNumber = boardPin->netCount() > 0 ? boardPin->getNetNumber(0) : 0;
      if (netNumber > 0) {
        for (Pin* otherPin : allPins) {
          if (otherPin != boardPin && otherPin->containsNet(netNumber)) {
            double dist = pinLocation.distance(otherPin->getCenter()->toFloat());
            if (dist < entry.distanceToClosestOnNet) entry.distanceToClosestOnNet = dist;
          }
        }
      }
      for (Pin* otherPin : boardSmdPinList) {
        if (otherPin != boardPin && pinLocation.distance(otherPin->getCenter()->toFloat()) <= maxDist) {
          entry.surroundingsDensity++;
        }
      }
      // TreeSet insertion: elements comparing equal (same pin index) are dropped.
      bool duplicate = std::any_of(smdPins.begin(), smdPins.end(),
                                   [&](const PinEntry& existing) { return compare(existing, entry) == 0; });
      if (!duplicate) smdPins.push_back(entry);
    }
    std::sort(smdPins.begin(), smdPins.end(),
              [this](const PinEntry& a, const PinEntry& b) { return compare(a, b) < 0; });
  }

  int compare(const PinEntry& a, const PinEntry& b) const {
    int result = 0;
    auto sign = [](double delta) { return delta > 0 ? 1 : (delta < 0 ? -1 : 0); };
    if (pinSortingOrder == "inner_first") {
      result = sign(a.distanceToComponentCenter - b.distanceToComponentCenter);
    } else if (pinSortingOrder == "outer_first") {
      result = -sign(a.distanceToComponentCenter - b.distanceToComponentCenter);
    } else if (pinSortingOrder == "distanceToClosestOnNet") {
      result = sign(a.distanceToClosestOnNet - b.distanceToClosestOnNet);
    } else if (pinSortingOrder == "surroundingsDensity") {
      result = sign(static_cast<double>(b.surroundingsDensity - a.surroundingsDensity));  // densest first
    }
    if (result == 0) result = a.boardPin->pinIndex - b.boardPin->pinIndex;
    return result;
  }

  /// Java Component.compareTo: more SMD pins first, then by component id.
  static bool less(const Component& a, const Component& b) {
    if (a.smdPinCount != b.smdPinCount) return a.smdPinCount > b.smdPinCount;
    return a.boardComponent->id < b.boardComponent->id;
  }
};

// ---------------------------------------------------------------- BatchFanout

BatchFanout::BatchFanout(RoutingBoard& board, settings::RouterSettings& settings, core::StoppableThread* thread,
                         const std::set<Pin*>& bgaCommittedPins)
    : thread_(thread), routingBoard_(board), settings_(settings) {
  std::string sortingOrder =
      settings.fanout && settings.fanout->pinSortingOrder ? *settings.fanout->pinSortingOrder : "outer_first";
  std::vector<Pin*> boardSmdPinListWithNets;
  for (Pin* pin : routingBoard_.getSmdPins()) {
    if (pin->netCount() > 0 && !pin->hasIgnoredNets() && bgaCommittedPins.count(pin) == 0 &&
        !leftToPlaneRouting(routingBoard_, settings, *pin)) {
      boardSmdPinListWithNets.push_back(pin);
    }
  }
  for (int i = 1; i <= routingBoard_.components.count(); ++i) {
    auto component =
        std::make_shared<Component>(routingBoard_.components.get(i), boardSmdPinListWithNets, sortingOrder, routingBoard_);
    if (component->smdPinCount > 0) sortedComponents_.push_back(component);
  }
  std::sort(sortedComponents_.begin(), sortedComponents_.end(),
            [](const std::shared_ptr<Component>& a, const std::shared_ptr<Component>& b) {
              return Component::less(*a, *b);
            });
  int pinCount = 0;
  int alreadyConnected = 0;
  for (const auto& component : sortedComponents_) {
    pinCount += component->smdPinCount;
    for (const auto& pin : component->smdPins) {
      int netNumber = pin.boardPin->getNetNumber(0);
      if (pin.boardPin->getUnconnectedSet(netNumber).empty()) alreadyConnected++;
    }
  }
  totalSmdPinCount_ = pinCount;
  alreadyConnectedPinCount_ = alreadyConnected;
}

namespace {

bool isFinePitch(RoutingBoard& board, Pin& pin, int netNo) {
  rules::Net* net = board.rules->nets.get(netNo);
  if (net == nullptr || net->getNetClass() == nullptr) return true;
  const auto& viaRule = net->getNetClass()->getViaRule();
  if (viaRule == nullptr || viaRule->viaCount() == 0) return true;
  auto viaShape = viaRule->getVia(0)->getPadstack()->getShape(pin.firstLayer());
  if (viaShape == nullptr) return true;
  int layer = pin.firstLayer();
  double clearance = board.clearanceValue(pin.clearanceClassIndex(), pin.clearanceClassIndex(), layer);
  double limit = viaShape->maxWidth() + 2 * clearance;
  FloatPoint center = pin.getCenter()->toFloat();
  for (Pin* other : board.getPins()) {
    if (other != &pin && other->getComponentId() == pin.getComponentId() &&
        other->getCenter()->toFloat().distance(center) < limit) {
      return true;
    }
  }
  return false;
}

}  // namespace

bool BatchFanout::leftToPlaneRouting(RoutingBoard& board, const settings::RouterSettings& settings, Pin& pin) {
  if (!settings.autorouter || !settings.autorouter->planeAsPriority.value_or(false) || pin.netCount() != 1) {
    return false;
  }
  int netNo = pin.getNetNumber(0);
  bool powerPlane = false;
  for (auto* area : board.getConductionAreas()) {
    if (area->containsNet(netNo) && !board.layerStructure->layers[static_cast<size_t>(area->firstLayer())].isSignal) {
      powerPlane = true;
      break;
    }
  }
  return powerPlane && !isFinePitch(board, pin, netNo);
}

BatchFanout::FanoutRunSummary BatchFanout::fanoutBoard(RoutingBoard& board, settings::RouterSettings& settings,
                                                       core::StoppableThread* thread,
                                                       const FanoutProgressListener& progressListener,
                                                       const fanout::InfoLogger& infoLogger) {
  if (settings.usesDirectPinRouting()) {
    return DirectPinRouting::run(board, settings, thread);
  }
  bool fanoutEnabled = settings.getRunFanout();
  bool bgaEscapeEnabled = fanoutEnabled && (!settings.fanout || settings.fanout->bgaEscapeEnabled.value_or(true));
  std::set<Pin*> bgaCommittedPins;
  if (bgaEscapeEnabled && board.components.count() > 0) {
    try {
      std::vector<fanout::BgaEscapeDescriptor> bgas = fanout::BgaFootprintDetector::detect(board, &settings, infoLogger);
      for (const auto& bga : bgas) {
        if (thread != nullptr && thread->isStopRequested()) break;
        auto proposals = fanout::BgaEscapeSolver::solve(board, bga, infoLogger);
        if (proposals.empty()) continue;
        auto commitResult = fanout::BgaEscapeCommitter::commit(board, bga, proposals);
        bgaCommittedPins.insert(commitResult.committedPins.begin(), commitResult.committedPins.end());
        std::string committedMsg =
            "BGA escape committer: committed " + std::to_string(commitResult.pinsCommitted) + "/" +
            std::to_string(proposals.size()) + " escape routes for " + bga.component->name +
            (commitResult.drcRejections > 0 ? " (" + std::to_string(commitResult.drcRejections) + " rejected by DRC)"
                                            : "") +
            ".";
        FRLogger::info(committedMsg);
        if (infoLogger) infoLogger(committedMsg);
        if (progressListener) {
          auto stats = std::make_shared<BoardStatistics>(board, std::nullopt, false);
          EscapeStatistics escapeStats = EscapeStatistics::fromBoardStatistics(*stats);
          progressListener(FanoutPassStatus{0, 0, static_cast<int>(bga.pins.size()), 0, commitResult.pinsCommitted, 0,
                                            commitResult.drcRejections, commitResult.viasInserted,
                                            commitResult.viasInserted, 0, stats, true, escapeStats});
        }
      }
    } catch (const std::exception& ex) {
      std::string errMsg = std::string("BGA escape fanout pre-pass skipped due to error: ") + ex.what();
      FRLogger::warn(errMsg);
      if (infoLogger) infoLogger(errMsg);
    }
  }
  if (!bgaCommittedPins.empty()) {
    FRLogger::info("CPU fanout: bypassing " + std::to_string(bgaCommittedPins.size()) +
                   " already-escaped BGA pin(s) to prevent redundant passes and stubs.");
  }
  BatchFanout fanoutInstance(board, settings, thread, bgaCommittedPins);
  int64_t fanoutStart = currentTimeMillis();
  if (settings.fanout && settings.fanout->timeoutString) {
    auto timeoutSeconds = parseTimespanString(settings.fanout->timeoutString);
    if (timeoutSeconds) fanoutInstance.deadlineMs_ = fanoutStart + *timeoutSeconds * 1000;
  }
  int maxPasses = settings.fanout && settings.fanout->maxPasses ? *settings.fanout->maxPasses : 20;
  const int stagnationPassLimit = 3;
  int completedPasses = 0;
  int64_t previousBoardState = std::numeric_limits<int64_t>::min();
  int identicalPasses = 0;
  std::string lastBoardHash = board.getHash();
  for (int i = 0; i < maxPasses; ++i) {
    if (fanoutInstance.deadlineMs_ && currentTimeMillis() >= *fanoutInstance.deadlineMs_) {
      fanoutInstance.isTimedOut_ = true;
      FRLogger::info("Fanout stage timed out before starting pass #" + std::to_string(i + 1));
      break;
    }
    if (settings.fanout && settings.fanout->maxItems && *settings.fanout->maxItems > 0 &&
        fanoutInstance.totalItemsFanouted >= *settings.fanout->maxItems) {
      break;
    }
    int routedCount = fanoutInstance.fanoutPass(i, progressListener);
    completedPasses++;
    if (routedCount == 0) break;
    int64_t boardState = (static_cast<int64_t>(routedCount) << 32) ^ board.getViaCount();
    if (boardState == previousBoardState) {
      identicalPasses++;
      if (identicalPasses >= stagnationPassLimit) {
        FRLogger::info("Fanout stopped after " + std::to_string(completedPasses) + " passes: no progress for " +
                       std::to_string(stagnationPassLimit) + " consecutive passes.");
        break;
      }
    } else {
      identicalPasses = 0;
      previousBoardState = boardState;
    }
    if (fanoutInstance.isTimedOut_) break;
    std::string currentBoardHash = board.getHash();
    if (currentBoardHash == lastBoardHash) break;
    lastBoardHash = currentBoardHash;
  }
  BoardStatistics stats(board, std::nullopt, false);
  EscapeStatistics finalEscape = EscapeStatistics::fromBoardStatistics(stats);
  int64_t totalDurationMillis = std::max<int64_t>(0, currentTimeMillis() - fanoutStart);
  return FanoutRunSummary{completedPasses, totalDurationMillis, finalEscape, fanoutInstance.isTimedOut_};
}

int BatchFanout::fanoutPass(int passNo, const FanoutProgressListener& progressListener) {
  int64_t passStart = currentTimeMillis();
  int pinsToGo = totalSmdPinCount_;
  int routedCount = 0;
  int notRoutedCount = 0;
  int insertErrorCount = 0;
  const int viasBeforePass = routingBoard_.getViaCount();
  int ripupCosts = settings_.getStartRipupCosts() * (passNo + 1);
  int64_t baseMillisPerPin =
      settings_.fanout && settings_.fanout->maxMillisecondsPerPin ? *settings_.fanout->maxMillisecondsPerPin : 10000LL;
  bool ripupAllowed = !settings_.fanout || settings_.fanout->ripupAllowed.value_or(true);
  int effectiveRipupCosts = ripupAllowed ? ripupCosts : -1;
  throttlerLastUpdateMs_ = 0;
  auto progressStats = std::make_shared<BoardStatistics>(routingBoard_, std::nullopt, false);
  publishProgress(progressListener, passNo, ripupCosts, pinsToGo, routedCount, notRoutedCount, insertErrorCount, 0,
                  EscapeStatistics{totalSmdPinCount_, 0, 0.0}, false, passStart, progressStats);
  bool maxLimitReached = false;
  auto finishEarly = [&](int extraViasThisPass) {
    auto passStats = std::make_shared<BoardStatistics>(routingBoard_, std::nullopt, false);
    EscapeStatistics escapeStats = EscapeStatistics::fromBoardStatistics(*passStats);
    publishProgress(progressListener, passNo, ripupCosts, pinsToGo, routedCount, notRoutedCount, insertErrorCount,
                    extraViasThisPass, escapeStats, true, passStart, passStats);
    return routedCount;
  };
  for (const auto& currentComponent : sortedComponents_) {
    for (const auto& currentPin : currentComponent->smdPins) {
      Pin* boardPin = currentPin.boardPin;
      if (settings_.fanout && settings_.fanout->maxItems && *settings_.fanout->maxItems > 0 &&
          totalItemsFanouted >= *settings_.fanout->maxItems) {
        FRLogger::info("Max items limit reached (" + std::to_string(*settings_.fanout->maxItems) +
                       "). Stopping fanout.");
        maxLimitReached = true;
        break;
      }
      double maxMilliseconds = static_cast<double>(baseMillisPerPin) * (passNo + 1);
      const datastructures::TimeLimit timeLimit(static_cast<int>(std::min(maxMilliseconds, static_cast<double>(INT_MAX))));
      if (boardPin->hasIgnoredNets()) {
        --pinsToGo;
        continue;
      }
      std::string fullPinName = currentComponent->boardComponent->name + "-" + boardPin->name().value_or("null");
      int netNumber = boardPin->getNetNumber(0);
      rules::Net* net = routingBoard_.rules->nets.get(netNumber);
      if (net != nullptr) {
        rules::NetClass* netClass = net->getNetClass();
        rules::ViaRulePtr viaRule = netClass != nullptr ? netClass->getViaRule() : nullptr;
        const auto& viaRules = routingBoard_.rules->viaRules;
        bool hasBoardVias = !viaRules.empty() && viaRules.front()->viaCount() > 0;
        bool fallbackAllowed =
            settings_.fanout && settings_.fanout->fallbackToBoardVias.value_or(false) && hasBoardVias;
        bool canUseVias = (viaRule != nullptr && viaRule->viaCount() > 0) || fallbackAllowed;
        if (!canUseVias) {
          FRLogger::debug("BatchFanout: skipping pin " + fullPinName +
                          " because its net class has no vias defined and fallback is disabled/unavailable.");
          --pinsToGo;
          continue;
        }
      }
      int componentId = currentComponent->boardComponent->id;
      auto failed = failedPinGeneration_.find(boardPin->getId());
      std::optional<int> failedGeneration =
          failed != failedPinGeneration_.end() ? std::optional<int>(failed->second) : std::nullopt;
      int currentGeneration = componentGeneration_.count(componentId) > 0 ? componentGeneration_[componentId] : 0;
      if (!retryFanout(failedGeneration, currentGeneration)) {
        --pinsToGo;
        continue;
      }
      int maxItemIdBeforeFanout = routingBoard_.communication->idGenerator->maxGeneratedId();
      routingBoard_.startMarkingChangedArea();
      AutorouteAttemptResult currentResult =
          routingBoard_.fanout(*boardPin, settings_, effectiveRipupCosts, thread_, &timeLimit);
      if (currentResult.state == AutorouteAttemptState::ROUTED) {
        auto fanoutDrcRejection = BatchAutorouter::enforceStrictDrc(routingBoard_, netNumber, maxItemIdBeforeFanout);
        if (fanoutDrcRejection) currentResult = *fanoutDrcRejection;
      }
      switch (currentResult.state) {
        case AutorouteAttemptState::ROUTED:
          ++routedCount;
          totalItemsFanouted++;
          componentGeneration_[componentId] += 1;
          break;
        case AutorouteAttemptState::FAILED:
          ++notRoutedCount;
          totalItemsFanouted++;
          failedPinGeneration_[boardPin->getId()] = currentGeneration;
          break;
        case AutorouteAttemptState::INSERT_ERROR:
          ++insertErrorCount;
          totalItemsFanouted++;
          failedPinGeneration_[boardPin->getId()] = currentGeneration;
          break;
        default:
          break;
      }
      --pinsToGo;
      int extraViasThisPass = std::max(0, routingBoard_.getViaCount() - viasBeforePass);
      maybePublishProgress(progressListener, passNo, ripupCosts, pinsToGo, routedCount, notRoutedCount,
                           insertErrorCount, extraViasThisPass, false, passStart, progressStats);
      if (deadlineMs_ && currentTimeMillis() >= *deadlineMs_) {
        FRLogger::info("Fanout stage timed out.");
        isTimedOut_ = true;
        return finishEarly(extraViasThisPass);
      }
      if (thread_ != nullptr && thread_->isStopAutoRouterRequested()) {
        return finishEarly(extraViasThisPass);
      }
    }
    if (maxLimitReached) break;
  }
  int extraViasThisPass = std::max(0, routingBoard_.getViaCount() - viasBeforePass);
  extraViasTotal_ += extraViasThisPass;
  auto passStats = std::make_shared<BoardStatistics>(routingBoard_, std::nullopt, false);
  EscapeStatistics escapeStats = EscapeStatistics::fromBoardStatistics(*passStats);
  if (!progressListener) {
    char percentage[32];
    std::snprintf(percentage, sizeof(percentage), "%.1f", escapeStats.escapedPercentage);
    FRLogger::info("fanout pass: " + std::to_string(passNo + 1) + ", routed: " + std::to_string(routedCount) +
                   ", not routed: " + std::to_string(notRoutedCount) + ", errors: " + std::to_string(insertErrorCount) +
                   ", extra vias: +" + std::to_string(extraViasThisPass) + ", escaped SMD pins: " +
                   std::to_string(escapeStats.escapedCount) + "/" + std::to_string(escapeStats.totalSmdPins) + " (" +
                   percentage + "%)");
  }
  lastNotRoutedCount_ = notRoutedCount;
  publishProgress(progressListener, passNo, ripupCosts, pinsToGo, routedCount, notRoutedCount, insertErrorCount,
                  extraViasThisPass, escapeStats, true, passStart, passStats);
  return routedCount;
}

void BatchFanout::maybePublishProgress(const FanoutProgressListener& progressListener, int passNo, int ripupCosts,
                                       int pinsToGo, int routedCount, int notRoutedCount, int insertErrorCount,
                                       int extraViasThisPass, bool passCompleted, int64_t passStart,
                                       const std::shared_ptr<BoardStatistics>& progressStats) {
  // ProgressThrottler(1000).shouldUpdate()
  bool shouldUpdate = false;
  int64_t now = currentTimeMillis();
  if (throttlerLastUpdateMs_ == 0 || now - throttlerLastUpdateMs_ >= 1000) {
    throttlerLastUpdateMs_ = now;
    shouldUpdate = true;
  }
  if (passCompleted || shouldUpdate) {
    if (progressStats != nullptr) {
      progressStats->vias.totalCount = routingBoard_.getViaCount();
      progressStats->traces.totalCount = static_cast<int>(routingBoard_.getTraces().size());
    }
    publishProgress(progressListener, passNo, ripupCosts, pinsToGo, routedCount, notRoutedCount, insertErrorCount,
                    extraViasThisPass, EscapeStatistics{totalSmdPinCount_, 0, 0.0}, passCompleted, passStart,
                    progressStats);
  }
}

void BatchFanout::publishProgress(const FanoutProgressListener& progressListener, int passNo, int ripupCosts,
                                  int pinsToGo, int routedCount, int notRoutedCount, int insertErrorCount,
                                  int extraViasThisPass, const EscapeStatistics& escapeStatistics, bool passCompleted,
                                  int64_t passStart, const std::shared_ptr<BoardStatistics>& boardStatistics) {
  if (!progressListener) return;
  int64_t duration = std::max<int64_t>(0, currentTimeMillis() - passStart);
  progressListener(FanoutPassStatus{passNo + 1, ripupCosts, totalSmdPinCount_, pinsToGo, routedCount, notRoutedCount,
                                    insertErrorCount, extraViasThisPass, extraViasTotal_ + extraViasThisPass, duration,
                                    boardStatistics, passCompleted, escapeStatistics});
}

// ---------------------------------------------------------------- DirectPinRouting

int DirectPinRouting::fanoutItemLimit(const settings::RouterSettings& settings) {
  std::optional<int> configured = settings.fanout ? settings.fanout->maxItems : std::nullopt;
  return configured && *configured > 0 ? *configured : INT_MAX;
}

namespace {

bool stopped(core::StoppableThread* thread) {
  return thread != nullptr && (thread->isStopRequested() || thread->isStopAutoRouterRequested());
}

AutorouteAttemptResult routeOnLayer(RoutingBoard& board, settings::RouterSettings& settings,
                                    core::StoppableThread* thread, Pin& pin, int net, int layer, bool neck) {
  maze::AutorouteControl control(board, net, &settings);
  control.viasAllowed = false;
  control.ripupAllowed = false;
  control.removeUnconnectedVias = false;
  for (int i = 0; i < control.layerCount; i++) {
    control.layerActive[static_cast<size_t>(i)] = control.layerActive[static_cast<size_t>(i)] && i == layer;
  }
  if (!control.layerActive[static_cast<size_t>(layer)]) {
    return AutorouteAttemptResult(AutorouteAttemptState::FAILED, "Pin layer is inactive.",
                                  FailureReason(FailureReason::FailureType::LAYER_RESTRICTION_CONFLICT,
                                                "Pin layer is inactive for net #" + std::to_string(net) + "."));
  }
  if (neck) {
    int neckHalfWidth = maze::AutorouteControl::neckHalfWidth(board, settings);
    if (neckHalfWidth >= control.traceHalfWidth[static_cast<size_t>(layer)]) {
      return AutorouteAttemptResult(AutorouteAttemptState::FAILED, "Neck width is not narrower than the class width.",
                                    FailureReason(FailureReason::FailureType::TRACE_WIDTH_TOO_WIDE,
                                                  "Neck width is not narrower than the net class trace width."));
    }
    int compensation = control.compensatedTraceHalfWidth[static_cast<size_t>(layer)] -
                       control.traceHalfWidth[static_cast<size_t>(layer)];
    control.traceHalfWidth[static_cast<size_t>(layer)] = neckHalfWidth;
    control.compensatedTraceHalfWidth[static_cast<size_t>(layer)] = neckHalfWidth + compensation;
  }
  int64_t perPinMs =
      settings.fanout && settings.fanout->maxMillisecondsPerPin ? *settings.fanout->maxMillisecondsPerPin : 1000LL;
  datastructures::TimeLimit timeLimit(static_cast<int>(std::min<int64_t>(perPinMs, INT_MAX)));
  maze::AutorouteEngine* engine =
      board.initAutoroute(net, control.traceClearanceClassIndex, thread, &timeLimit, false);
  ItemSet ripped;
  return engine->autorouteConnection(pin.getConnectedSet(net), pin.getUnconnectedSet(net), control, ripped, nullptr);
}

}  // namespace

BatchFanout::FanoutRunSummary DirectPinRouting::run(RoutingBoard& board, settings::RouterSettings& settings,
                                                    core::StoppableThread* thread) {
  if (!settings.getRunRouter()) {
    throw std::invalid_argument("direct_first requires the autorouter stage");
  }
  int64_t started = currentTimeMillis();
  std::vector<Pin*> pins;
  for (Pin* pin : board.getSmdPins()) {
    if (pin->netCount() == 1 && !pin->hasIgnoredNets()) pins.push_back(pin);
  }
  std::stable_sort(pins.begin(), pins.end(), [](Pin* a, Pin* b) {
    if (a->getComponentId() != b->getComponentId()) return a->getComponentId() < b->getComponentId();
    return a->pinIndex < b->pinIndex;
  });
  std::vector<std::pair<int, board::model::structure::FixedState>> fixed;
  for (Item* item : board.getItems()) {
    bool copper = dynamic_cast<board::model::items::Trace*>(item) != nullptr ||
                  dynamic_cast<board::model::items::Via*>(item) != nullptr;
    if (copper && !board::model::structure::isFix(item->getFixedState())) {
      fixed.emplace_back(item->getId(), item->getFixedState());
      item->setFixedState(board::model::structure::FixedState::SYSTEM_FIXED);
    }
  }
  int attempts = 0;
  int routed = 0;
  int deferred = 0;
  int maxItems = fanoutItemLimit(settings);
  bool fanoutDisabled = settings.fanout && settings.fanout->maxPasses && *settings.fanout->maxPasses <= 0;
  auto restore = [&]() {
    board.clearTransientAutorouteState();
    std::map<int, Item*> itemsById;
    for (Item* item : board.getItems()) itemsById.emplace(item->getId(), item);
    for (const auto& [id, state] : fixed) {
      auto it = itemsById.find(id);
      if (it != itemsById.end()) it->second->setFixedState(state);
    }
  };
  try {
    for (Pin* pin : pins) {
      if (stopped(thread) || attempts >= maxItems || fanoutDisabled) break;
      int net = pin->getNetNumber(0);
      int layer = pin->firstLayer();
      ItemSet source = pin->getConnectedSet(net);
      ItemSet destinations = pin->getUnconnectedSet(net);
      bool touchesPlane = std::any_of(source.begin(), source.end(), [](Item* item) {
        return dynamic_cast<board::model::items::ConductionArea*>(item) != nullptr;
      });
      bool onLayer = std::any_of(destinations.begin(), destinations.end(), [layer](Item* item) {
        return item->firstLayer() <= layer && item->lastLayer() >= layer;
      });
      if (destinations.empty() || touchesPlane || !onLayer) continue;
      attempts++;
      AutorouteAttemptResult result = routeOnLayer(board, settings, thread, *pin, net, layer, false);
      if (result.state != AutorouteAttemptState::ROUTED && settings.getNeckWidthUm() > 0 && !stopped(thread)) {
        result = routeOnLayer(board, settings, thread, *pin, net, layer, true);
      }
      if (result.state == AutorouteAttemptState::ROUTED) {
        routed++;
      } else {
        deferred++;
      }
    }
  } catch (...) {
    restore();
    throw;
  }
  restore();
  BoardStatistics stats(board);
  FRLogger::info("Direct pin routing: " + std::to_string(routed) + " complete surface connections, " +
                 std::to_string(deferred) + " deferred.");
  return BatchFanout::FanoutRunSummary{1, currentTimeMillis() - started,
                                       BatchFanout::EscapeStatistics::fromBoardStatistics(stats), false};
}

}  // namespace freerouting::autoroute::pipeline
