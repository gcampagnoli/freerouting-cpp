// Port of the board dependent parts of app.freerouting.settings.RouterSettings
// (applyBoardSpecificOptimizations*, applyNetClassExclusions, resolveNetClasses, validate*) and of
// applyNewValuesFrom, which uses app.freerouting.util.ReflectionUtil.copyFields in Java.
//
// copyFields semantics reproduced here:
//  - a source field that is null is skipped;
//  - boxed scalars and strings are copied;
//  - primitive / String arrays and collections are copied as a whole;
//  - object arrays (layers) are merged element by element (see copyLayers);
//  - nested settings objects are created in the target when missing and merged recursively;
//  - enum fields are never copied: Java recurses into the enum constant, whose fields are all
//    private, so nothing changes; when the target field is null the instantiation of the enum
//    fails and "Error copying fields" is logged.
// The property change events fired by Java are not ported.

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/io/KiCadNetClassNames.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <thread>

namespace freerouting::settings {

using logger = freerouting::logger::FRLogger;

namespace {

int availableProcessorsCount() {
  unsigned n = std::thread::hardware_concurrency();
  return n == 0 ? 1 : static_cast<int>(n);
}

int defaultMaxThreadsCount() { return std::max(1, availableProcessorsCount() - 1); }

// ---- ReflectionUtil.copyFields -------------------------------------------------------------

template <typename T>
void copyScalar(const std::optional<T>& source, std::optional<T>& target, int& changed) {
  if (!source) {
    return;
  }
  if (!target || !(*target == *source)) {
    target = source;
    changed++;
  }
}

/// Arrays of primitives / Strings and collections: copied as a whole.
template <typename T>
void copyWhole(const std::optional<T>& source, std::optional<T>& target, int& changed) {
  if (!source) {
    return;
  }
  target = source;
  changed++;
}

template <typename E>
void copyEnum(const std::optional<E>& source, std::optional<E>& target) {
  if (source && !target) {
    logger::error("Error copying fields", nullptr);
  }
}

int copyLayer(const LayerSettings& s, LayerSettings& t) {
  int changed = 0;
  copyScalar(s.routable, t.routable, changed);
  copyScalar(s.preferredDirectionHorizontal, t.preferredDirectionHorizontal, changed);
  copyScalar(s.bendCost, t.bendCost, changed);
  copyScalar(s.preferredDirectionTraceCost, t.preferredDirectionTraceCost, changed);
  copyScalar(s.undesiredDirectionTraceCost, t.undesiredDirectionTraceCost, changed);
  return changed;
}

void copyLayers(const std::optional<std::vector<std::optional<LayerSettings>>>& source,
                std::optional<std::vector<std::optional<LayerSettings>>>& target, int& changed) {
  if (!source) {
    return;
  }
  const auto& src = *source;
  size_t targetLength = target ? target->size() : 0;
  if (target && targetLength >= src.size()) {
    for (size_t i = 0; i < src.size(); i++) {
      if (src[i]) {
        if (!(*target)[i]) {
          (*target)[i].emplace();
        }
        copyLayer(*src[i], *(*target)[i]);
      }
    }
  } else {
    std::vector<std::optional<LayerSettings>> fresh(src.size());
    for (size_t i = 0; i < src.size(); i++) {
      if (src[i]) {
        fresh[i].emplace();
        copyLayer(*src[i], *fresh[i]);
      }
    }
    target = std::move(fresh);
  }
  changed += static_cast<int>(src.size());
}

int copyCost(const RoutingCostSettings& s, RoutingCostSettings& t) {
  int c = 0;
  copyWhole(s.preferredDirectionTraceCost, t.preferredDirectionTraceCost, c);
  copyWhole(s.undesiredDirectionTraceCost, t.undesiredDirectionTraceCost, c);
  copyScalar(s.defaultPreferredDirectionTraceCost, t.defaultPreferredDirectionTraceCost, c);
  copyScalar(s.defaultUndesiredDirectionTraceCost, t.defaultUndesiredDirectionTraceCost, c);
  copyScalar(s.viaCosts, t.viaCosts, c);
  copyScalar(s.planeViaCosts, t.planeViaCosts, c);
  copyScalar(s.startRipupCosts, t.startRipupCosts, c);
  copyScalar(s.defaultBendCost, t.defaultBendCost, c);
  copyScalar(s.unroutedNetPenalty, t.unroutedNetPenalty, c);
  copyScalar(s.clearanceViolationPenalty, t.clearanceViolationPenalty, c);
  copyScalar(s.bendPenalty, t.bendPenalty, c);
  return c;
}

int copyRouterScore(const RouterScoreSettings& s, RouterScoreSettings& t) {
  int c = 0;
  copyEnum(s.version, t.version);
  copyScalar(s.unroutedConnectionWeight, t.unroutedConnectionWeight, c);
  copyScalar(s.unroutedFreeFraction, t.unroutedFreeFraction, c);
  copyScalar(s.unroutedFirstHalfWeight, t.unroutedFirstHalfWeight, c);
  copyScalar(s.unroutedSecondHalfWeight, t.unroutedSecondHalfWeight, c);
  copyScalar(s.clearanceViolationCountWeight, t.clearanceViolationCountWeight, c);
  copyScalar(s.clearanceViolationDepthWeight, t.clearanceViolationDepthWeight, c);
  copyScalar(s.clearanceViolationDepthScale, t.clearanceViolationDepthScale, c);
  return c;
}

int copyOptimizerScore(const OptimizerScoreSettings& s, OptimizerScoreSettings& t) {
  int c = 0;
  copyEnum(s.version, t.version);
  copyScalar(s.excessWireLengthWeight, t.excessWireLengthWeight, c);
  copyScalar(s.excessViaWeight, t.excessViaWeight, c);
  copyScalar(s.excessBendWeight, t.excessBendWeight, c);
  copyScalar(s.lengthFloor, t.lengthFloor, c);
  copyScalar(s.difficultyScaleFloor, t.difficultyScaleFloor, c);
  return c;
}

int copyAutorouter(const AutorouterSettings& s, AutorouterSettings& t) {
  int c = 0;
  copyScalar(s.enabled, t.enabled, c);
  copyScalar(s.algorithm, t.algorithm, c);
  copyScalar(s.maxPasses, t.maxPasses, c);
  copyScalar(s.stagnationPassLimit, t.stagnationPassLimit, c);
  copyScalar(s.maxItems, t.maxItems, c);
  copyScalar(s.maxThreads, t.maxThreads, c);
  copyScalar(s.saveIntermediateStages, t.saveIntermediateStages, c);
  copyWhole(s.ignoreNetClasses, t.ignoreNetClasses, c);
  copyWhole(s.priorityNetClasses, t.priorityNetClasses, c);
  copyScalar(s.priorityViaCosts, t.priorityViaCosts, c);
  copyScalar(s.startNecked, t.startNecked, c);
  copyScalar(s.fallbackStrategies, t.fallbackStrategies, c);
  copyScalar(s.exploreFallbackStrategies, t.exploreFallbackStrategies, c);
  copyScalar(s.smdNetViaCostFactor, t.smdNetViaCostFactor, c);
  copyScalar(s.residualRepairMaxOpen, t.residualRepairMaxOpen, c);
  copyScalar(s.explorePatience, t.explorePatience, c);
  copyScalar(s.itemOrderSeed, t.itemOrderSeed, c);
  copyScalar(s.planeAsPriority, t.planeAsPriority, c);
  copyScalar(s.planeShareGapUm, t.planeShareGapUm, c);
  copyScalar(s.viaInPad, t.viaInPad, c);
  copyScalar(s.viaTouchingPad, t.viaTouchingPad, c);
  copyScalar(s.viaCentreOfGravity, t.viaCentreOfGravity, c);
  copyScalar(s.fanoutViaPadGap, t.fanoutViaPadGap, c);
  copyScalar(s.ballEscapeOrder, t.ballEscapeOrder, c);
  copyScalar(s.exitStubs, t.exitStubs, c);
  copyScalar(s.zoned, t.zoned, c);
  copyScalar(s.zonedPersistence, t.zonedPersistence, c);
  copyScalar(s.zonedMinConnections, t.zonedMinConnections, c);
  copyScalar(s.preferInnerPlanes, t.preferInnerPlanes, c);
  return c;
}

int copyOptimizer(const OptimizerSettings& s, OptimizerSettings& t) {
  int c = 0;
  copyScalar(s.enabled, t.enabled, c);
  copyScalar(s.algorithm, t.algorithm, c);
  copyScalar(s.maxPasses, t.maxPasses, c);
  copyScalar(s.maxItems, t.maxItems, c);
  copyScalar(s.maxThreads, t.maxThreads, c);
  copyEnum(s.patience, t.patience);
  copyScalar(s.optimizationImprovementThreshold, t.optimizationImprovementThreshold, c);
  copyScalar(s.enablePreflightGuards, t.enablePreflightGuards, c);
  copyScalar(s.maxConsecutiveFailures, t.maxConsecutiveFailures, c);
  copyScalar(s.maxConsecutiveFailuresPass1, t.maxConsecutiveFailuresPass1, c);
  copyScalar(s.additionalRipupCostFactorAtStart, t.additionalRipupCostFactorAtStart, c);
  copyScalar(s.keepIncreasedRipupCosts, t.keepIncreasedRipupCosts, c);
  copyScalar(s.viaNudgeEnabled, t.viaNudgeEnabled, c);
  copyScalar(s.stepSlideEnabled, t.stepSlideEnabled, c);
  copyScalar(s.traceRipupCostFactor, t.traceRipupCostFactor, c);
  copyScalar(s.maxAutoroutePasses, t.maxAutoroutePasses, c);
  copyScalar(s.timeoutString, t.timeoutString, c);
  return c;
}

int copyFanout(const FanoutSettings& s, FanoutSettings& t) {
  int c = 0;
  copyScalar(s.enabled, t.enabled, c);
  copyScalar(s.maxPasses, t.maxPasses, c);
  copyScalar(s.maxItems, t.maxItems, c);
  copyScalar(s.maxMillisecondsPerPin, t.maxMillisecondsPerPin, c);
  copyScalar(s.ripupAllowed, t.ripupAllowed, c);
  copyScalar(s.minEscapeLengthMm, t.minEscapeLengthMm, c);
  copyScalar(s.maxEscapeLengthMm, t.maxEscapeLengthMm, c);
  copyScalar(s.startViaDiameterMm, t.startViaDiameterMm, c);
  copyScalar(s.endViaDiameterMm, t.endViaDiameterMm, c);
  copyScalar(s.pinSortingOrder, t.pinSortingOrder, c);
  copyScalar(s.fallbackToBoardVias, t.fallbackToBoardVias, c);
  copyScalar(s.retryWithoutEscapeWindow, t.retryWithoutEscapeWindow, c);
  copyScalar(s.strategy, t.strategy, c);
  copyScalar(s.twoLayerBga, t.twoLayerBga, c);
  copyScalar(s.timeoutString, t.timeoutString, c);
  copyScalar(s.bgaEscapeEnabled, t.bgaEscapeEnabled, c);
  copyScalar(s.bgaEscapeMinPins, t.bgaEscapeMinPins, c);
  return c;
}

template <typename T, typename F>
void copyNested(const std::optional<T>& source, std::optional<T>& target, int& changed, F copy) {
  if (!source) {
    return;
  }
  if (!target) {
    target.emplace();
  }
  changed += copy(*source, *target);
}

// ---- formatting helpers ----------------------------------------------------------------------

std::string fmt(const std::optional<bool>& v) { return v ? (*v ? "true" : "false") : "null"; }
std::string fmt(const std::optional<double>& v) { return v ? javaDoubleToString(*v) : "null"; }

std::string javaTrim(const std::string& s) {
  size_t b = 0;
  size_t e = s.size();
  while (b < e && static_cast<unsigned char>(s[b]) <= ' ') b++;
  while (e > b && static_cast<unsigned char>(s[e - 1]) <= ' ') e--;
  return s.substr(b, e - b);
}

bool javaIsBlank(const std::string& s) {
  return std::all_of(s.begin(), s.end(), [](char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v' || (c >= 0x1C && c <= 0x1F);
  });
}

rules::NetClass* findNetClass(rules::BoardRules& rules, const std::string& name) {
  if (io::KiCadNetClassNames::isKiCadDefaultNetClassName(name)) {
    return rules.getDefaultNetClass();
  }
  for (int i = 0; i < rules.netClasses.count(); i++) {
    if (javaEqualsIgnoreCase(rules.netClasses.get(i)->getName(), name)) {
      return rules.netClasses.get(i);
    }
  }
  return nullptr;
}

}  // namespace

int RouterSettings::applyNewValuesFrom(const RouterSettings& s) {
  int c = 0;
  copyNested(s.autorouter, autorouter, c, copyAutorouter);
  copyNested(s.fanout, fanout, c, copyFanout);
  copyScalar(s.copperToEdgeClearanceUm, copperToEdgeClearanceUm, c);
  copyScalar(s.holeClearanceUm, holeClearanceUm, c);
  copyScalar(s.holeToHoleUm, holeToHoleUm, c);
  copyScalar(s.clearanceToleranceUm, clearanceToleranceUm, c);
  copyScalar(s.drcEpsilonUm, drcEpsilonUm, c);
  copyWhole(s.planeNets, planeNets, c);
  copyScalar(s.planeAsObstacle, planeAsObstacle, c);
  copyScalar(s.meanderMinAmplitudeMm, meanderMinAmplitudeMm, c);
  copyScalar(s.meanderMaxAmplitudeMm, meanderMaxAmplitudeMm, c);
  copyScalar(s.meanderSpacingMm, meanderSpacingMm, c);
  copyScalar(s.meanderCornerStyle, meanderCornerStyle, c);
  copyScalar(s.meanderRadiusPercentage, meanderRadiusPercentage, c);
  copyScalar(s.meanderSingleSided, meanderSingleSided, c);
  copyScalar(s.neckWidthUm, neckWidthUm, c);
  copyScalar(s.exactCopper, exactCopper, c);
  copyScalar(s.strictDrc, strictDrc, c);
  copyScalar(s.fixKicadFootprints, fixKicadFootprints, c);
  copyScalar(s.jobTimeoutString, jobTimeoutString, c);
  copyLayers(s.layers, layers, c);
  copyWhole(s.validationWarnings, validationWarnings, c);
  copyScalar(s.tracePullTightAccuracy, tracePullTightAccuracy, c);
  copyScalar(s.viasAllowed, viasAllowed, c);
  copyScalar(s.automaticNeckdown, automaticNeckdown, c);
  copyNested(s.optimizer, optimizer, c, copyOptimizer);
  copyNested(s.scoring, scoring, c, copyCost);
  copyNested(s.routerScoring, routerScoring, c, copyRouterScore);
  copyNested(s.optimizerScoring, optimizerScoring, c, copyOptimizerScore);
  copyScalar(s.maxThreads, maxThreads, c);
  copyScalar(s.resultJsonPath, resultJsonPath, c);
  copyScalar(s.boardSpecificTraceCostsApplied, boardSpecificTraceCostsApplied, c);
  return c;
}

void RouterSettings::applyBoardSpecificOptimizationsIfNeeded(board::facade::RoutingBoard* board) {
  if (board == nullptr) {
    return;
  }
  int boardLayerCount = board->getLayerCount();
  if (getLayerCount() != boardLayerCount || !boardSpecificTraceCostsApplied.value_or(false)) {
    applyBoardSpecificOptimizations(*board);
  }
}

void RouterSettings::applyBoardSpecificOptimizations(board::facade::RoutingBoard& board) {
  double horizontalWidth = board.boundingBox->width();
  double verticalWidth = board.boundingBox->height();
  int layerCount = board.getLayerCount();
  std::vector<std::optional<bool>> originalRoutable(static_cast<size_t>(layerCount));
  std::vector<std::optional<double>> originalBendCost(static_cast<size_t>(layerCount));
  std::vector<std::optional<bool>> originalPrefHoriz(static_cast<size_t>(layerCount));
  if (layers) {
    for (int i = 0; i < std::min(static_cast<int>(layers->size()), layerCount); i++) {
      if ((*layers)[i]) {
        originalRoutable[i] = (*layers)[i]->routable;
        originalBendCost[i] = (*layers)[i]->bendCost;
        originalPrefHoriz[i] = (*layers)[i]->preferredDirectionHorizontal;
      }
    }
  }
  if (!scoring) {
    scoring.emplace();
  }
  const std::optional<std::vector<double>> originalPrefCost = scoring->preferredDirectionTraceCost;
  const std::optional<std::vector<double>> originalUndesiredCost = scoring->undesiredDirectionTraceCost;
  const double horizontalAddCostsAgainstPreferredDir =
      0.1 * static_cast<double>(javaRound(10 * horizontalWidth / verticalWidth));
  const double verticalAddCostsAgainstPreferredDir =
      0.1 * static_cast<double>(javaRound(10 * verticalWidth / horizontalWidth));
  if (!layers || static_cast<int>(layers->size()) != layerCount) {
    boardSpecificTraceCostsApplied = false;
    auto oldLayers = layers;
    layers.emplace(static_cast<size_t>(layerCount));
    for (int i = 0; i < layerCount; i++) {
      if (oldLayers && i < static_cast<int>(oldLayers->size()) && (*oldLayers)[i]) {
        (*layers)[i] = (*oldLayers)[i];
      } else {
        (*layers)[i].emplace();
      }
    }
  } else {
    for (int i = 0; i < layerCount; i++) {
      if (!(*layers)[i]) {
        (*layers)[i].emplace();
      }
    }
  }
  if (!scoring->preferredDirectionTraceCost ||
      static_cast<int>(scoring->preferredDirectionTraceCost->size()) != layerCount) {
    scoring->preferredDirectionTraceCost.emplace(static_cast<size_t>(layerCount), 0.0);
    boardSpecificTraceCostsApplied = false;
  }
  if (!scoring->undesiredDirectionTraceCost ||
      static_cast<int>(scoring->undesiredDirectionTraceCost->size()) != layerCount) {
    scoring->undesiredDirectionTraceCost.emplace(static_cast<size_t>(layerCount), 0.0);
    boardSpecificTraceCostsApplied = false;
  }
  if (!scoring->defaultPreferredDirectionTraceCost) {
    scoring->defaultPreferredDirectionTraceCost = 1.0;
  }
  if (!scoring->defaultUndesiredDirectionTraceCost) {
    scoring->defaultUndesiredDirectionTraceCost = 1.0;
  }
  auto& pref = *scoring->preferredDirectionTraceCost;
  auto& undesired = *scoring->undesiredDirectionTraceCost;
  bool currentPreferredDirectionIsHorizontal = horizontalWidth < verticalWidth;
  bool initializeTraceCosts = !boardSpecificTraceCostsApplied.value_or(false);
  for (int i = 0; i < layerCount; i++) {
    LayerSettings& layer = *(*layers)[i];
    bool isSignal = board.layerStructure->layers[static_cast<size_t>(i)].isSignal;
    if (isSignal) {
      currentPreferredDirectionIsHorizontal = !currentPreferredDirectionIsHorizontal;
    }
    bool isInnerLayer = i > 0 && i < layerCount - 1;
    if (!isSignal && isInnerLayer) {
      layer.routable = false;
    } else if (!layer.routable) {
      layer.routable = true;
    }
    if (!layer.bendCost) {
      layer.bendCost = scoring->defaultBendCost ? *scoring->defaultBendCost : 0.0;
    }
    if (!layer.preferredDirectionHorizontal) {
      layer.preferredDirectionHorizontal = currentPreferredDirectionIsHorizontal;
    }
    if (layer.preferredDirectionTraceCost) {
      pref[i] = *layer.preferredDirectionTraceCost;
    } else if (initializeTraceCosts) {
      pref[i] = *scoring->defaultPreferredDirectionTraceCost;
    }
    if (layer.undesiredDirectionTraceCost) {
      undesired[i] = *layer.undesiredDirectionTraceCost;
    } else if (initializeTraceCosts) {
      undesired[i] = *scoring->defaultUndesiredDirectionTraceCost;
      bool isPrefHoriz = layer.preferredDirectionHorizontal ? *layer.preferredDirectionHorizontal
                                                            : currentPreferredDirectionIsHorizontal;
      if (isPrefHoriz) {
        undesired[i] += horizontalAddCostsAgainstPreferredDir;
      } else {
        undesired[i] += verticalAddCostsAgainstPreferredDir;
      }
    }
  }
  if (initializeTraceCosts) {
    int signalLayerCount = board.layerStructure->signalLayerCount();
    if (signalLayerCount > 2) {
      double outerAddCosts = 0.2 * signalLayerCount;
      LayerSettings& first = *(*layers)[0];
      LayerSettings& last = *(*layers)[static_cast<size_t>(layerCount - 1)];
      if (!first.preferredDirectionTraceCost) {
        pref[0] += outerAddCosts;
      }
      if (!last.preferredDirectionTraceCost) {
        pref[static_cast<size_t>(layerCount - 1)] += outerAddCosts;
      }
      if (!first.undesiredDirectionTraceCost) {
        undesired[0] += outerAddCosts;
      }
      if (!last.undesiredDirectionTraceCost) {
        undesired[static_cast<size_t>(layerCount - 1)] += outerAddCosts;
      }
    }
    boardSpecificTraceCostsApplied = true;
  }
  std::string summary = "applyBoardSpecificOptimizations changed parameters:";
  bool changed = false;
  for (int i = 0; i < layerCount; i++) {
    const LayerSettings& layer = *(*layers)[i];
    std::string layerChanges;
    if (originalRoutable[i] != layer.routable) {
      layerChanges += " routable: " + fmt(originalRoutable[i]) + " -> " + fmt(layer.routable) + ";";
    }
    if (originalBendCost[i] != layer.bendCost) {
      layerChanges += " bendCost: " + fmt(originalBendCost[i]) + " -> " + fmt(layer.bendCost) + ";";
    }
    if (originalPrefHoriz[i] != layer.preferredDirectionHorizontal) {
      layerChanges += " preferredDirectionHorizontal: " + fmt(originalPrefHoriz[i]) + " -> " +
                      fmt(layer.preferredDirectionHorizontal) + ";";
    }
    double oldPrefCost =
        originalPrefCost && i < static_cast<int>(originalPrefCost->size()) ? (*originalPrefCost)[i] : 0.0;
    if (oldPrefCost != pref[i]) {
      layerChanges += " preferredDirectionTraceCost: " + javaDoubleToString(oldPrefCost) + " -> " +
                      javaDoubleToString(pref[i]) + ";";
    }
    double oldUndesiredCost = originalUndesiredCost && i < static_cast<int>(originalUndesiredCost->size())
                                  ? (*originalUndesiredCost)[i]
                                  : 0.0;
    if (oldUndesiredCost != undesired[i]) {
      layerChanges += " undesiredDirectionTraceCost: " + javaDoubleToString(oldUndesiredCost) + " -> " +
                      javaDoubleToString(undesired[i]) + ";";
    }
    if (!layerChanges.empty()) {
      summary += "\n  Layer " + std::to_string(i) + ":" + layerChanges;
      changed = true;
    }
  }
  if (changed) {
    logger::debug(summary);
  }
}

std::vector<rules::NetClass*> RouterSettings::resolveNetClasses(rules::BoardRules& rules,
                                                                const std::optional<std::vector<std::string>>& listed,
                                                                std::vector<std::string>* unknown) {
  std::vector<std::string> names;
  if (!listed) {
    return {};
  }
  for (const std::string& name : *listed) {
    if (!javaIsBlank(name)) {
      names.push_back(javaTrim(name));
    }
  }
  std::vector<rules::NetClass*> result;
  for (size_t i = 0; i < names.size(); i++) {
    rules::NetClass* netClass = findNetClass(rules, names[i]);
    std::string joined = names[i];
    size_t start = i;
    for (size_t j = i + 1; netClass == nullptr && j < names.size(); j++) {
      joined += ',' + names[j];
      netClass = findNetClass(rules, joined);
      if (netClass != nullptr) {
        i = j;
      }
    }
    if (netClass != nullptr) {
      result.push_back(netClass);
    } else if (unknown != nullptr) {
      unknown->push_back(names[start]);
    }
  }
  return result;
}

void RouterSettings::applyNetClassExclusions(board::facade::RoutingBoard* board) {
  if (board == nullptr || board->rules == nullptr) {
    return;
  }
  rules::BoardRules& boardRules = *board->rules;
  for (int i = 0; i < boardRules.netClasses.count(); i++) {
    boardRules.netClasses.get(i)->isRoutedFirst = false;
  }
  if (!autorouter) {
    return;
  }
  for (rules::NetClass* netClass : resolveNetClasses(boardRules, autorouter->ignoreNetClasses, nullptr)) {
    netClass->isIgnoredByAutorouter = true;
  }
  for (rules::NetClass* netClass : resolveNetClasses(boardRules, autorouter->priorityNetClasses, nullptr)) {
    netClass->isRoutedFirst = true;
  }
}

void RouterSettings::validateAgainstBoard(board::facade::RoutingBoard* board) {
  validationWarnings.emplace();
  auto warn = [this](const std::string& warning) {
    logger::warn(warning);
    validationWarnings->push_back(warning);
  };
  if (autorouter && autorouter->maxPasses) {
    int maxPasses = *autorouter->maxPasses;
    if (maxPasses < 0 || (maxPasses > 9999 && maxPasses != INT_MAX)) {
      warn("Invalid maxPasses value: " + std::to_string(maxPasses) + ", using default 0 (no limit)");
      autorouter->maxPasses = 0;
    }
  }
  int availableProcessors = availableProcessorsCount();
  if (maxThreads) {
    if (*maxThreads < 0) {
      warn("Invalid maxThreads value: " + std::to_string(*maxThreads) + ", using " +
           std::to_string(defaultMaxThreadsCount()));
      maxThreads = defaultMaxThreadsCount();
    } else if (*maxThreads > availableProcessors) {
      warn("Invalid maxThreads value: " + std::to_string(*maxThreads) + ", capping at " +
           std::to_string(availableProcessors));
      maxThreads = availableProcessors;
    }
  }
  if (tracePullTightAccuracy && *tracePullTightAccuracy < 1) {
    warn("Invalid tracePullTightAccuracy value: " + std::to_string(*tracePullTightAccuracy) +
         ", using default 500");
    tracePullTightAccuracy = 500;
  }
  if (layers) {
    for (size_t i = 0; i < layers->size(); i++) {
      if (!(*layers)[i]) {
        continue;
      }
      LayerSettings& layer = *(*layers)[i];
      if (layer.bendCost && (*layer.bendCost < MIN_BEND_COST || *layer.bendCost > MAX_BEND_COST)) {
        double clamped = std::max(MIN_BEND_COST, std::min(MAX_BEND_COST, *layer.bendCost));
        warn("Layer " + std::to_string(i) + " bendCost " + javaDoubleToString(*layer.bendCost) +
             " out of range [" + javaDoubleToString(MIN_BEND_COST) + ", " + javaDoubleToString(MAX_BEND_COST) +
             "], clamped to " + javaDoubleToString(clamped));
        layer.bendCost = clamped;
      }
      if (layer.preferredDirectionTraceCost && *layer.preferredDirectionTraceCost < 0.1) {
        warn("Layer " + std::to_string(i) + " preferredDirectionTraceCost " +
             javaDoubleToString(*layer.preferredDirectionTraceCost) + " below 0.1, clamped to 0.1");
        layer.preferredDirectionTraceCost = 0.1;
      }
      if (layer.undesiredDirectionTraceCost && *layer.undesiredDirectionTraceCost < 0.1) {
        warn("Layer " + std::to_string(i) + " undesiredDirectionTraceCost " +
             javaDoubleToString(*layer.undesiredDirectionTraceCost) + " below 0.1, clamped to 0.1");
        layer.undesiredDirectionTraceCost = 0.1;
      }
    }
  }
  if (board != nullptr && board->rules != nullptr && autorouter) {
    const std::optional<std::vector<std::string>>* lists[] = {&autorouter->ignoreNetClasses,
                                                              &autorouter->priorityNetClasses};
    const char* keys[] = {"ignoreNetClasses", "priorityNetClasses"};
    for (int k = 0; k < 2; k++) {
      std::vector<std::string> unknown;
      resolveNetClasses(*board->rules, *lists[k], &unknown);
      for (const std::string& netClassName : unknown) {
        warn("Unknown net class '" + netClassName + "' specified in " + keys[k] + " (not present on board)");
      }
    }
  }
}

}  // namespace freerouting::settings
