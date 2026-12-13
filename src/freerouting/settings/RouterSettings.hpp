#pragma once
// Port of app.freerouting.settings.RouterSettings and of the plain data classes it holds
// (LayerSettings, RoutingCostSettings, AutorouterSettings, OptimizerSettings, FanoutSettings,
// OptimizerPatience).
//
// Java nullable fields (Boolean, Integer, Double, objects, arrays) are std::optional. Property
// change listeners (GUI binding) are not ported. applyNewValuesFrom reproduces
// ReflectionUtil.copyFields field by field (RouterSettingsBoard.cpp).

#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"

#include <algorithm>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::rules {
class BoardRules;
class NetClass;
}

namespace freerouting::settings {

enum class OptimizerPatience { BALANCED, PATIENT, EXHAUSTIVE };

struct OptimizerPatienceInfo {
  const char* displayName;
  float defaultImprovementThreshold;
  int defaultMaxConsecutiveFailuresPass1;
  int defaultMaxConsecutiveFailures;
};
const OptimizerPatienceInfo& optimizerPatienceInfo(OptimizerPatience value);

struct LayerSettings {
  std::optional<bool> routable;
  std::optional<bool> preferredDirectionHorizontal;
  std::optional<double> bendCost;
  std::optional<double> preferredDirectionTraceCost;
  std::optional<double> undesiredDirectionTraceCost;
};

struct RoutingCostSettings {
  std::optional<std::vector<double>> preferredDirectionTraceCost;  // transient
  std::optional<std::vector<double>> undesiredDirectionTraceCost;  // transient
  std::optional<double> defaultPreferredDirectionTraceCost;
  std::optional<double> defaultUndesiredDirectionTraceCost;
  std::optional<int> viaCosts;
  std::optional<int> planeViaCosts;
  std::optional<int> startRipupCosts;
  std::optional<double> defaultBendCost;
  std::optional<float> unroutedNetPenalty;
  std::optional<float> clearanceViolationPenalty;
  std::optional<float> bendPenalty;
};

enum class RouterScoringVersion { V1_LEGACY, V2_CONTINUOUS };
enum class OptimizerScoringVersion { V1_LEGACY, V2_LOWER_BOUND };

/// Port of RouterScoreSettings (Java Float fields are optional).
struct RouterScoreSettings {
  std::optional<RouterScoringVersion> version;
  std::optional<float> unroutedConnectionWeight;
  std::optional<float> unroutedFreeFraction;
  std::optional<float> unroutedFirstHalfWeight;
  std::optional<float> unroutedSecondHalfWeight;
  std::optional<float> clearanceViolationCountWeight;
  std::optional<float> clearanceViolationDepthWeight;
  std::optional<float> clearanceViolationDepthScale;
};

/// Port of OptimizerScoreSettings.
struct OptimizerScoreSettings {
  std::optional<OptimizerScoringVersion> version;
  std::optional<float> excessWireLengthWeight;
  std::optional<float> excessViaWeight;
  std::optional<float> excessBendWeight;
  std::optional<float> lengthFloor;
  std::optional<float> difficultyScaleFloor;
};

struct AutorouterSettings {
  std::optional<bool> enabled;
  std::optional<std::string> algorithm;
  std::optional<int> maxPasses;
  std::optional<int> stagnationPassLimit;
  std::optional<int> maxItems;
  std::optional<int> maxThreads;
  std::optional<bool> saveIntermediateStages;
  std::optional<std::vector<std::string>> ignoreNetClasses;
  std::optional<std::vector<std::string>> priorityNetClasses;
  std::optional<int> priorityViaCosts;
  std::optional<bool> startNecked;
  std::optional<std::string> fallbackStrategies;
  std::optional<std::string> exploreFallbackStrategies;
  std::optional<double> smdNetViaCostFactor;
  std::optional<int> residualRepairMaxOpen;
  std::optional<int> explorePatience;
  std::optional<int> itemOrderSeed;
  std::optional<bool> planeAsPriority;
  std::optional<double> planeShareGapUm;
  std::optional<bool> viaInPad;
  std::optional<bool> viaTouchingPad;
  std::optional<bool> viaCentreOfGravity;
  std::optional<double> fanoutViaPadGap;
  std::optional<std::string> ballEscapeOrder;
  std::optional<bool> exitStubs;
  /// Zoned routing (ZonedRouter): zones routed in parallel before the backbones; off by default.
  std::optional<bool> zoned;
  std::optional<double> zonedPersistence;
  std::optional<int> zonedMinConnections;
  /// A net with a plane on an inner layer: its fills on the outer layers do not connect (they may
  /// break into islands in the CAD fill), so its pads get a via down to the plane. Off by default.
  std::optional<bool> preferInnerPlanes;
};

struct OptimizerSettings {
  std::optional<bool> enabled;
  std::optional<std::string> algorithm;
  std::optional<int> maxPasses;
  std::optional<int> maxItems;
  std::optional<int> maxThreads;
  std::optional<OptimizerPatience> patience;
  std::optional<float> optimizationImprovementThreshold;
  std::optional<bool> enablePreflightGuards;
  std::optional<int> maxConsecutiveFailures;
  std::optional<int> maxConsecutiveFailuresPass1;
  std::optional<int> additionalRipupCostFactorAtStart;
  std::optional<bool> keepIncreasedRipupCosts;
  std::optional<bool> viaNudgeEnabled;
  std::optional<bool> stepSlideEnabled;
  std::optional<float> traceRipupCostFactor;
  std::optional<int> maxAutoroutePasses;
  std::optional<std::string> timeoutString;
};

struct FanoutSettings {
  std::optional<bool> enabled;
  std::optional<int> maxPasses;
  std::optional<int> maxItems;
  std::optional<long long> maxMillisecondsPerPin;
  std::optional<bool> ripupAllowed;
  std::optional<double> minEscapeLengthMm;
  std::optional<double> maxEscapeLengthMm;
  std::optional<double> startViaDiameterMm;
  std::optional<double> endViaDiameterMm;
  std::optional<std::string> pinSortingOrder;
  std::optional<bool> fallbackToBoardVias;
  std::optional<bool> retryWithoutEscapeWindow;
  std::optional<std::string> strategy;
  std::optional<std::string> twoLayerBga;
  std::optional<std::string> timeoutString;
  std::optional<bool> bgaEscapeEnabled;
  std::optional<int> bgaEscapeMinPins;
};

class RouterSettings {
 public:
  static constexpr const char* ALGORITHM_CURRENT = "freerouting-router";
  static constexpr double MIN_BEND_COST = 0.0;
  static constexpr double MAX_BEND_COST = 9.9;

  std::optional<AutorouterSettings> autorouter;
  std::optional<FanoutSettings> fanout;
  std::optional<double> copperToEdgeClearanceUm;
  std::optional<double> holeClearanceUm;
  std::optional<double> holeToHoleUm;
  std::optional<double> clearanceToleranceUm;
  std::optional<double> drcEpsilonUm;
  std::optional<std::vector<std::string>> planeNets;
  std::optional<bool> planeAsObstacle;
  std::optional<double> meanderMinAmplitudeMm;
  std::optional<double> meanderMaxAmplitudeMm;
  std::optional<double> meanderSpacingMm;
  std::optional<std::string> meanderCornerStyle;
  std::optional<double> meanderRadiusPercentage;
  std::optional<bool> meanderSingleSided;
  std::optional<double> neckWidthUm;
  std::optional<bool> exactCopper;
  std::optional<bool> strictDrc;
  std::optional<bool> fixKicadFootprints;
  std::optional<std::string> jobTimeoutString;
  /// transient; Java null is nullopt, a null element is a nullopt element.
  std::optional<std::vector<std::optional<LayerSettings>>> layers;
  std::optional<std::vector<std::string>> validationWarnings;
  std::optional<int> tracePullTightAccuracy;
  std::optional<bool> viasAllowed;
  std::optional<bool> automaticNeckdown;
  std::optional<OptimizerSettings> optimizer;
  std::optional<RoutingCostSettings> scoring;
  std::optional<RouterScoreSettings> routerScoring;
  std::optional<OptimizerScoreSettings> optimizerScoring;
  std::optional<int> maxThreads;
  std::optional<std::string> resultJsonPath;
  std::optional<bool> boardSpecificTraceCostsApplied;  // transient

  RouterSettings();

  void setMaxPasses(std::optional<int> value) { autorouterRef().maxPasses = value; }
  void setMaxThreads(std::optional<int> value);
  int getAutorouterMaxThreads() const;
  int getOptimizerMaxThreads() const;
  void setJobTimeoutString(std::optional<std::string> value) { jobTimeoutString = std::move(value); }
  void setEnabled(std::optional<bool> value) { autorouterRef().enabled = value; }
  void setViasAllowed(bool value) { viasAllowed = value; }
  void setAlgorithm(std::optional<std::string> value) { autorouterRef().algorithm = std::move(value); }
  void setOptimizerEnabled(std::optional<bool> value) {
    if (optimizer) optimizer->enabled = value;
  }

  void populateEffectiveLayerCosts();
  int getLayerCount() const { return layers ? static_cast<int>(layers->size()) : 0; }
  void setLayerCount(int layerCount);
  /// Java clone(): deep copy, but fixKicadFootprints and resultJsonPath are not copied and missing
  /// sub-settings objects are replaced by fresh ones.
  RouterSettings clone() const;

  double getNeckWidthUm() const { return neckWidthUm && *neckWidthUm > 0 ? *neckWidthUm : 0; }
  void setNeckWidthUm(double width) { neckWidthUm = width; }
  /// Throws std::invalid_argument where Java throws IllegalArgumentException.
  bool usesDirectPinRouting() const;
  bool isStrictDrc() const { return strictDrc.value_or(false); }
  int getStartRipupCosts() const {
    return scoring && scoring->startRipupCosts ? *scoring->startRipupCosts : 1;
  }
  void setStartRipupCosts(int value);
  bool getRunRouter() { return autorouterRef().enabled.value_or(true); }
  void setRunRouter(bool value) { autorouterRef().enabled = value; }
  bool getRunOptimizer() const { return optimizer && optimizer->enabled ? *optimizer->enabled : false; }
  void setRunOptimizer(bool value);
  std::optional<int> getOptimizerMaxPasses() const {
    return optimizer ? optimizer->maxPasses : std::nullopt;
  }
  void setOptimizerMaxPasses(std::optional<int> value);
  std::optional<OptimizerPatience> getOptimizerPatience() const {
    return optimizer ? optimizer->patience : std::nullopt;
  }
  void setOptimizerPatience(std::optional<OptimizerPatience> value);
  bool getRunFanout() const { return fanout && fanout->enabled ? *fanout->enabled : true; }
  bool isFanoutEnabled() const { return fanout && fanout->enabled.value_or(false); }
  void setFanoutEnabled(std::optional<bool> value);
  bool getViasAllowed() const { return viasAllowed.value_or(true); }
  int getViaCosts() const { return scoring && scoring->viaCosts ? *scoring->viaCosts : 1; }
  int getPriorityViaCosts() const {
    return autorouter && autorouter->priorityViaCosts ? std::max(*autorouter->priorityViaCosts, 1)
                                                      : getViaCosts();
  }
  /// The trace costs per layer (empty if the preferred direction costs are not set).
  std::vector<autoroute::maze::ExpansionCostFactor> getTraceCosts() const;
  void setViaCosts(int value);
  int getPlaneViaCosts() const {
    return scoring && scoring->planeViaCosts ? *scoring->planeViaCosts : 1;
  }
  void setPlaneViaCosts(int value);
  std::vector<std::string> getPlaneNets() const {
    return planeNets ? *planeNets : std::vector<std::string>{};
  }
  void setPlaneNets(std::optional<std::vector<std::string>> value) { planeNets = std::move(value); }
  std::optional<bool> getPlaneAsObstacle() const { return planeAsObstacle; }
  bool isPlaneAsObstacle() const { return planeAsObstacle.value_or(false); }
  void setPlaneAsObstacle(std::optional<bool> value) { planeAsObstacle = value; }

  void setLayerActive(int layer, bool value);
  bool getLayerActive(int layer) const;
  void setBendCost(int layer, double value);
  double getBendCost(int layer) const;
  void setPreferredDirectionIsHorizontal(int layer, bool value);
  bool getPreferredDirectionIsHorizontal(int layer) const;
  void setPreferredDirectionTraceCosts(int layer, double value);
  double getPreferredDirectionTraceCosts(int layer) const;
  double getAgainstPreferredDirectionTraceCosts(int layer) const;
  double getHorizontalTraceCosts(int layer) const;
  void setAgainstPreferredDirectionTraceCosts(int layer, double value);
  double getVerticalTraceCosts(int layer) const;
  bool getAutomaticNeckdown() const { return automaticNeckdown.value_or(false); }
  void setAutomaticNeckdown(bool value) { automaticNeckdown = value; }

  // RouterSettingsBoard.cpp
  void applyBoardSpecificOptimizationsIfNeeded(board::facade::RoutingBoard* board);
  bool areBoardSpecificTraceCostsApplied() const { return boardSpecificTraceCostsApplied.value_or(false); }
  void applyBoardSpecificOptimizations(board::facade::RoutingBoard& board);
  void applyNetClassExclusions(board::facade::RoutingBoard* board);
  /// Java ReflectionUtil.copyFields(settings, this): copies the set (non-null) values of settings.
  /// Returns the number of changed fields.
  int applyNewValuesFrom(const RouterSettings& settings);
  /// board may be nullptr.
  void validateAgainstBoard(board::facade::RoutingBoard* board);
  void validate() { validateAgainstBoard(nullptr); }
  static std::vector<rules::NetClass*> resolveNetClasses(rules::BoardRules& rules,
                                                         const std::optional<std::vector<std::string>>& listed,
                                                         std::vector<std::string>* unknown);

 private:
  AutorouterSettings& autorouterRef() {
    if (!autorouter) autorouter.emplace();
    return *autorouter;
  }
  RoutingCostSettings& scoringRef() {
    if (!scoring) scoring.emplace();
    return *scoring;
  }
  OptimizerSettings& optimizerRef() {
    if (!optimizer) optimizer.emplace();
    return *optimizer;
  }
};

}  // namespace freerouting::settings
