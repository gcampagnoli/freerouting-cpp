#include "freerouting/settings/sources/DefaultSettings.hpp"

namespace freerouting::settings::sources {

RouterSettings DefaultSettings::getSettings() {
  RouterSettings settings;
  AutorouterSettings& a = *settings.autorouter;
  a.enabled = true;
  a.algorithm = RouterSettings::ALGORITHM_CURRENT;
  settings.jobTimeoutString = "12:00:00";
  a.maxPasses = 0;
  a.stagnationPassLimit = DEFAULT_STAGNATION_PASS_LIMIT;
  a.maxItems = INT_MAX;
  settings.tracePullTightAccuracy = 500;
  settings.viasAllowed = true;
  settings.automaticNeckdown = true;
  a.saveIntermediateStages = false;
  a.ignoreNetClasses = std::vector<std::string>{};
  a.startNecked = true;
  a.fallbackStrategies = DEFAULT_FALLBACK_STRATEGIES;
  a.exploreFallbackStrategies = DEFAULT_EXPLORE_FALLBACK_STRATEGIES;
  a.smdNetViaCostFactor = DEFAULT_SMD_NET_VIA_COST_FACTOR;
  a.residualRepairMaxOpen = 4;
  a.explorePatience = 0;
  a.fanoutViaPadGap = 0.0;
  a.ballEscapeOrder = "auto";
  a.exitStubs = true;
  settings.maxThreads.reset();
  a.maxThreads.reset();
  settings.copperToEdgeClearanceUm = DEFAULT_COPPER_TO_EDGE_CLEARANCE_UM;
  settings.holeClearanceUm = DEFAULT_HOLE_CLEARANCE_UM;
  settings.holeToHoleUm = DEFAULT_HOLE_TO_HOLE_UM;
  settings.clearanceToleranceUm = DEFAULT_CLEARANCE_TOLERANCE_UM;
  settings.meanderMinAmplitudeMm = DEFAULT_MEANDER_MIN_AMPLITUDE_MM;
  settings.meanderMaxAmplitudeMm = DEFAULT_MEANDER_MAX_AMPLITUDE_MM;
  settings.meanderSpacingMm = DEFAULT_MEANDER_SPACING_MM;
  settings.meanderCornerStyle = DEFAULT_MEANDER_CORNER_STYLE;
  settings.meanderRadiusPercentage = DEFAULT_MEANDER_RADIUS_PERCENTAGE;
  settings.meanderSingleSided = DEFAULT_MEANDER_SINGLE_SIDED;
  settings.planeNets = std::vector<std::string>{};
  settings.planeAsObstacle = false;
  settings.neckWidthUm = DEFAULT_NECK_WIDTH_UM;
  settings.exactCopper = true;
  settings.strictDrc = false;
  settings.fixKicadFootprints = false;

  FanoutSettings& f = *settings.fanout;
  f.enabled = true;
  f.maxPasses = 20;
  f.maxMillisecondsPerPin = 10000LL;
  f.ripupAllowed = true;
  f.minEscapeLengthMm = 2.5;
  f.maxEscapeLengthMm = 4.5;
  f.startViaDiameterMm = 0.250;
  f.endViaDiameterMm = 0.250;
  f.pinSortingOrder = "outer_first";
  f.maxItems = INT_MAX;
  f.fallbackToBoardVias = true;
  f.retryWithoutEscapeWindow = false;
  f.strategy = "eager";
  f.twoLayerBga = "no_fanout";
  f.bgaEscapeEnabled = true;
  f.bgaEscapeMinPins = 9;

  OptimizerSettings& o = *settings.optimizer;
  o.enabled = true;
  o.algorithm = "freerouting-optimizer";
  o.maxPasses = 100;
  o.maxItems = INT_MAX;
  o.maxThreads.reset();
  o.optimizationImprovementThreshold.reset();
  o.additionalRipupCostFactorAtStart = 10;
  o.keepIncreasedRipupCosts = false;
  o.viaNudgeEnabled = false;
  o.stepSlideEnabled = true;
  o.traceRipupCostFactor = 0.6F;
  o.maxAutoroutePasses = 6;
  o.enablePreflightGuards = true;
  o.patience = DEFAULT_OPTIMIZER_PATIENCE;
  o.maxConsecutiveFailures.reset();
  o.maxConsecutiveFailuresPass1.reset();

  RoutingCostSettings& s = *settings.scoring;
  s.defaultPreferredDirectionTraceCost = DEFAULT_PREFERRED_DIRECTION_TRACE_COST;
  s.defaultUndesiredDirectionTraceCost = DEFAULT_UNDESIRED_DIRECTION_TRACE_COST;
  s.viaCosts = DEFAULT_VIA_COSTS;
  s.planeViaCosts = DEFAULT_PLANE_VIA_COSTS;
  s.startRipupCosts = DEFAULT_START_RIPUP_COSTS;
  s.unroutedNetPenalty = DEFAULT_UNROUTED_NET_PENALTY;
  s.clearanceViolationPenalty = DEFAULT_CLEARANCE_VIOLATION_PENALTY;
  s.bendPenalty = DEFAULT_BEND_PENALTY;
  s.defaultBendCost = 0.0;

  RouterScoreSettings& r = *settings.routerScoring;
  r.version = DEFAULT_ROUTER_SCORING_VERSION;
  r.unroutedConnectionWeight = DEFAULT_ROUTER_UNROUTED_CONNECTION_WEIGHT;
  r.unroutedFreeFraction = DEFAULT_ROUTER_UNROUTED_FREE_FRACTION;
  r.unroutedFirstHalfWeight = DEFAULT_ROUTER_UNROUTED_FIRST_HALF_WEIGHT;
  r.unroutedSecondHalfWeight = DEFAULT_ROUTER_UNROUTED_SECOND_HALF_WEIGHT;
  r.clearanceViolationCountWeight = DEFAULT_ROUTER_CLEARANCE_COUNT_WEIGHT;
  r.clearanceViolationDepthWeight = DEFAULT_ROUTER_CLEARANCE_DEPTH_WEIGHT;
  r.clearanceViolationDepthScale = DEFAULT_ROUTER_CLEARANCE_DEPTH_SCALE_UM;

  OptimizerScoreSettings& os = *settings.optimizerScoring;
  os.version = DEFAULT_OPTIMIZER_SCORING_VERSION;
  os.excessWireLengthWeight = DEFAULT_OPTIMIZER_EXCESS_LENGTH_WEIGHT;
  os.excessViaWeight = DEFAULT_OPTIMIZER_EXCESS_VIA_WEIGHT;
  os.excessBendWeight = DEFAULT_OPTIMIZER_EXCESS_BEND_WEIGHT;
  os.lengthFloor = DEFAULT_OPTIMIZER_LENGTH_FLOOR;
  os.difficultyScaleFloor = DEFAULT_OPTIMIZER_DIFFICULTY_SCALE_FLOOR;
  return settings;
}

}  // namespace freerouting::settings::sources
