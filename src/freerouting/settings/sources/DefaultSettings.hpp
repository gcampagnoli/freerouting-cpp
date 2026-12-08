#pragma once
// Port of app.freerouting.settings.sources.DefaultSettings (the built-in defaults, priority 0).
// OptimizerSettings.boardUpdateStrategy / itemSelectionStrategy are not ported (GLOBAL_OPTIMAL /
// SEQUENTIAL are the only behaviour of the C++ optimizer).

#include "freerouting/settings/RouterSettings.hpp"

#include <climits>

namespace freerouting::settings::sources {

class DefaultSettings {
 public:
  static constexpr float DEFAULT_UNROUTED_NET_PENALTY = 5'000'000.0F;
  static constexpr float DEFAULT_CLEARANCE_VIOLATION_PENALTY = 1'000'000.0F;
  static constexpr float DEFAULT_BEND_PENALTY = 10.0F;
  static constexpr int DEFAULT_VIA_COSTS = 50;
  static constexpr int DEFAULT_PLANE_VIA_COSTS = 5;
  static constexpr int DEFAULT_START_RIPUP_COSTS = 100;
  static constexpr double DEFAULT_PREFERRED_DIRECTION_TRACE_COST = 1.0;
  static constexpr double DEFAULT_UNDESIRED_DIRECTION_TRACE_COST = 1.0;
  static constexpr double DEFAULT_COPPER_TO_EDGE_CLEARANCE_UM = 250.0;
  static constexpr double DEFAULT_HOLE_CLEARANCE_UM = 0.0;
  static constexpr double DEFAULT_HOLE_TO_HOLE_UM = 250.0;
  static constexpr double DEFAULT_CLEARANCE_TOLERANCE_UM = 1.0;
  static constexpr double DEFAULT_NECK_WIDTH_UM = 0.0;
  static constexpr double DEFAULT_MEANDER_MIN_AMPLITUDE_MM = 0.2;
  static constexpr double DEFAULT_MEANDER_MAX_AMPLITUDE_MM = 1.0;
  static constexpr double DEFAULT_MEANDER_SPACING_MM = 0.6;
  static constexpr const char* DEFAULT_MEANDER_CORNER_STYLE = "FILLET";
  static constexpr double DEFAULT_MEANDER_RADIUS_PERCENTAGE = 80.0;
  static constexpr bool DEFAULT_MEANDER_SINGLE_SIDED = false;
  static constexpr RouterScoringVersion DEFAULT_ROUTER_SCORING_VERSION = RouterScoringVersion::V2_CONTINUOUS;
  static constexpr OptimizerScoringVersion DEFAULT_OPTIMIZER_SCORING_VERSION = OptimizerScoringVersion::V2_LOWER_BOUND;
  static constexpr OptimizerPatience DEFAULT_OPTIMIZER_PATIENCE = OptimizerPatience::BALANCED;
  static constexpr float DEFAULT_ROUTER_UNROUTED_CONNECTION_WEIGHT = 1000.0F;
  static constexpr const char* DEFAULT_FALLBACK_STRATEGIES =
      "direct-first,fanout-retry,short-escape,open-escape,no-fanout,continue-auto-neck";
  static constexpr const char* DEFAULT_EXPLORE_FALLBACK_STRATEGIES = "short-escape,open-escape";
  static constexpr double DEFAULT_SMD_NET_VIA_COST_FACTOR = 0.1;
  static constexpr float DEFAULT_ROUTER_UNROUTED_FREE_FRACTION = 0.5F;
  static constexpr float DEFAULT_ROUTER_UNROUTED_FIRST_HALF_WEIGHT = 1000.0F / 3.0F;
  static constexpr float DEFAULT_ROUTER_UNROUTED_SECOND_HALF_WEIGHT = 2000.0F / 3.0F;
  static constexpr float DEFAULT_ROUTER_CLEARANCE_COUNT_WEIGHT = 25.0F;
  static constexpr float DEFAULT_ROUTER_CLEARANCE_DEPTH_WEIGHT = 300.0F;
  static constexpr float DEFAULT_ROUTER_CLEARANCE_DEPTH_SCALE_UM = 1000.0F;
  static constexpr float DEFAULT_OPTIMIZER_EXCESS_LENGTH_WEIGHT = 1000.0F;
  static constexpr float DEFAULT_OPTIMIZER_EXCESS_VIA_WEIGHT = 2000.0F;
  static constexpr float DEFAULT_OPTIMIZER_EXCESS_BEND_WEIGHT = 500.0F;
  static constexpr float DEFAULT_OPTIMIZER_LENGTH_FLOOR = 1.0F;
  static constexpr float DEFAULT_OPTIMIZER_DIFFICULTY_SCALE_FLOOR = 1.0F;
  static constexpr float DEFAULT_OPTIMIZER_IMPROVEMENT_THRESHOLD = 2.5F;
  static constexpr int DEFAULT_STAGNATION_PASS_LIMIT = 10;

  static RouterSettings getSettings();
  static const char* getSourceName() { return "Default Settings"; }
  static int getPriority() { return 0; }
};

}  // namespace freerouting::settings::sources
