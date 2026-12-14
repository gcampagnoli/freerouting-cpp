#include "freerouting/settings/SettingsCatalog.hpp"

#include <map>

namespace freerouting::settings {

namespace {

const std::map<std::string, std::string>& descriptions() {
  static const std::map<std::string, std::string> d = {
      // ---- autorouter ----
      {"autorouter.enabled", "Run the autorouter stage (after the fanout)."},
      {"autorouter.algorithm", "Algorithm identifier; freerouting-router (legacy names are normalized to it)."},
      {"autorouter.max_passes", "Maximum autorouter passes; 0 = no limit. More passes give the rip-up more chances "
                                "to close the last connections, at the price of time."},
      {"autorouter.stagnation_pass_limit",
       "Consecutive passes without a better board score before the autorouter stops; 0 or less = never stop "
       "for stagnation (only max_passes or the timeout stop it)."},
      {"autorouter.max_items", "Maximum items attempted in the autorouter stage (unset = all)."},
      {"autorouter.max_threads", "Worker threads of the autorouter stage, within router.max_threads (the stage "
                                 "runs single-threaded today)."},
      {"autorouter.save_intermediate_stages", "Save board snapshots between passes."},
      {"autorouter.ignore_net_classes", "Net classes the autorouter leaves alone (e.g. kicad_default, PWR). Their "
                                        "connections stay open."},
      {"autorouter.priority_net_classes",
       "Net classes routed first in every pass (right after the plane pads); the other nets may not rip them "
       "up. For differential pairs, analog inputs, clocks."},
      {"autorouter.priority_via_costs", "Via costs of the priority net classes (unset: scoring.via_costs). Higher "
                                        "keeps them on one layer."},
      {"autorouter.start_necked", "C++: start with traces necked down at the pins (neck_width_um) when the "
                                  "neck width is set."},
      {"autorouter.fallback_strategies",
       "C++: comma separated strategies tried in order when the routing stays incomplete: no-neck, "
       "continue-auto-neck (150 um necks), continue-fine-neck (<= 100 um), fanout-retry, short-escape, "
       "open-escape, direct-first, no-fanout, continue, continue-no-neck; none = no fallback."},
      {"autorouter.explore_fallback_strategies",
       "C++: the strategies the exploration (explore_patience > 0) may try, same names as fallback_strategies."},
      {"autorouter.smd_net_via_cost_factor",
       "C++: factor on the via cost of nets with SMD pads; above 1 keeps SMD nets on their layer, 1 = plain "
       "via costs."},
      {"autorouter.residual_repair_max_open",
       "C++: when at most this many connections stay open, a residual repair works on them alone; 0 = off."},
      {"autorouter.explore_patience",
       "C++: fallback attempts without a gain before the exploration stops; 0 = no exploration."},
      {"autorouter.item_order_seed", "Seed for the order of the signal items after the first pass (other seeds "
                                     "give other, equally valid results)."},
      {"autorouter.plane_as_priority",
       "For nets with a plane on a power layer: each SMD pad goes to its plane first, through a via of its own, "
       "instead of joining the nearest pad of the net."},
      {"autorouter.plane_share_gap_um", "With plane_as_priority: two plane pads at most this far apart (edge to "
                                        "edge, no room for a via between them) may share one via."},
      {"autorouter.via_in_pad", "C++: vias may be placed inside SMD pads."},
      {"autorouter.via_touching_pad", "C++: vias may touch SMD pads (not inside them)."},
      {"autorouter.via_centre_of_gravity",
       "C++: try a via candidate at the centre of gravity of the pins (default: on unless via_in_pad)."},
      {"autorouter.fanout_via_pad_gap", "C++: reserved; read but not used by the router yet."},
      {"autorouter.ball_escape_order",
       "C++: order in which BGA balls are routed in pass 1: auto, off, outer_first, inner_first."},
      {"autorouter.exit_stubs", "C++: draw short exit stubs out of fine-pitch pads before routing."},
      {"autorouter.zoned", "C++: zoned routing: dense zones are found and routed in parallel before the "
                           "connections between them (see README, Zoned routing)."},
      {"autorouter.zoned_persistence", "C++: prominence (fraction of the highest density) a density hill needs "
                                       "to stay a zone of its own; lower = more, smaller zones."},
      {"autorouter.zoned_min_connections", "C++: local connections a zone needs to be kept."},
      {"autorouter.prefer_inner_planes",
       "C++: a net with a plane on an inner layer does not use its fills on the outer layers (F.Cu/B.Cu): "
       "those fills are cut into islands by the parts in the CAD tool, so pads counted as connected through "
       "them stay unconnected (KiCad starved thermals / unconnected items). With it, every pad of such a net "
       "gets a via down to the inner plane. Use it when the DRC in KiCad shows pads of a ground net "
       "unconnected after routing."},
      // ---- fanout ----
      {"fanout.enabled", "Run the fanout pre-pass: SMD pads get a short escape trace and a via before routing."},
      {"fanout.max_passes", "Maximum fanout passes."},
      {"fanout.max_items", "Maximum pins handled by the fanout."},
      {"fanout.max_milliseconds_per_pin", "Time budget per SMD pin in pass 1 (ms); grows with the pass number."},
      {"fanout.ripup_allowed", "The fanout may rip up existing traces."},
      {"fanout.min_escape_length_mm", "Minimum escape length (mm): no landing via closer to the pin centre."},
      {"fanout.max_escape_length_mm", "Maximum escape length (mm), enforced in the maze search."},
      {"fanout.start_via_diameter_mm", "Diameter (mm) of the escape vias inside the pins."},
      {"fanout.end_via_diameter_mm", "Diameter (mm) of the landing vias at the end of the escapes."},
      {"fanout.pin_sorting_order",
       "Order of the pins of a part in the fanout: inner_first, outer_first, distanceToClosestOnNet, "
       "surroundingsDensity (unset: the part's pin order)."},
      {"fanout.fallback_to_board_vias", "C++: when the fanout via does not fit, use the board's own via types."},
      {"fanout.retry_without_escape_window", "C++: retry a failed pin without the min/max escape window."},
      {"fanout.strategy", "eager (fan out every SMD pad first) or direct_first (route pins directly, fan out "
                          "only what stays open)."},
      {"fanout.two_layer_bga", "C++: BGA handling on 2-layer boards: off, no_fanout, direct_first."},
      {"fanout.timeout", "Wall-clock budget of the fanout stage, HH:MM:SS (unset: none of its own)."},
      {"fanout.bga_escape_enabled", "Deterministic multi-layer BGA escape (ring peeling) during the fanout."},
      {"fanout.bga_escape_min_pins", "SMD pins a footprint needs to be escaped as a BGA."},
      // ---- board level (router.<name>) ----
      {"copper_to_edge_clearance_um", "Copper to board edge clearance (um) applied to the board rules."},
      {"hole_clearance_um", "Copper to hole clearance (um) applied to the board rules."},
      {"hole_to_hole_um", "Hole to hole spacing (um) applied to the board rules."},
      {"clearance_tolerance_um", "Clearance shortfall (um) still accepted as no violation (rounding of the "
                                 "CAD export)."},
      {"drc_epsilon_um", "C++: margin (um) of the DRC checks of the exit stubs."},
      {"plane_nets", "Net names treated as plane nets (plane routing, plane via costs), e.g. GND,AGND."},
      {"plane_as_obstacle", "Conduction areas (copper pours) block foreign traces; false = traces may cross "
                            "fills (the CAD tool refills around them)."},
      {"meander_min_amplitude_mm", "Minimum meander amplitude (mm) for length tuning."},
      {"meander_max_amplitude_mm", "Maximum meander amplitude (mm)."},
      {"meander_spacing_mm", "Spacing between parallel meander traces (mm)."},
      {"meander_corner_style", "Meander corners: FILLET or CHAMFER."},
      {"meander_radius_percentage", "Corner radius / chamfer of the meanders, percent (0-100)."},
      {"meander_single_sided", "Meanders on one side of the trace only."},
      {"neck_width_um", "Width (um) of the necks at fine-pitch pins; 0 = no necking."},
      {"exact_copper", "C++: clearance checks on the exact copper shapes instead of the approximated ones."},
      {"strict_drc", "C++: every routed connection is checked by the DRC and undone when it adds a violation "
                     "(slower)."},
      {"fix_kicad_footprints", "Give netless pads of KiCad footprints the net of the pad they overlap."},
      {"job_timeout", "Wall-clock budget of the whole job (fanout, autorouter, optimizer), HH:MM:SS; at the "
                      "end the job is TIMED_OUT and keeps the board it has. With timeoutSeconds / "
                      "jobTimeoutString the earlier one applies."},
      {"validation_warnings", "Validation warnings to report (comma separated)."},
      {"trace_pull_tight_accuracy", "Accuracy of pulling traces tight (board units); smaller = tighter, slower."},
      {"allowed_via_types", "Vias are allowed; false routes each net on its layers without vias."},
      {"automatic_neckdown", "The router may neck traces down at pins on its own."},
      {"max_threads", "Thread ceiling of all stages; 0 = all processors."},
      {"result_json", "Path of a JSON result manifest written at the end of a CLI run."},
      // ---- optimizer ----
      {"optimizer.enabled", "Run the optimizer after the autorouter (shorter traces, fewer vias)."},
      {"optimizer.algorithm", "Optimizer algorithm identifier."},
      {"optimizer.max_passes", "Maximum optimizer passes."},
      {"optimizer.max_items", "Maximum item optimizations attempted."},
      {"optimizer.max_threads", "Optimizer worker threads (each copies the board), within router.max_threads."},
      {"optimizer.patience", "Preset: BALANCED (fast), PATIENT (congested boards), EXHAUSTIVE (no early stop)."},
      {"optimizer.improvement_threshold", "Minimum relative score gain (percent) to run another pass."},
      {"optimizer.enable_preflight_guards", "Check pre-flight guards before optimizing (skip hopeless boards)."},
      {"optimizer.max_consecutive_failures", "Consecutive failed candidates before a pass ends; 0 = no limit."},
      {"optimizer.max_consecutive_failures_pass1", "As max_consecutive_failures, in pass 1."},
      {"optimizer.additional_ripup_cost_factor_at_start", "Extra rip-up cost factor of the first optimizer passes."},
      {"optimizer.keep_increased_ripup_costs", "Keep the increased rip-up costs after a pass without gain (fewer "
                                               "items rerouted, faster)."},
      {"optimizer.via_nudge_enabled", "End with a pass that moves vias to shorten and straighten traces."},
      {"optimizer.step_slide_enabled", "End with a pass that slides the steps of traces along them."},
      {"optimizer.trace_ripup_cost_factor", "Factor on the rip-up cost of traces while optimizing."},
      {"optimizer.max_autoroute_passes", "Autorouter passes used to reroute one optimized item."},
      {"optimizer.timeout", "Wall-clock budget of the optimizer, HH:MM:SS."},
      // ---- scoring (routing costs) ----
      {"scoring.preferred_direction_trace_cost", "Per layer: cost of 1 mm of trace in the preferred direction "
                                                 "(comma separated, one per layer)."},
      {"scoring.undesired_direction_trace_cost", "Per layer: cost of 1 mm against the preferred direction."},
      {"scoring.default_preferred_direction_trace_cost", "Cost of 1 mm of trace in the preferred direction."},
      {"scoring.default_undesired_direction_trace_cost", "Cost of 1 mm of trace against the preferred direction."},
      {"scoring.via_costs", "Cost of a via between signal layers; higher = fewer vias, longer traces."},
      {"scoring.plane_via_costs", "Cost of a via dropping into a plane."},
      {"scoring.start_ripup_costs", "Rip-up cost of existing traces in the first pass; lower = more rip-up."},
      {"scoring.default_bend_cost", "Cost of a bend on a layer."},
      {"scoring.unrouted_net_penalty", "Board score penalty of an open connection (legacy score)."},
      {"scoring.clearance_violation_penalty", "Board score penalty of a clearance violation (legacy score)."},
      {"scoring.bend_penalty", "Board score penalty of a bend (legacy score)."},
      // ---- router_scoring ----
      {"router_scoring.version", "Board score of the autorouter: V2_CONTINUOUS (default) or V1_LEGACY."},
      {"router_scoring.unrouted_connection_weight", "V1 weight of an open connection (unused by V2)."},
      {"router_scoring.unrouted_free_fraction", "V2: fraction where the open connections switch weight."},
      {"router_scoring.unrouted_first_half_weight", "V2: score of the first part of the connections."},
      {"router_scoring.unrouted_second_half_weight", "V2: score of the last part of the connections."},
      {"router_scoring.clearance_violation_count_weight", "V2: penalty per clearance violation."},
      {"router_scoring.clearance_violation_depth_weight", "V2: penalty per clearance shortfall depth."},
      {"router_scoring.clearance_violation_depth_scale", "V2: shortfall (um) that counts as one depth unit."},
      // ---- optimizer_scoring ----
      {"optimizer_scoring.version", "Board score of the optimizer: V2_LOWER_BOUND (default) or V1_LEGACY."},
      {"optimizer_scoring.excess_wire_length_weight", "Penalty of wire length beyond the placement lower bound."},
      {"optimizer_scoring.excess_via_weight", "Penalty of vias beyond the lower bound."},
      {"optimizer_scoring.excess_bend_weight", "Penalty of bends beyond the lower bound."},
      {"optimizer_scoring.length_floor", "Smallest length lower bound used."},
      {"optimizer_scoring.difficulty_scale_floor", "Smallest difficulty scale used."},
  };
  return d;
}

}  // namespace

std::string settingDescription(const std::string& path) {
  auto it = descriptions().find(path);
  return it == descriptions().end() ? std::string() : it->second;
}

std::string settingGroup(const std::string& path) {
  size_t dot = path.find('.');
  return dot == std::string::npos ? "board" : path.substr(0, dot);
}

}  // namespace freerouting::settings
