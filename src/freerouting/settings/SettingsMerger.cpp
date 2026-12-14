#include "freerouting/settings/SettingsMerger.hpp"

#include "freerouting/io/BoardReadResult.hpp"
#include "freerouting/io/specctra/DsnReader.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/settings/sources/DefaultSettings.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <typeinfo>

namespace freerouting::settings {

using logger = freerouting::logger::FRLogger;

// ---- SettingsMerger ----------------------------------------------------------------------------

SettingsMerger::SettingsMerger(std::vector<std::shared_ptr<SettingsSource>> sources) {
  addOrReplaceSources(sources);
}

void SettingsMerger::addOrReplaceSources(const std::vector<std::shared_ptr<SettingsSource>>& newSources) {
  for (const auto& newSource : newSources) {
    bool replaced = false;
    for (auto& existing : sources_) {
      // Java: same class or existing class assignable from the new one. The sources have no
      // subclasses of each other, so the class equality is enough.
      if (typeid(*existing) == typeid(*newSource)) {
        existing = newSource;
        replaced = true;
        break;
      }
    }
    if (!replaced) {
      sources_.push_back(newSource);
    }
  }
}

RouterSettings SettingsMerger::merge() const {
  if (sources_.empty()) {
    logger::warn("No settings sources provided, using defaults");
    return RouterSettings();
  }
  std::vector<std::shared_ptr<SettingsSource>> sorted = sources_;
  std::stable_sort(sorted.begin(), sorted.end(),
                   [](const auto& a, const auto& b) { return a->getPriority() < b->getPriority(); });
  logger::debug("Merging settings from " + std::to_string(sorted.size()) + " sources:");
  std::optional<RouterSettings> merged;
  for (const auto& source : sorted) {
    std::optional<RouterSettings> sourceSettings = source->getSettings();
    std::string prefix = "  - " + source->getSourceName() + " (priority " + std::to_string(source->getPriority()) + "): ";
    if (!sourceSettings) {
      logger::debug(prefix + "no settings");
      continue;
    }
    if (!merged) {
      merged = sourceSettings->clone();
      logger::debug(prefix + "base settings");
    } else {
      int fieldsChanged = merged->applyNewValuesFrom(*sourceSettings);
      logger::debug(prefix + std::to_string(fieldsChanged) + " fields changed");
    }
  }
  if (!merged) {
    logger::warn("No valid settings found in any source, using defaults");
    merged.emplace();
  }
  merged->validate();
  logger::debug("Settings merged successfully from " + std::to_string(sorted.size()) + " source(s)");
  return *merged;
}

namespace sources {

std::optional<RouterSettings> DefaultSettingsSource::getSettings() const { return DefaultSettings::getSettings(); }

DsnFileSettings::DsnFileSettings(std::istream& input, std::string filename) : filename_(std::move(filename)) {
  io::BoardReadResult result = io::specctra::DsnReader::readMetadata(input);
  std::optional<RouterSettings> extracted;
  int layerCount = 0;
  if (result.isSuccess() && result.metadata) {
    extracted = result.metadata->routerSettings;
    layerCount = result.metadata->layerCount;
  }
  RouterSettings rs = extracted ? *extracted : RouterSettings();
  if (layerCount > 0 && rs.getLayerCount() == 0) {
    rs.setLayerCount(layerCount);
  }
  settings_ = std::move(rs);
  logger::debug("Loaded router settings from DSN file: " + filename_ + " (" + std::to_string(layerCount) + " layers)");
}

// ---- ReflectionUtil.setFieldValue replacement ------------------------------------------------

namespace {

std::string trimmed(const std::string& s) {
  size_t b = 0;
  size_t e = s.size();
  while (b < e && static_cast<unsigned char>(s[b]) <= ' ') b++;
  while (e > b && static_cast<unsigned char>(s[e - 1]) <= ' ') e--;
  return s.substr(b, e - b);
}

std::string snakeToLowerCamel(const std::string& name) {
  if (name.find('_') == std::string::npos) {
    return name;
  }
  std::vector<std::string> parts = javaSplit(name, '_');
  std::string sb = parts.empty() ? std::string() : javaToLowerCase(parts[0]);
  for (size_t i = 1; i < parts.size(); i++) {
    if (!parts[i].empty()) {
      sb += javaToUpperAscii(parts[i][0]);
      sb += javaToLowerCase(parts[i].substr(1));
    }
  }
  return sb;
}

bool nameMatches(const std::string& segment, const char* serialized, const char* field) {
  std::string camel = snakeToLowerCamel(segment);
  std::string ser = serialized;
  std::string serCamel = snakeToLowerCamel(ser);
  if (javaEqualsIgnoreCase(ser, segment) || javaEqualsIgnoreCase(ser, camel) || javaEqualsIgnoreCase(serCamel, segment) ||
      javaEqualsIgnoreCase(serCamel, camel)) {
    return true;
  }
  std::string f = field;
  return javaEqualsIgnoreCase(f, segment) || javaEqualsIgnoreCase(f, camel) ||
         javaEqualsIgnoreCase(snakeToLowerCamel(f), camel);
}

int parseInt(const std::string& v) {
  static const std::regex re("[+-]?\\d+");
  if (!std::regex_match(v, re)) throw std::invalid_argument("For input string: \"" + v + "\"");
  long long x = std::stoll(v);
  if (x < INT32_MIN || x > INT32_MAX) throw std::invalid_argument("For input string: \"" + v + "\"");
  return static_cast<int>(x);
}

long long parseLong(const std::string& v) {
  static const std::regex re("[+-]?\\d+");
  if (!std::regex_match(v, re)) throw std::invalid_argument("For input string: \"" + v + "\"");
  return std::stoll(v);
}

double parseDouble(const std::string& v) {
  std::optional<double> d = javaParseDouble(trimmed(v));
  if (!d) throw std::invalid_argument("For input string: \"" + v + "\"");
  return *d;
}

bool parseBool(std::string v) {
  if (v == "0") v = "false";
  else if (v == "1") v = "true";
  return javaEqualsIgnoreCase(v, "true");
}

std::vector<std::string> parseStrings(const std::string& value) {
  std::string raw = trimmed(value);
  if (raw.empty()) return {};
  std::vector<std::string> tokens = javaSplit(raw, ',');
  for (auto& t : tokens) t = trimmed(t);
  return tokens;
}

std::vector<double> parseDoubles(const std::string& value) {
  std::vector<double> r;
  for (const std::string& t : parseStrings(value)) r.push_back(parseDouble(t));
  return r;
}

template <typename E>
E parseEnum(const std::string& value, std::initializer_list<std::pair<const char*, E>> constants) {
  for (const auto& c : constants) {
    if (javaEqualsIgnoreCase(c.first, trimmed(value))) return c.second;
  }
  throw std::invalid_argument("Can not set enum field to java.lang.String");
}

using Path = std::vector<std::string>;

template <typename T>
struct Field {
  const char* serialized;
  const char* name;
  /// Leaf setter (value) or nested descent (path, next index, value).
  std::function<void(T&, const Path&, size_t, const std::string&)> apply;
  bool nested;
  /// Lists the leaves (path, type, value of obj; obj may be null).
  std::function<void(const T*, const std::string&, std::vector<SettingEntry>&)> walk;
};

// ---- reading the values back (listSettings) ----
std::string settingTypeName(const std::optional<bool>*) { return "boolean"; }
std::string settingTypeName(const std::optional<int>*) { return "integer"; }
std::string settingTypeName(const std::optional<long long>*) { return "integer"; }
std::string settingTypeName(const std::optional<double>*) { return "number"; }
std::string settingTypeName(const std::optional<float>*) { return "number"; }
std::string settingTypeName(const std::optional<std::string>*) { return "string"; }
std::string settingTypeName(const std::optional<std::vector<std::string>>*) { return "list of strings (comma separated)"; }
std::string settingTypeName(const std::optional<std::vector<double>>*) { return "list of numbers (comma separated)"; }
std::string settingTypeName(const std::optional<OptimizerPatience>*) { return "enum: BALANCED, PATIENT, EXHAUSTIVE"; }
std::string settingTypeName(const std::optional<RouterScoringVersion>*) { return "enum: V1_LEGACY, V2_CONTINUOUS"; }
std::string settingTypeName(const std::optional<OptimizerScoringVersion>*) { return "enum: V1_LEGACY, V2_LOWER_BOUND"; }

std::string settingText(bool v) { return v ? "true" : "false"; }
std::string settingText(int v) { return std::to_string(v); }
std::string settingText(long long v) { return std::to_string(v); }
std::string settingText(double v) {
  std::ostringstream out;
  out << v;
  return out.str();
}
std::string settingText(float v) { return settingText(static_cast<double>(v)); }
std::string settingText(const std::string& v) { return v; }
std::string settingText(OptimizerPatience v) {
  return v == OptimizerPatience::BALANCED ? "BALANCED" : v == OptimizerPatience::PATIENT ? "PATIENT" : "EXHAUSTIVE";
}
std::string settingText(RouterScoringVersion v) {
  return v == RouterScoringVersion::V1_LEGACY ? "V1_LEGACY" : "V2_CONTINUOUS";
}
std::string settingText(OptimizerScoringVersion v) {
  return v == OptimizerScoringVersion::V1_LEGACY ? "V1_LEGACY" : "V2_LOWER_BOUND";
}
template <typename V>
std::string settingText(const std::vector<V>& v) {
  std::string out;
  for (const V& e : v) out += (out.empty() ? "" : ",") + settingText(e);
  return out;
}
template <typename V>
std::optional<std::string> settingValue(const std::optional<V>& v) {
  if (!v) return std::nullopt;
  return settingText(*v);
}

template <typename T>
void walkFields(const T* obj, const std::vector<Field<T>>& fields, const std::string& prefix,
                std::vector<SettingEntry>& out) {
  for (const Field<T>& field : fields) {
    if (!field.walk) continue;
    field.walk(obj, prefix.empty() ? std::string(field.serialized) : prefix + "." + field.serialized, out);
  }
}

template <typename T>
void applyPath(T& obj, const std::vector<Field<T>>& fields, const Path& path, size_t index, const std::string& value) {
  const std::string& segment = path[index];
  for (const Field<T>& field : fields) {
    if (!nameMatches(segment, field.serialized, field.name)) continue;
    bool last = index == path.size() - 1;
    if (last && field.nested) {
      throw std::invalid_argument("Can not set object field " + std::string(field.name) + " from a string");
    }
    if (!last && !field.nested) {
      return;  // Java: descends into a String / boxed value, which has no such field -> exception
    }
    field.apply(obj, path, index + 1, value);
    return;
  }
  throw std::invalid_argument("No field found with name or SerializedName: " + segment);
}

#define LEAF(T, ser, member, conv)                                                                   \
  Field<T> {                                                                                          \
    ser, #member, [](T& o, const Path&, size_t, const std::string& v) { o.member = conv(v); }, false, \
        [](const T* o, const std::string& p, std::vector<SettingEntry>& out) {                        \
          out.push_back(SettingEntry{p, settingTypeName(static_cast<const decltype(T::member)*>(nullptr)), \
                                     o != nullptr ? settingValue(o->member) : std::nullopt});         \
        }                                                                                             \
  }

#define NESTED(T, ser, member, fieldsFn)                                                \
  Field<T> {                                                                            \
    ser, #member,                                                                       \
        [](T& o, const Path& p, size_t i, const std::string& v) {                       \
          if (!o.member) o.member.emplace();                                            \
          applyPath(*o.member, fieldsFn(), p, i, v);                                    \
        },                                                                              \
        true,                                                                           \
        [](const T* o, const std::string& p, std::vector<SettingEntry>& out) {          \
          walkFields(o != nullptr && o->member ? &*o->member : nullptr, fieldsFn(), p, out); \
        }                                                                               \
  }

std::string asString(const std::string& v) { return v; }

const std::vector<Field<AutorouterSettings>>& autorouterFields() {
  using T = AutorouterSettings;
  static const std::vector<Field<T>> f = {
      LEAF(T, "enabled", enabled, parseBool),
      LEAF(T, "algorithm", algorithm, asString),
      LEAF(T, "max_passes", maxPasses, parseInt),
      LEAF(T, "stagnation_pass_limit", stagnationPassLimit, parseInt),
      LEAF(T, "max_items", maxItems, parseInt),
      LEAF(T, "max_threads", maxThreads, parseInt),
      LEAF(T, "save_intermediate_stages", saveIntermediateStages, parseBool),
      LEAF(T, "ignore_net_classes", ignoreNetClasses, parseStrings),
      LEAF(T, "priority_net_classes", priorityNetClasses, parseStrings),
      LEAF(T, "priority_via_costs", priorityViaCosts, parseInt),
      LEAF(T, "start_necked", startNecked, parseBool),
      LEAF(T, "fallback_strategies", fallbackStrategies, asString),
      LEAF(T, "explore_fallback_strategies", exploreFallbackStrategies, asString),
      LEAF(T, "smd_net_via_cost_factor", smdNetViaCostFactor, parseDouble),
      LEAF(T, "residual_repair_max_open", residualRepairMaxOpen, parseInt),
      LEAF(T, "explore_patience", explorePatience, parseInt),
      LEAF(T, "item_order_seed", itemOrderSeed, parseInt),
      LEAF(T, "plane_as_priority", planeAsPriority, parseBool),
      LEAF(T, "plane_share_gap_um", planeShareGapUm, parseDouble),
      LEAF(T, "via_in_pad", viaInPad, parseBool),
      LEAF(T, "via_touching_pad", viaTouchingPad, parseBool),
      LEAF(T, "via_centre_of_gravity", viaCentreOfGravity, parseBool),
      LEAF(T, "fanout_via_pad_gap", fanoutViaPadGap, parseDouble),
      LEAF(T, "ball_escape_order", ballEscapeOrder, asString),
      LEAF(T, "exit_stubs", exitStubs, parseBool),
      LEAF(T, "zoned", zoned, parseBool),
      LEAF(T, "zoned_persistence", zonedPersistence, parseDouble),
      LEAF(T, "zoned_min_connections", zonedMinConnections, parseInt),
      LEAF(T, "prefer_inner_planes", preferInnerPlanes, parseBool),
  };
  return f;
}

OptimizerPatience parsePatience(const std::string& v) {
  return parseEnum<OptimizerPatience>(
      v, {{"BALANCED", OptimizerPatience::BALANCED}, {"PATIENT", OptimizerPatience::PATIENT},
          {"EXHAUSTIVE", OptimizerPatience::EXHAUSTIVE}});
}

float parseFloat(const std::string& v) { return static_cast<float>(parseDouble(v)); }

const std::vector<Field<OptimizerSettings>>& optimizerFields() {
  using T = OptimizerSettings;
  static const std::vector<Field<T>> f = {
      LEAF(T, "enabled", enabled, parseBool),
      LEAF(T, "algorithm", algorithm, asString),
      LEAF(T, "max_passes", maxPasses, parseInt),
      LEAF(T, "max_items", maxItems, parseInt),
      LEAF(T, "max_threads", maxThreads, parseInt),
      LEAF(T, "patience", patience, parsePatience),
      LEAF(T, "improvement_threshold", optimizationImprovementThreshold, parseFloat),
      LEAF(T, "enable_preflight_guards", enablePreflightGuards, parseBool),
      LEAF(T, "max_consecutive_failures", maxConsecutiveFailures, parseInt),
      LEAF(T, "max_consecutive_failures_pass1", maxConsecutiveFailuresPass1, parseInt),
      LEAF(T, "additional_ripup_cost_factor_at_start", additionalRipupCostFactorAtStart, parseInt),
      LEAF(T, "keep_increased_ripup_costs", keepIncreasedRipupCosts, parseBool),
      LEAF(T, "via_nudge_enabled", viaNudgeEnabled, parseBool),
      LEAF(T, "step_slide_enabled", stepSlideEnabled, parseBool),
      LEAF(T, "trace_ripup_cost_factor", traceRipupCostFactor, parseFloat),
      LEAF(T, "max_autoroute_passes", maxAutoroutePasses, parseInt),
      LEAF(T, "timeout", timeoutString, asString),
  };
  return f;
}

const std::vector<Field<FanoutSettings>>& fanoutFields() {
  using T = FanoutSettings;
  static const std::vector<Field<T>> f = {
      LEAF(T, "enabled", enabled, parseBool),
      LEAF(T, "max_passes", maxPasses, parseInt),
      LEAF(T, "max_items", maxItems, parseInt),
      LEAF(T, "max_milliseconds_per_pin", maxMillisecondsPerPin, parseLong),
      LEAF(T, "ripup_allowed", ripupAllowed, parseBool),
      LEAF(T, "min_escape_length_mm", minEscapeLengthMm, parseDouble),
      LEAF(T, "max_escape_length_mm", maxEscapeLengthMm, parseDouble),
      LEAF(T, "start_via_diameter_mm", startViaDiameterMm, parseDouble),
      LEAF(T, "end_via_diameter_mm", endViaDiameterMm, parseDouble),
      LEAF(T, "pin_sorting_order", pinSortingOrder, asString),
      LEAF(T, "fallback_to_board_vias", fallbackToBoardVias, parseBool),
      LEAF(T, "retry_without_escape_window", retryWithoutEscapeWindow, parseBool),
      LEAF(T, "strategy", strategy, asString),
      LEAF(T, "two_layer_bga", twoLayerBga, asString),
      LEAF(T, "timeout", timeoutString, asString),
      LEAF(T, "bga_escape_enabled", bgaEscapeEnabled, parseBool),
      LEAF(T, "bga_escape_min_pins", bgaEscapeMinPins, parseInt),
  };
  return f;
}

const std::vector<Field<RoutingCostSettings>>& costFields() {
  using T = RoutingCostSettings;
  static const std::vector<Field<T>> f = {
      LEAF(T, "preferred_direction_trace_cost", preferredDirectionTraceCost, parseDoubles),
      LEAF(T, "undesired_direction_trace_cost", undesiredDirectionTraceCost, parseDoubles),
      LEAF(T, "default_preferred_direction_trace_cost", defaultPreferredDirectionTraceCost, parseDouble),
      LEAF(T, "default_undesired_direction_trace_cost", defaultUndesiredDirectionTraceCost, parseDouble),
      LEAF(T, "via_costs", viaCosts, parseInt),
      LEAF(T, "plane_via_costs", planeViaCosts, parseInt),
      LEAF(T, "start_ripup_costs", startRipupCosts, parseInt),
      LEAF(T, "default_bend_cost", defaultBendCost, parseDouble),
      LEAF(T, "unrouted_net_penalty", unroutedNetPenalty, parseFloat),
      LEAF(T, "clearance_violation_penalty", clearanceViolationPenalty, parseFloat),
      LEAF(T, "bend_penalty", bendPenalty, parseFloat),
  };
  return f;
}

RouterScoringVersion parseRouterVersion(const std::string& v) {
  return parseEnum<RouterScoringVersion>(
      v, {{"V1_LEGACY", RouterScoringVersion::V1_LEGACY}, {"V2_CONTINUOUS", RouterScoringVersion::V2_CONTINUOUS}});
}

OptimizerScoringVersion parseOptimizerVersion(const std::string& v) {
  return parseEnum<OptimizerScoringVersion>(v, {{"V1_LEGACY", OptimizerScoringVersion::V1_LEGACY},
                                                {"V2_LOWER_BOUND", OptimizerScoringVersion::V2_LOWER_BOUND}});
}

const std::vector<Field<RouterScoreSettings>>& routerScoreFields() {
  using T = RouterScoreSettings;
  static const std::vector<Field<T>> f = {
      LEAF(T, "version", version, parseRouterVersion),
      LEAF(T, "unrouted_connection_weight", unroutedConnectionWeight, parseFloat),
      LEAF(T, "unrouted_free_fraction", unroutedFreeFraction, parseFloat),
      LEAF(T, "unrouted_first_half_weight", unroutedFirstHalfWeight, parseFloat),
      LEAF(T, "unrouted_second_half_weight", unroutedSecondHalfWeight, parseFloat),
      LEAF(T, "clearance_violation_count_weight", clearanceViolationCountWeight, parseFloat),
      LEAF(T, "clearance_violation_depth_weight", clearanceViolationDepthWeight, parseFloat),
      LEAF(T, "clearance_violation_depth_scale", clearanceViolationDepthScale, parseFloat),
  };
  return f;
}

const std::vector<Field<OptimizerScoreSettings>>& optimizerScoreFields() {
  using T = OptimizerScoreSettings;
  static const std::vector<Field<T>> f = {
      LEAF(T, "version", version, parseOptimizerVersion),
      LEAF(T, "excess_wire_length_weight", excessWireLengthWeight, parseFloat),
      LEAF(T, "excess_via_weight", excessViaWeight, parseFloat),
      LEAF(T, "excess_bend_weight", excessBendWeight, parseFloat),
      LEAF(T, "length_floor", lengthFloor, parseFloat),
      LEAF(T, "difficulty_scale_floor", difficultyScaleFloor, parseFloat),
  };
  return f;
}

const std::vector<Field<RouterSettings>>& routerFields() {
  using T = RouterSettings;
  static const std::vector<Field<T>> f = {
      NESTED(T, "autorouter", autorouter, autorouterFields),
      NESTED(T, "fanout", fanout, fanoutFields),
      LEAF(T, "copper_to_edge_clearance_um", copperToEdgeClearanceUm, parseDouble),
      LEAF(T, "hole_clearance_um", holeClearanceUm, parseDouble),
      LEAF(T, "hole_to_hole_um", holeToHoleUm, parseDouble),
      LEAF(T, "clearance_tolerance_um", clearanceToleranceUm, parseDouble),
      LEAF(T, "drc_epsilon_um", drcEpsilonUm, parseDouble),
      LEAF(T, "plane_nets", planeNets, parseStrings),
      LEAF(T, "plane_as_obstacle", planeAsObstacle, parseBool),
      LEAF(T, "meander_min_amplitude_mm", meanderMinAmplitudeMm, parseDouble),
      LEAF(T, "meander_max_amplitude_mm", meanderMaxAmplitudeMm, parseDouble),
      LEAF(T, "meander_spacing_mm", meanderSpacingMm, parseDouble),
      LEAF(T, "meander_corner_style", meanderCornerStyle, asString),
      LEAF(T, "meander_radius_percentage", meanderRadiusPercentage, parseDouble),
      LEAF(T, "meander_single_sided", meanderSingleSided, parseBool),
      LEAF(T, "neck_width_um", neckWidthUm, parseDouble),
      LEAF(T, "exact_copper", exactCopper, parseBool),
      LEAF(T, "strict_drc", strictDrc, parseBool),
      LEAF(T, "fix_kicad_footprints", fixKicadFootprints, parseBool),
      LEAF(T, "job_timeout", jobTimeoutString, asString),
      Field<T>{"layers", "layers",
               [](T&, const Path&, size_t, const std::string&) {
                 throw std::invalid_argument("array settings paths (layers) are not supported");
               },
               true},
      LEAF(T, "validation_warnings", validationWarnings, parseStrings),
      LEAF(T, "trace_pull_tight_accuracy", tracePullTightAccuracy, parseInt),
      LEAF(T, "allowed_via_types", viasAllowed, parseBool),
      LEAF(T, "automatic_neckdown", automaticNeckdown, parseBool),
      NESTED(T, "optimizer", optimizer, optimizerFields),
      NESTED(T, "scoring", scoring, costFields),
      NESTED(T, "router_scoring", routerScoring, routerScoreFields),
      NESTED(T, "optimizer_scoring", optimizerScoring, optimizerScoreFields),
      LEAF(T, "max_threads", maxThreads, parseInt),
      LEAF(T, "result_json", resultJsonPath, asString),
  };
  return f;
}

#undef LEAF
#undef NESTED

void warnDeprecatedFlag(const std::string& flag, const std::string& replacement) {
  logger::warn("The '" + flag + "' command-line flag is deprecated and will be removed in a future release; use '" +
               replacement + "' instead.");
}

bool isZeroOrNegativeInteger(const std::string& value) {
  // Integer.decode: optional sign, then decimal, 0x / # hex or 0 octal digits.
  static const std::regex re("([+-]?)(0[xX][0-9a-fA-F]+|#[0-9a-fA-F]+|0[0-7]*|[1-9][0-9]*)");
  std::smatch m;
  std::string v = trimmed(value);
  if (!std::regex_match(v, m, re)) {
    return false;
  }
  std::string digits = m[2].str();
  long long magnitude;
  if (digits.size() > 1 && (digits[1] == 'x' || digits[1] == 'X')) {
    magnitude = std::stoll(digits.substr(2), nullptr, 16);
  } else if (digits[0] == '#') {
    magnitude = std::stoll(digits.substr(1), nullptr, 16);
  } else if (digits.size() > 1 && digits[0] == '0') {
    magnitude = std::stoll(digits, nullptr, 8);
  } else {
    magnitude = std::stoll(digits);
  }
  if (m[1].str() == "-") {
    magnitude = -magnitude;
  }
  return magnitude <= 0;
}

std::string canonicalCliPath(const std::string& relative) {
  std::string path = javaToLowerCase(relative);
  if (path == "enabled" || path == "max_passes" || path == "algorithm" || path == "max_items" ||
      path == "save_intermediate_stages" || path == "ignore_net_classes" || path == "stagnation_pass_limit") {
    return "autorouter." + path;
  }
  return relative;
}

}  // namespace

void CliSettings::setFieldValue(RouterSettings& settings, const std::string& propertyPath, const std::string& value) {
  Path path;
  std::string current;
  for (char c : propertyPath) {
    if (c == '.' || c == ':' || c == '-') {
      path.push_back(current);
      current.clear();
    } else {
      current += c;
    }
  }
  path.push_back(current);
  // Java String.split drops trailing empty strings.
  while (path.size() > 1 && path.back().empty()) path.pop_back();
  applyPath(settings, routerFields(), path, 0, value);
}

CliSettings::CliSettings(const std::vector<std::string>& args) { settings_ = parseArguments(args); }

RouterSettings CliSettings::parseArguments(const std::vector<std::string>& args) {
  RouterSettings settings;
  bool hasDesignInputArgument = false;
  bool hasDesignOutputArgument = false;
  bool hasExplicitRouterEnabledArgument = false;
  static const std::regex signedInt("-?\\d+");
  for (size_t i = 0; i < args.size(); i++) {
    const std::string& arg = args[i];
    if (arg.rfind("--", 0) == 0) {
      size_t eq = arg.find('=');
      if (eq != std::string::npos) {
        std::string propertyName = arg.substr(2, eq - 2);
        std::string value = arg.substr(eq + 1);
        if (propertyName == "router.enabled" || propertyName == "router.autorouter.enabled") {
          hasExplicitRouterEnabledArgument = true;
        }
        if (propertyName.rfind("router.", 0) == 0 || propertyName.rfind("optimizer.", 0) == 0) {
          applyRouterSetting(settings, propertyName, value);
        }
      }
    } else if (arg.rfind("-", 0) == 0) {
      std::string flag = arg.substr(1);
      const std::string* next = i + 1 < args.size() ? &args[i + 1] : nullptr;
      bool signedNumber = flag == "mt" && next != nullptr && std::regex_match(*next, signedInt);
      std::string value;
      if (next != nullptr && (next->rfind("-", 0) != 0 || signedNumber)) {
        value = args[++i];
      }
      if (flag == "de") {
        hasDesignInputArgument = true;
      } else if (flag == "do") {
        hasDesignOutputArgument = true;
      }
      if (flag == "mp") {
        warnDeprecatedFlag("-mp", "--router.autorouter.max_passes");
      } else if (flag == "mt") {
        if (isZeroOrNegativeInteger(value)) {
          warnDeprecatedFlag("-mt", "--router.optimizer.enabled=false");
          applyRouterSetting(settings, "router.optimizer.enabled", "false");
          continue;
        }
        warnDeprecatedFlag("-mt", "--router.max_threads=<n>");
      } else if (flag == "oit") {
        warnDeprecatedFlag("-oit", "--router.optimizer.improvement_threshold");
      } else if (flag == "inc") {
        warnDeprecatedFlag("-inc", "--router.autorouter.ignore_net_classes");
      } else if (flag == "spl") {
        warnDeprecatedFlag("-spl", "--router.autorouter.stagnation_pass_limit");
      } else if (flag == "is") {
        warnDeprecatedFlag("-is", "--router.optimizer.item_selection_strategy");
        // The item selection strategy is not ported (SEQUENTIAL only).
        logger::warn("The '-is' flag is ignored: only the sequential item selection strategy is available.");
        continue;
      } else if (flag == "us" || flag == "hr") {
        logger::warn("The '-" + flag +
                     "' command-line flag no longer has any effect: the optimizer only has the global optimal board "
                     "update strategy.");
        continue;
      } else if (flag == "im") {
        logger::warn(
            "The '-im' command-line flag no longer has any effect: intermediate stages are not saved and routing "
            "cannot be resumed from them.");
        continue;
      }
      std::string propertyName;
      if (flag == "mp") propertyName = "router.autorouter.max_passes";
      else if (flag == "mt") propertyName = "router.max_threads";
      else if (flag == "spl") propertyName = "router.autorouter.stagnation_pass_limit";
      else if (flag == "inc") propertyName = "router.autorouter.ignore_net_classes";
      else if (flag == "oit") propertyName = "router.optimizer.improvement_threshold";
      if (!propertyName.empty()) {
        applyRouterSetting(settings, propertyName, value);
      }
    }
  }
  if (hasDesignInputArgument && hasDesignOutputArgument && !hasExplicitRouterEnabledArgument) {
    if (!settings.autorouter) settings.autorouter.emplace();
    settings.autorouter->enabled = true;
    logger::debug("Applied CLI router setting: router.autorouter.enabled = true (implicit from -de/-do batch mode)");
  }
  return settings;
}

void CliSettings::applyRouterSetting(RouterSettings& settings, const std::string& propertyName, std::string value) {
  try {
    value = applyRouterSettingOrThrow(settings, propertyName, value);
    parsedArguments_[propertyName] = value;
    logger::debug("Applied CLI router setting: " + propertyName + " = " + value);
  } catch (const std::exception& e) {
    logger::warn("Failed to apply CLI router setting: " + propertyName + ": " + e.what());
  }
}

std::string CliSettings::applyRouterSettingOrThrow(RouterSettings& settings, const std::string& propertyName,
                                                   std::string value) {
  {
    std::string fieldPath = propertyName.rfind("router.", 0) == 0 ? propertyName.substr(7) : propertyName;
    if (fieldPath == "scoring.version") {
      fieldPath = "routerScoring.version";
    } else if (propertyName == "optimizer.scoring.version") {
      fieldPath = "optimizerScoring.version";
    } else if (propertyName.rfind("router.", 0) == 0) {
      std::string relative = propertyName.substr(7);
      std::string canonical = canonicalCliPath(relative);
      if (canonical != relative) {
        logger::warn("Deprecated settings path 'router." + relative + "'; use 'router." + canonical +
                     "' instead. The old path will be removed in a future release.");
      }
      fieldPath = canonical;
    }
    if (fieldPath.size() >= 8 && fieldPath.compare(fieldPath.size() - 8, 8, ".version") == 0) {
      std::string v = javaToLowerCase(trimmed(value));
      if (v == "v1" || v == "legacy") {
        value = "V1_LEGACY";
      } else if (v == "v2" || v == "continuous") {
        value = fieldPath.rfind("optimizer", 0) == 0 ? "V2_LOWER_BOUND" : "V2_CONTINUOUS";
      } else if (v == "lower_bound" || v == "lower-bound") {
        value = "V2_LOWER_BOUND";
      }
    }
    auto endsWith = [&fieldPath](const std::string& suffix) {
      return fieldPath.size() >= suffix.size() &&
             fieldPath.compare(fieldPath.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    if (propertyName == "router.optimizer.improvement_threshold" || endsWith("improvement_threshold") ||
        endsWith("optimizationImprovementThreshold")) {
      std::optional<double> parsed = javaParseDouble(trimmed(value));
      if (parsed) {
        float f = static_cast<float>(*parsed);
        if (f > 0.0F && f < 1.0F) {
          value = javaFloatToString(f * 100.0F);
        }
      }
    }
    setFieldValue(settings, fieldPath, value);
  }
  return value;
}

}  // namespace sources

std::vector<SettingEntry> listSettings(const RouterSettings& settings) {
  std::vector<SettingEntry> out;
  sources::walkFields(&settings, sources::routerFields(), "", out);
  return out;
}

}  // namespace freerouting::settings
