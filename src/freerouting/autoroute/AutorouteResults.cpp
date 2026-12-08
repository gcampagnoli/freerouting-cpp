// Implementation of AutorouteAttemptState / AutorouteAttemptResult / FailureReason helpers.

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/FailureReason.hpp"

#include <algorithm>
#include <cctype>

namespace freerouting::autoroute {

const char* toString(AutorouteAttemptState state) {
  switch (state) {
    case AutorouteAttemptState::UNKNOWN: return "UNKNOWN";
    case AutorouteAttemptState::SKIPPED: return "SKIPPED";
    case AutorouteAttemptState::NO_UNCONNECTED_NETS: return "NO_UNCONNECTED_NETS";
    case AutorouteAttemptState::CONNECTED_TO_PLANE: return "CONNECTED_TO_PLANE";
    case AutorouteAttemptState::ALREADY_CONNECTED: return "ALREADY_CONNECTED";
    case AutorouteAttemptState::NO_CONNECTIONS: return "NO_CONNECTIONS";
    case AutorouteAttemptState::ROUTED: return "ROUTED";
    case AutorouteAttemptState::FAILED: return "FAILED";
    case AutorouteAttemptState::INSERT_ERROR: return "INSERT_ERROR";
  }
  return "UNKNOWN";
}

std::string AutorouteAttemptResult::toString() const {
  return std::string(autoroute::toString(state)) + ": " + details;
}

namespace {

struct FailureTypeInfo {
  const char* name;
  FailureReason::FailureCategory category;
  bool retryableWithRipup;
  bool permanentBoardOrRuleBlocker;
};

const FailureTypeInfo& info(FailureReason::FailureType type) {
  using C = FailureReason::FailureCategory;
  static const FailureTypeInfo infos[] = {
      {"CLEARANCE_WALKED_EXHAUSTED", C::CONGESTION, true, false},
      {"TIME_LIMIT_EXCEEDED", C::INTERRUPTED, false, false},
      {"INITIALIZATION_FAILED", C::INTERNAL, false, false},
      {"NO_VALID_DESTINATION_ITEMS", C::DESIGN, false, true},
      {"START_PIN_ESCAPE_FAILED", C::CONGESTION, true, false},
      {"VIA_PLACEMENT_BLOCKED", C::CONGESTION, true, false},
      {"MAX_RIPUP_DEPTH_REACHED", C::CONGESTION, true, false},
      {"LAYER_RESTRICTION_CONFLICT", C::RULES, false, true},
      {"CONNECTION_INSERTION_FAILED", C::INTERNAL, false, false},
      {"STRICT_DRC_REJECTED", C::CONGESTION, true, false},
      {"UNEXPECTED_EXCEPTION", C::INTERNAL, false, false},
      {"TRACE_WIDTH_TOO_WIDE", C::RULES, false, true},
      {"RIPUP_DISALLOWED", C::CONGESTION, true, false},
      {"RIPUP_BLOCKED", C::CONGESTION, true, false},
      {"DESIGN_BLOCKED", C::DESIGN, false, true},
  };
  return infos[static_cast<int>(type)];
}

std::string lowerName(FailureReason::FailureType type) {
  std::string result = info(type).name;
  std::transform(result.begin(), result.end(), result.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return result;
}

}  // namespace

const char* FailureReason::name(FailureType type) { return info(type).name; }

FailureReason::FailureCategory FailureReason::category(FailureType type) { return info(type).category; }

bool FailureReason::isRetryableWithRipup(FailureType type) { return info(type).retryableWithRipup; }

bool FailureReason::isPermanentBoardOrRuleBlocker(FailureType type) {
  return info(type).permanentBoardOrRuleBlocker;
}

std::string FailureReason::messageKey(FailureType type) { return "failure_type_" + lowerName(type); }

std::string FailureReason::guidanceKey(FailureType type) { return "failure_guidance_" + lowerName(type); }

}  // namespace freerouting::autoroute
