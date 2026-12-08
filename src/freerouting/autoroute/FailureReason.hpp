#pragma once
// Port of app.freerouting.autoroute.FailureReason (a Java record)

#include "freerouting/java_compat.hpp"

#include <optional>
#include <string>

namespace freerouting::autoroute {

/// Why a connection could not be routed.
struct FailureReason {
  enum class FailureCategory { DESIGN, RULES, CONGESTION, INTERRUPTED, INTERNAL };

  enum class FailureType {
    CLEARANCE_WALKED_EXHAUSTED,
    TIME_LIMIT_EXCEEDED,
    INITIALIZATION_FAILED,
    NO_VALID_DESTINATION_ITEMS,
    START_PIN_ESCAPE_FAILED,
    VIA_PLACEMENT_BLOCKED,
    MAX_RIPUP_DEPTH_REACHED,
    LAYER_RESTRICTION_CONFLICT,
    CONNECTION_INSERTION_FAILED,
    STRICT_DRC_REJECTED,
    UNEXPECTED_EXCEPTION,
    TRACE_WIDTH_TOO_WIDE,
    RIPUP_DISALLOWED,
    RIPUP_BLOCKED,
    DESIGN_BLOCKED
  };

  struct FailureContext {
    std::optional<int> netNumber;
    std::optional<int> layerIndex;
    std::optional<int> attemptedVias;
    std::optional<int> rejectedStartDoors;
    std::optional<int> blockedObstacles;

    bool isEmpty() const {
      return !netNumber && !layerIndex && !attemptedVias && !rejectedStartDoors && !blockedObstacles;
    }
    bool operator==(const FailureContext&) const = default;
  };

  FailureReason(FailureType type, std::string description, FailureContext context = {})
      : type(type), description(std::move(description)), context(context) {}

  FailureType type;
  std::string description;
  FailureContext context;

  bool operator==(const FailureReason&) const = default;

  static const char* name(FailureType type);
  static FailureCategory category(FailureType type);
  static bool isRetryableWithRipup(FailureType type);
  static bool isPermanentBoardOrRuleBlocker(FailureType type);
  /// "failure_type_" + lower case name.
  static std::string messageKey(FailureType type);
  /// "failure_guidance_" + lower case name.
  static std::string guidanceKey(FailureType type);
};

}  // namespace freerouting::autoroute
