#pragma once
// Port of app.freerouting.autoroute.AutorouteAttemptState and AutorouteAttemptResult

#include "freerouting/autoroute/FailureReason.hpp"

#include <optional>
#include <string>

namespace freerouting::autoroute {

enum class AutorouteAttemptState {
  UNKNOWN,
  SKIPPED,
  NO_UNCONNECTED_NETS,
  CONNECTED_TO_PLANE,
  ALREADY_CONNECTED,
  NO_CONNECTIONS,
  ROUTED,
  FAILED,
  INSERT_ERROR
};

const char* toString(AutorouteAttemptState state);

/// The result of one autoroute attempt. failureReason is nullopt for Java null.
struct AutorouteAttemptResult {
  explicit AutorouteAttemptResult(AutorouteAttemptState state) : state(state) {}
  AutorouteAttemptResult(AutorouteAttemptState state, std::string details,
                         std::optional<FailureReason> failureReason = std::nullopt)
      : state(state), details(std::move(details)), failureReason(std::move(failureReason)) {}

  AutorouteAttemptState state;
  std::string details;
  std::optional<FailureReason> failureReason;

  /// STATE: details
  std::string toString() const;
};

}  // namespace freerouting::autoroute
