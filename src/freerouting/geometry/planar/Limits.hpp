#pragma once
// Port of app.freerouting.geometry.planar.Limits

#include "freerouting/java_compat.hpp"

#include <cmath>

namespace freerouting::geometry::planar {

/// Stores numerical limits and values used by planar geometry.
struct Limits {
  Limits() = delete;

  /// Upper bound (2^25) so that the product of two such integers fits in a double mantissa.
  static constexpr int CRIT_INT = 33554432;

  /// The biggest double (2^53) such that all smaller integers are represented exactly.
  static constexpr double CRIT_DOUBLE = 9007199254740992.0;

  static inline const BigInt CRIT_INT_BIG = BigInt(CRIT_INT);

  static inline const double sqrt2 = std::sqrt(2.0);
};

}  // namespace freerouting::geometry::planar
