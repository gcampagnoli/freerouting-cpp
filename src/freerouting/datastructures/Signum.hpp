#pragma once
// Port of app.freerouting.datastructures.Signum

#include <string>

namespace freerouting::datastructures {

/// Implements the mathematical signum function.
enum class Signum { POSITIVE, NEGATIVE, ZERO };

namespace signum {

/// Returns the signum of value.
inline Signum of(double value) {
  if (value > 0) return Signum::POSITIVE;
  if (value < 0) return Signum::NEGATIVE;
  return Signum::ZERO;
}

/// Returns the signum of value as an int. Values are +1, 0 and -1.
inline int asInt(double value) {
  if (value > 0) return 1;
  if (value < 0) return -1;
  return 0;
}

/// Returns the opposite Signum.
inline Signum negate(Signum s) {
  if (s == Signum::POSITIVE) return Signum::NEGATIVE;
  if (s == Signum::NEGATIVE) return Signum::POSITIVE;
  return s;
}

inline std::string toString(Signum s) {
  switch (s) {
    case Signum::POSITIVE: return "positive";
    case Signum::NEGATIVE: return "negative";
    default: return "zero";
  }
}

}  // namespace signum
}  // namespace freerouting::datastructures
