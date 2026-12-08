#pragma once
// Port of app.freerouting.geometry.planar.Side

#include <string>

namespace freerouting::geometry::planar {

/// The three values ON_THE_LEFT, ON_THE_RIGHT, COLLINEAR.
enum class Side { ON_THE_LEFT, ON_THE_RIGHT, COLLINEAR };

namespace side {

/// ON_THE_LEFT if value > 0, ON_THE_RIGHT if value < 0, COLLINEAR if value == 0.
inline Side of(double value) {
  if (value > 0) return Side::ON_THE_LEFT;
  if (value < 0) return Side::ON_THE_RIGHT;
  return Side::COLLINEAR;
}

/// Returns the opposite side.
inline Side negate(Side s) {
  if (s == Side::ON_THE_LEFT) return Side::ON_THE_RIGHT;
  if (s == Side::ON_THE_RIGHT) return Side::ON_THE_LEFT;
  return s;
}

inline std::string toString(Side s) {
  switch (s) {
    case Side::ON_THE_LEFT: return "onTheLeft";
    case Side::ON_THE_RIGHT: return "onTheRight";
    default: return "collinear";
  }
}

}  // namespace side
}  // namespace freerouting::geometry::planar
