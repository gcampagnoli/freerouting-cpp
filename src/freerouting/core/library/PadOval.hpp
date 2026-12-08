#pragma once
// Port of app.freerouting.core.library.PadOval

#include "freerouting/geometry/planar/FloatPoint.hpp"

namespace freerouting::core::library {

/// Oval (stadium) pad shape: a segment from start to end with the given radius.
struct PadOval {
  geometry::planar::FloatPoint start;
  geometry::planar::FloatPoint end;
  double radius;
};

}  // namespace freerouting::core::library
