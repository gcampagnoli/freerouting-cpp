#pragma once
// Port of app.freerouting.autoroute.AutorouteDiagnostic

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <functional>
#include <stdexcept>

namespace freerouting::autoroute {

/// A shape the autorouter looked at, for visual diagnostics.
struct AutorouteDiagnostic {
  enum class Kind { FREE_SPACE_ROOM, OBSTACLE_ROOM, EXPANSION_DRILL };

  /// Java functional interface Sink.
  using Sink = std::function<void(const AutorouteDiagnostic&)>;

  AutorouteDiagnostic(Kind kind, geometry::planar::TileShapePtr shape, int layer, double intensity)
      : kind(kind), shape(std::move(shape)), layer(layer), intensity(intensity) {
    if (this->shape == nullptr) {
      throw std::invalid_argument("shape");
    }
    if (intensity < 0) {
      throw std::invalid_argument("intensity must not be negative");
    }
  }

  Kind kind;
  geometry::planar::TileShapePtr shape;
  int layer;
  double intensity;
};

}  // namespace freerouting::autoroute
