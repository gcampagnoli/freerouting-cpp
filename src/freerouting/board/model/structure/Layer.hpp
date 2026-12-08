#pragma once
// Port of app.freerouting.board.model.structure.Layer

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace freerouting::board::model::structure {

/// Describes the structure of a board layer.
class Layer {
 public:
  Layer(std::string name, bool isSignal, std::optional<double> zMm = std::nullopt)
      : name(std::move(name)), isSignal(isSignal), zMm(zMm) {
    if (zMm && !std::isfinite(*zMm)) {
      throw std::invalid_argument("Layer Z position must be finite, got: " + std::to_string(*zMm));
    }
  }

  /// The name of the layer.
  const std::string name;
  /// True, if this is a signal layer, which can be used for routing.
  const bool isSignal;
  /// Z position of the layer in mm (from the DSN stackup), if known.
  const std::optional<double> zMm;

  std::string toString() const { return name; }
};

}  // namespace freerouting::board::model::structure
