// Port of the default colors of ItemColorTableModel, OtherColorTableModel and ColorIntensityTable.

#include "freerouting/gui/rendering/BoardPalette.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::gui::rendering {

Rgb Rgb::over(const Rgb& background, double intensity) const {
  intensity = std::clamp(intensity, 0.0, 1.0);
  auto mix = [&](uint8_t a, uint8_t b) {
    return static_cast<uint8_t>(std::lround(a * intensity + b * (1.0 - intensity)));
  };
  return Rgb{mix(r, background.r), mix(g, background.g), mix(b, background.b)};
}

BoardPalette BoardPalette::defaults(const std::vector<bool>& isSignal) {
  BoardPalette palette;
  const int rowCount = static_cast<int>(isSignal.size());
  int signalLayerNo = 0;
  for (int layer = 0; layer < rowCount; layer++) {
    LayerColors row;
    if (layer == 0) {  // F.Cu
      row.pins = {227, 183, 46};
      row.traces = {200, 52, 52};
      row.conductionAreas = {0, 150, 0};
      row.keepouts = {26, 196, 210};
      row.placeKeepouts = {150, 50, 0};
    } else if (layer == rowCount - 1) {  // B.Cu
      row.pins = {227, 183, 46};
      row.traces = {77, 127, 196};
      row.conductionAreas = {100, 100, 0};
      row.keepouts = {26, 196, 210};
      row.placeKeepouts = {160, 80, 0};
    } else {  // inner layers
      if (isSignal[static_cast<size_t>(layer)]) {
        switch (signalLayerNo % 6) {
          case 1: row.traces = {127, 200, 127}; break;
          case 2: row.traces = {206, 125, 44}; break;
          case 3: row.traces = {79, 203, 203}; break;
          case 4: row.traces = {219, 98, 139}; break;
          case 5: row.traces = {167, 165, 198}; break;
          default: row.traces = {40, 204, 217}; break;
        }
      } else {
        row.traces = {0, 0, 0};  // power layer
      }
      row.pins = {255, 150, 0};
      row.conductionAreas = {0, 200, 60};
      row.keepouts = {26, 196, 210};
      row.placeKeepouts = {150, 50, 0};
    }
    row.vias = {227, 183, 46};
    row.fixedVias = row.vias;
    row.fixedTraces = row.traces;
    row.viaKeepouts = {236, 236, 236};
    if (isSignal[static_cast<size_t>(layer)]) ++signalLayerNo;
    palette.layers.push_back(row);
  }
  return palette;
}

}  // namespace freerouting::gui::rendering
