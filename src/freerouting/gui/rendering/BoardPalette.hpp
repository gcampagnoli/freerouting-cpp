#pragma once
// Default colors of the board drawing: port of the defaults of app.freerouting.gui.rendering
// ItemColorTableModel (per layer), OtherColorTableModel and ColorIntensityTable. First piece of the
// GUI port: the debug view (src/freerouting/debugview) draws with it, the gtkmm front end will too.
// The Swing table models (editing, persistence, locale) are not ported.

#include <cstdint>
#include <vector>

namespace freerouting::gui::rendering {

struct Rgb {
  uint8_t r = 0, g = 0, b = 0;
  constexpr bool operator==(const Rgb& o) const { return r == o.r && g == o.g && b == o.b; }
  /// This color at the intensity over the background (Java draws with alpha = intensity).
  Rgb over(const Rgb& background, double intensity) const;
};

/// Colors of the items of one layer (ItemColorTableModel row).
struct LayerColors {
  Rgb traces;
  Rgb fixedTraces;
  Rgb vias;
  Rgb fixedVias;
  Rgb pins;
  Rgb conductionAreas;
  Rgb keepouts;
  Rgb viaKeepouts;
  Rgb placeKeepouts;
};

/// OtherColorTableModel.
struct OtherColors {
  Rgb background{0, 16, 35};
  Rgb highlight{255, 255, 255};
  Rgb incompletes{255, 255, 255};
  Rgb outline{100, 150, 255};
  Rgb violations{255, 0, 255};
  Rgb componentFront{255, 38, 226};
  Rgb componentBack{38, 233, 255};
  Rgb lengthMatchingArea{0, 255, 0};
  Rgb drillHole{0, 0, 0};
};

/// ColorIntensityTable.
struct Intensities {
  double traces = 1.0;
  double vias = 1.0;
  double pins = 1.0;
  double conductionAreas = 0.2;
  double keepouts = 0.2;
  double viaKeepouts = 0.2;
  double placeKeepouts = 0.2;
  double componentOutlines = 1.0;
  double highlight = 0.8;
  double incompletes = 1.0;
  double lengthMatchingAreas = 0.1;
  double drillHoles = 1.0;
};

struct BoardPalette {
  std::vector<LayerColors> layers;
  OtherColors other;
  Intensities intensities;

  /// The Java defaults for a layer stack (isSignal per layer, top first).
  static BoardPalette defaults(const std::vector<bool>& isSignal);
};

}  // namespace freerouting::gui::rendering
