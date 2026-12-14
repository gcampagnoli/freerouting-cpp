#pragma once
// Draws a BoardSnapshot with the Java default colors (gui/rendering/BoardPalette): layers from the
// bottom up so the top layer is in front, vias, the board outline, zone rectangles, the ratsnest of
// the open connections (white) and the clearance violations (magenta boxes), under a header with
// the counts. PNG through Raster, or SVG text.

#include "freerouting/debugview/BoardSnapshot.hpp"
#include "freerouting/debugview/Raster.hpp"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::debugview {

struct RenderOptions {
  /// Window in mm (x0, y0, x1, y1); default the zone of a zone copy, else the board outline.
  std::optional<std::array<double, 4>> window;
  int widthPx = 1200;
  int maxHeightPx = 1600;
  std::vector<int> layers;  // empty: all
  bool ratsnest = true;
  bool violations = true;
  bool zones = true;
  bool componentNames = false;
  bool header = true;
  /// Text next to each zone rectangle (zone id -> text), e.g. its counts.
  std::map<int, std::string> zoneLabels;
  /// Extra header lines.
  std::vector<std::string> notes;
};

/// The window rendered for these options (mm).
std::array<double, 4> renderWindow(const BoardSnapshot& snapshot, const RenderOptions& options);

/// The header lines (counts) of a snapshot.
std::vector<std::string> headerLines(const BoardSnapshot& snapshot);

Raster renderRaster(const BoardSnapshot& snapshot, const RenderOptions& options);
std::string renderSvg(const BoardSnapshot& snapshot, const RenderOptions& options);

}  // namespace freerouting::debugview
