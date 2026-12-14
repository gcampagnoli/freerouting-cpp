#pragma once
// Small indexed-color raster for the debug view: filled polygons and circles, thick lines, 5x7
// text, and a PNG encoder (palette image, own zlib/deflate with fixed Huffman codes and LZ77) so
// the build needs no image library. No antialiasing: the few colors keep the PNG small.

#include "freerouting/gui/rendering/BoardPalette.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace freerouting::debugview {

using gui::rendering::Rgb;

class Raster {
 public:
  Raster(int width, int height, Rgb background);

  int width() const { return width_; }
  int height() const { return height_; }

  /// Even-odd fill of a polygon (pixel coordinates, x y pairs).
  void fillPolygon(const std::vector<double>& xy, Rgb color);
  void fillCircle(double cx, double cy, double radius, Rgb color);
  void strokeCircle(double cx, double cy, double radius, double width, Rgb color);
  /// A segment of the given width with round ends.
  void line(double x0, double y0, double x1, double y1, double width, Rgb color);
  void strokeRect(double x0, double y0, double x1, double y1, double width, Rgb color);
  void fillRect(double x0, double y0, double x1, double y1, Rgb color);
  /// 5x7 font scaled by scale; lower case is drawn upper case. Returns the width drawn.
  int text(int x, int y, const std::string& text, Rgb color, int scale = 1);
  static int textWidth(const std::string& text, int scale = 1) { return static_cast<int>(text.size()) * 6 * scale; }

  std::string encodePng() const;

 private:
  uint8_t index(Rgb color);
  void span(int y, int x0, int x1, uint8_t c);

  int width_;
  int height_;
  std::vector<uint8_t> pixels_;
  std::vector<Rgb> palette_;
};

/// zlib stream of data (fixed Huffman deflate); exposed for the tests.
std::string zlibCompress(const std::string& data);

}  // namespace freerouting::debugview
