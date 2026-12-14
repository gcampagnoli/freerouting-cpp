// Indexed raster, 5x7 font and PNG encoder of the debug view (see the header).

#include "freerouting/debugview/Raster.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace freerouting::debugview {

namespace {

// 5x7 glyphs, one byte per row, bit 4 = left column.
struct Glyph {
  char c;
  std::array<uint8_t, 7> rows;
};

constexpr Glyph kFont[] = {
    {' ', {0, 0, 0, 0, 0, 0, 0}},
    {'0', {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}},
    {'1', {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'2', {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}},
    {'3', {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E}},
    {'4', {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}},
    {'5', {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E}},
    {'6', {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}},
    {'7', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}},
    {'8', {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}},
    {'9', {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C}},
    {'A', {0x0E, 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11}},
    {'B', {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}},
    {'C', {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}},
    {'D', {0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C}},
    {'E', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}},
    {'F', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}},
    {'G', {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F}},
    {'H', {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}},
    {'I', {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'J', {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C}},
    {'K', {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}},
    {'L', {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}},
    {'M', {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}},
    {'N', {0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11}},
    {'O', {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'P', {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}},
    {'Q', {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}},
    {'R', {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}},
    {'S', {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E}},
    {'T', {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}},
    {'U', {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'V', {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04}},
    {'W', {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A}},
    {'X', {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}},
    {'Y', {0x11, 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04}},
    {'Z', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}},
    {'.', {0, 0, 0, 0, 0, 0x0C, 0x0C}},
    {',', {0, 0, 0, 0, 0x0C, 0x04, 0x08}},
    {':', {0, 0x0C, 0x0C, 0, 0x0C, 0x0C, 0}},
    {';', {0, 0x0C, 0x0C, 0, 0x0C, 0x04, 0x08}},
    {'-', {0, 0, 0, 0x1F, 0, 0, 0}},
    {'/', {0, 0x01, 0x02, 0x04, 0x08, 0x10, 0}},
    {'#', {0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A}},
    {'(', {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02}},
    {')', {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08}},
    {'[', {0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E}},
    {']', {0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E}},
    {'%', {0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03}},
    {'=', {0, 0, 0x1F, 0, 0x1F, 0, 0}},
    {'+', {0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0}},
    {'_', {0, 0, 0, 0, 0, 0, 0x1F}},
    {'>', {0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08}},
    {'<', {0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02}},
    {'*', {0, 0x04, 0x15, 0x0E, 0x15, 0x04, 0}},
    {'!', {0x04, 0x04, 0x04, 0x04, 0x04, 0, 0x04}},
    {'?', {0x0E, 0x11, 0x01, 0x02, 0x04, 0, 0x04}},
    {'\'', {0x0C, 0x04, 0x08, 0, 0, 0, 0}},
    {'"', {0x0A, 0x0A, 0, 0, 0, 0, 0}},
    {'|', {0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}},
};

const Glyph& glyphOf(char c) {
  if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
  for (const Glyph& g : kFont) {
    if (g.c == c) return g;
  }
  for (const Glyph& g : kFont) {
    if (g.c == '?') return g;
  }
  return kFont[0];
}

// ---- deflate (fixed Huffman) ----

class BitWriter {
 public:
  void bits(uint32_t value, int count) {
    for (int i = 0; i < count; i++) {
      if ((value >> i) & 1U) current_ |= static_cast<uint8_t>(1U << used_);
      if (++used_ == 8) flush();
    }
  }
  /// Huffman codes go most significant bit first.
  void huffman(uint32_t code, int length) {
    uint32_t reversed = 0;
    for (int i = 0; i < length; i++) reversed |= ((code >> i) & 1U) << (length - 1 - i);
    bits(reversed, length);
  }
  std::string finish() {
    if (used_ > 0) flush();
    return std::move(out_);
  }

 private:
  void flush() {
    out_.push_back(static_cast<char>(current_));
    current_ = 0;
    used_ = 0;
  }
  std::string out_;
  uint8_t current_ = 0;
  int used_ = 0;
};

void literal(BitWriter& w, int value) {
  if (value <= 143) w.huffman(0x30 + value, 8);
  else if (value <= 255) w.huffman(0x190 + (value - 144), 9);
  else if (value <= 279) w.huffman(value - 256, 7);
  else w.huffman(0xC0 + (value - 280), 8);
}

constexpr int kLengthBase[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27,
                                 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
constexpr int kLengthExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
constexpr int kDistBase[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
                               193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
constexpr int kDistExtra[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

void match(BitWriter& w, int length, int distance) {
  int lc = 28;
  while (kLengthBase[lc] > length) lc--;
  if (length == 258) lc = 28;
  else if (lc == 28) lc = 27;
  literal(w, 257 + lc);
  w.bits(static_cast<uint32_t>(length - kLengthBase[lc]), kLengthExtra[lc]);
  int dc = 29;
  while (kDistBase[dc] > distance) dc--;
  w.huffman(static_cast<uint32_t>(dc), 5);
  w.bits(static_cast<uint32_t>(distance - kDistBase[dc]), kDistExtra[dc]);
}

std::string deflateFixed(const std::string& data) {
  const auto* d = reinterpret_cast<const uint8_t*>(data.data());
  const int n = static_cast<int>(data.size());
  constexpr int kWindow = 32768;
  constexpr int kHashBits = 15;
  constexpr int kMaxChain = 48;
  std::vector<int> head(1 << kHashBits, -1);
  std::vector<int> prev(static_cast<size_t>(n > 0 ? n : 1), -1);
  auto hashAt = [&](int i) {
    return ((static_cast<uint32_t>(d[i]) << 10) ^ (static_cast<uint32_t>(d[i + 1]) << 5) ^ d[i + 2]) &
           ((1U << kHashBits) - 1);
  };
  auto insert = [&](int i) {
    if (i + 2 >= n) return;
    uint32_t h = hashAt(i);
    prev[static_cast<size_t>(i)] = head[h];
    head[h] = i;
  };
  BitWriter w;
  w.bits(1, 1);  // final block
  w.bits(1, 2);  // fixed Huffman
  int i = 0;
  while (i < n) {
    int bestLength = 0;
    int bestDistance = 0;
    if (i + 2 < n) {
      int candidate = head[hashAt(i)];
      int chain = 0;
      const int maxLength = std::min(258, n - i);
      while (candidate >= 0 && i - candidate <= kWindow && chain++ < kMaxChain) {
        int length = 0;
        while (length < maxLength && d[candidate + length] == d[i + length]) length++;
        if (length > bestLength) {
          bestLength = length;
          bestDistance = i - candidate;
          if (length == maxLength) break;
        }
        candidate = prev[static_cast<size_t>(candidate)];
      }
    }
    if (bestLength >= 3) {
      match(w, bestLength, bestDistance);
      for (int k = 0; k < bestLength; k++) insert(i + k);
      i += bestLength;
    } else {
      literal(w, d[i]);
      insert(i);
      i++;
    }
  }
  literal(w, 256);
  return w.finish();
}

uint32_t crc32(const std::string& bytes) {
  static std::array<uint32_t, 256> table = [] {
    std::array<uint32_t, 256> t{};
    for (uint32_t n = 0; n < 256; n++) {
      uint32_t c = n;
      for (int k = 0; k < 8; k++) c = (c & 1U) ? 0xEDB88320U ^ (c >> 1) : c >> 1;
      t[n] = c;
    }
    return t;
  }();
  uint32_t c = 0xFFFFFFFFU;
  for (unsigned char b : bytes) c = table[(c ^ b) & 0xFFU] ^ (c >> 8);
  return c ^ 0xFFFFFFFFU;
}

void put32(std::string& out, uint32_t v) {
  out.push_back(static_cast<char>((v >> 24) & 0xFF));
  out.push_back(static_cast<char>((v >> 16) & 0xFF));
  out.push_back(static_cast<char>((v >> 8) & 0xFF));
  out.push_back(static_cast<char>(v & 0xFF));
}

void chunk(std::string& out, const char* type, const std::string& data) {
  put32(out, static_cast<uint32_t>(data.size()));
  std::string typed = std::string(type, 4) + data;
  out += typed;
  put32(out, crc32(typed));
}

}  // namespace

std::string zlibCompress(const std::string& data) {
  std::string out;
  out.push_back(static_cast<char>(0x78));
  out.push_back(static_cast<char>(0x01));
  out += deflateFixed(data);
  uint32_t a = 1, b = 0;
  for (unsigned char c : data) {
    a = (a + c) % 65521U;
    b = (b + a) % 65521U;
  }
  put32(out, (b << 16) | a);
  return out;
}

Raster::Raster(int width, int height, Rgb background)
    : width_(std::max(1, width)), height_(std::max(1, height)) {
  palette_.push_back(background);
  pixels_.assign(static_cast<size_t>(width_) * static_cast<size_t>(height_), 0);
}

uint8_t Raster::index(Rgb color) {
  for (size_t i = 0; i < palette_.size(); i++) {
    if (palette_[i] == color) return static_cast<uint8_t>(i);
  }
  if (palette_.size() < 256) {
    palette_.push_back(color);
    return static_cast<uint8_t>(palette_.size() - 1);
  }
  // Full palette: nearest color.
  size_t best = 0;
  int bestDistance = 1 << 30;
  for (size_t i = 0; i < palette_.size(); i++) {
    int dr = palette_[i].r - color.r, dg = palette_[i].g - color.g, db = palette_[i].b - color.b;
    int distance = dr * dr + dg * dg + db * db;
    if (distance < bestDistance) {
      bestDistance = distance;
      best = i;
    }
  }
  return static_cast<uint8_t>(best);
}

void Raster::span(int y, int x0, int x1, uint8_t c) {
  if (y < 0 || y >= height_) return;
  x0 = std::max(x0, 0);
  x1 = std::min(x1, width_ - 1);
  if (x0 > x1) return;
  std::fill(pixels_.begin() + static_cast<long>(y) * width_ + x0, pixels_.begin() + static_cast<long>(y) * width_ + x1 + 1, c);
}

void Raster::fillPolygon(const std::vector<double>& xy, Rgb color) {
  const size_t n = xy.size() / 2;
  if (n < 3) return;
  double minY = xy[1], maxY = xy[1], minX = xy[0], maxX = xy[0];
  for (size_t i = 1; i < n; i++) {
    minX = std::min(minX, xy[2 * i]);
    maxX = std::max(maxX, xy[2 * i]);
    minY = std::min(minY, xy[2 * i + 1]);
    maxY = std::max(maxY, xy[2 * i + 1]);
  }
  if (maxX < 0 || maxY < 0 || minX >= width_ || minY >= height_) return;
  uint8_t c = index(color);
  // Too small to cover a pixel centre: one pixel, so nothing vanishes.
  if (maxX - minX < 1.0 || maxY - minY < 1.0) {
    int px = static_cast<int>(std::floor((minX + maxX) * 0.5));
    int py = static_cast<int>(std::floor((minY + maxY) * 0.5));
    if (px >= 0 && px < width_ && py >= 0 && py < height_) pixels_[static_cast<size_t>(py) * width_ + px] = c;
    if (maxX - minX < 1.0 && maxY - minY < 1.0) return;
  }
  int y0 = std::max(0, static_cast<int>(std::ceil(minY - 0.5)));
  int y1 = std::min(height_ - 1, static_cast<int>(std::floor(maxY - 0.5)));
  std::vector<double> xs;
  for (int y = y0; y <= y1; y++) {
    double sy = y + 0.5;
    xs.clear();
    for (size_t i = 0; i < n; i++) {
      size_t j = (i + 1) % n;
      double ay = xy[2 * i + 1], by = xy[2 * j + 1];
      if ((ay <= sy && by > sy) || (by <= sy && ay > sy)) {
        double ax = xy[2 * i], bx = xy[2 * j];
        xs.push_back(ax + (sy - ay) * (bx - ax) / (by - ay));
      }
    }
    std::sort(xs.begin(), xs.end());
    for (size_t k = 0; k + 1 < xs.size(); k += 2) {
      int xa = static_cast<int>(std::ceil(xs[k] - 0.5));
      int xb = static_cast<int>(std::floor(xs[k + 1] - 0.5));
      if (xb < xa) xb = xa;  // keep thin shapes visible
      span(y, xa, xb, c);
    }
  }
}

void Raster::fillCircle(double cx, double cy, double radius, Rgb color) {
  uint8_t c = index(color);
  if (radius < 0.7) {
    int px = static_cast<int>(std::floor(cx)), py = static_cast<int>(std::floor(cy));
    if (px >= 0 && px < width_ && py >= 0 && py < height_) pixels_[static_cast<size_t>(py) * width_ + px] = c;
    return;
  }
  int y0 = static_cast<int>(std::ceil(cy - radius - 0.5));
  int y1 = static_cast<int>(std::floor(cy + radius - 0.5));
  for (int y = std::max(0, y0); y <= std::min(height_ - 1, y1); y++) {
    double dy = y + 0.5 - cy;
    double dx = std::sqrt(std::max(0.0, radius * radius - dy * dy));
    span(y, static_cast<int>(std::ceil(cx - dx - 0.5)), static_cast<int>(std::floor(cx + dx - 0.5)), c);
  }
}

void Raster::strokeCircle(double cx, double cy, double radius, double width, Rgb color) {
  const int steps = std::clamp(static_cast<int>(radius), 12, 72);
  for (int i = 0; i < steps; i++) {
    double a0 = 2 * std::numbers::pi * i / steps, a1 = 2 * std::numbers::pi * (i + 1) / steps;
    line(cx + radius * std::cos(a0), cy + radius * std::sin(a0), cx + radius * std::cos(a1), cy + radius * std::sin(a1),
         width, color);
  }
}

void Raster::line(double x0, double y0, double x1, double y1, double width, Rgb color) {
  const double half = std::max(0.5, width * 0.5);
  if (std::max(x0, x1) + half < 0 || std::min(x0, x1) - half >= width_ || std::max(y0, y1) + half < 0 ||
      std::min(y0, y1) - half >= height_) {
    return;
  }
  double dx = x1 - x0, dy = y1 - y0;
  double length = std::hypot(dx, dy);
  if (length < 1e-9) {
    fillCircle(x0, y0, half, color);
    return;
  }
  if (half <= 0.75) {  // thin: one pixel per step
    uint8_t c = index(color);
    int steps = static_cast<int>(std::ceil(std::max(std::abs(dx), std::abs(dy))));
    for (int i = 0; i <= steps; i++) {
      double t = steps > 0 ? static_cast<double>(i) / steps : 0;
      int px = static_cast<int>(std::floor(x0 + t * dx)), py = static_cast<int>(std::floor(y0 + t * dy));
      if (px >= 0 && px < width_ && py >= 0 && py < height_) pixels_[static_cast<size_t>(py) * width_ + px] = c;
    }
    return;
  }
  double nx = -dy / length * half, ny = dx / length * half;
  fillPolygon({x0 + nx, y0 + ny, x1 + nx, y1 + ny, x1 - nx, y1 - ny, x0 - nx, y0 - ny}, color);
  fillCircle(x0, y0, half, color);
  fillCircle(x1, y1, half, color);
}

void Raster::strokeRect(double x0, double y0, double x1, double y1, double width, Rgb color) {
  line(x0, y0, x1, y0, width, color);
  line(x1, y0, x1, y1, width, color);
  line(x1, y1, x0, y1, width, color);
  line(x0, y1, x0, y0, width, color);
}

void Raster::fillRect(double x0, double y0, double x1, double y1, Rgb color) {
  uint8_t c = index(color);
  int ya = static_cast<int>(std::floor(std::min(y0, y1))), yb = static_cast<int>(std::ceil(std::max(y0, y1))) - 1;
  int xa = static_cast<int>(std::floor(std::min(x0, x1))), xb = static_cast<int>(std::ceil(std::max(x0, x1))) - 1;
  for (int y = ya; y <= yb; y++) span(y, xa, xb, c);
}

int Raster::text(int x, int y, const std::string& text, Rgb color, int scale) {
  uint8_t c = index(color);
  scale = std::max(1, scale);
  int cx = x;
  for (char ch : text) {
    const Glyph& g = glyphOf(ch);
    for (int row = 0; row < 7; row++) {
      for (int col = 0; col < 5; col++) {
        if (!((g.rows[static_cast<size_t>(row)] >> (4 - col)) & 1U)) continue;
        for (int sy = 0; sy < scale; sy++) span(y + row * scale + sy, cx + col * scale, cx + col * scale + scale - 1, c);
      }
    }
    cx += 6 * scale;
  }
  return cx - x;
}

std::string Raster::encodePng() const {
  std::string png("\x89PNG\r\n\x1a\n", 8);
  std::string ihdr;
  put32(ihdr, static_cast<uint32_t>(width_));
  put32(ihdr, static_cast<uint32_t>(height_));
  ihdr.push_back(8);  // bit depth
  ihdr.push_back(3);  // palette
  ihdr.push_back(0);
  ihdr.push_back(0);
  ihdr.push_back(0);
  chunk(png, "IHDR", ihdr);
  std::string plte;
  for (const Rgb& c : palette_) {
    plte.push_back(static_cast<char>(c.r));
    plte.push_back(static_cast<char>(c.g));
    plte.push_back(static_cast<char>(c.b));
  }
  chunk(png, "PLTE", plte);
  std::string raw;
  raw.reserve(static_cast<size_t>(width_ + 1) * height_);
  for (int y = 0; y < height_; y++) {
    raw.push_back(0);  // filter none
    raw.append(reinterpret_cast<const char*>(pixels_.data()) + static_cast<size_t>(y) * width_, static_cast<size_t>(width_));
  }
  chunk(png, "IDAT", zlibCompress(raw));
  chunk(png, "IEND", "");
  return png;
}

}  // namespace freerouting::debugview
