// Rendering of the debug view (see the header).

#include "freerouting/debugview/SnapshotRenderer.hpp"

#include "freerouting/gui/rendering/BoardPalette.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <set>
#include <sstream>

namespace freerouting::debugview {

using gui::rendering::BoardPalette;

namespace {

std::string fixed(double v, int decimals) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.*f", decimals, v);
  return buffer;
}

std::string hex(Rgb c) {
  char buffer[8];
  std::snprintf(buffer, sizeof buffer, "#%02x%02x%02x", c.r, c.g, c.b);
  return buffer;
}

std::string xmlEscape(const std::string& text) {
  std::string out;
  for (char c : text) {
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      default: out += c;
    }
  }
  return out;
}

bool boxOutside(double x0, double y0, double x1, double y1, const std::array<double, 4>& w) {
  return x1 < w[0] || x0 > w[2] || y1 < w[1] || y0 > w[3];
}

bool polyOutside(const std::vector<double>& xy, double margin, const std::array<double, 4>& w) {
  if (xy.size() < 2) return true;
  double x0 = xy[0], x1 = xy[0], y0 = xy[1], y1 = xy[1];
  for (size_t i = 2; i + 1 < xy.size(); i += 2) {
    x0 = std::min(x0, xy[i]);
    x1 = std::max(x1, xy[i]);
    y0 = std::min(y0, xy[i + 1]);
    y1 = std::max(y1, xy[i + 1]);
  }
  return boxOutside(x0 - margin, y0 - margin, x1 + margin, y1 + margin, w);
}

/// Layers drawn, bottom first (the top layer last, in front).
std::vector<int> drawOrder(const BoardSnapshot& s, const RenderOptions& o) {
  std::set<int> wanted(o.layers.begin(), o.layers.end());
  std::vector<int> order;
  for (int layer = static_cast<int>(s.layers.size()) - 1; layer >= 0; layer--) {
    if (wanted.empty() || wanted.count(layer) > 0) order.push_back(layer);
  }
  return order;
}

BoardPalette paletteOf(const BoardSnapshot& s) {
  std::vector<bool> signal = s.signal;
  signal.resize(std::max<size_t>(1, s.layers.size()), true);
  return BoardPalette::defaults(signal);
}

}  // namespace

std::array<double, 4> renderWindow(const BoardSnapshot& s, const RenderOptions& o) {
  std::array<double, 4> w{};
  if (o.window) {
    w = *o.window;
  } else if (s.zone) {
    w = {s.zone->x0, s.zone->y0, s.zone->x1, s.zone->y1};
  } else {
    double x0 = std::numeric_limits<double>::max(), y0 = x0, x1 = -x0, y1 = -x0;
    for (const auto& poly : s.outline) {
      for (size_t i = 0; i + 1 < poly.size(); i += 2) {
        x0 = std::min(x0, poly[i]);
        x1 = std::max(x1, poly[i]);
        y0 = std::min(y0, poly[i + 1]);
        y1 = std::max(y1, poly[i + 1]);
      }
    }
    if (x0 > x1) w = {s.bx0, s.by0, s.bx1, s.by1};
    else w = {x0, y0, x1, y1};
  }
  if (w[2] < w[0]) std::swap(w[0], w[2]);
  if (w[3] < w[1]) std::swap(w[1], w[3]);
  double margin = 0.02 * std::max(w[2] - w[0], w[3] - w[1]);
  if (margin <= 0) margin = 1;
  return {w[0] - margin, w[1] - margin, w[2] + margin, w[3] + margin};
}

std::vector<std::string> headerLines(const BoardSnapshot& s) {
  std::vector<std::string> lines;
  std::string first = s.channel + "  " + s.stage;
  if (s.pass > 0) first += "  pass " + std::to_string(s.pass);
  if (!s.label.empty()) first += "  " + s.label;
  lines.push_back(first);
  std::string counts = "connections " + std::to_string(s.connections) + "  unrouted " + std::to_string(s.unrouted) +
                       "  DRC violations " + std::to_string(s.violations) + "  traces " + std::to_string(s.traces) +
                       "  vias " + std::to_string(s.vias) + "  " + fixed(s.elapsedSeconds, 0) + " s";
  lines.push_back(counts);
  if (!s.extra.empty()) {
    std::string extra;
    for (const auto& [k, v] : s.extra) {
      if (!extra.empty()) extra += "  ";
      extra += k + " " + (v == std::floor(v) ? fixed(v, 0) : fixed(v, 2));
    }
    lines.push_back(extra);
  }
  return lines;
}

Raster renderRaster(const BoardSnapshot& s, const RenderOptions& o) {
  const BoardPalette palette = paletteOf(s);
  const Rgb background = palette.other.background;
  const std::array<double, 4> w = renderWindow(s, o);
  const double ww = std::max(1e-6, w[2] - w[0]);
  const double wh = std::max(1e-6, w[3] - w[1]);
  int widthPx = std::clamp(o.widthPx, 200, 4000);
  double scale = widthPx / ww;
  int boardHeight = static_cast<int>(std::lround(wh * scale));
  if (boardHeight > o.maxHeightPx) {
    scale = o.maxHeightPx / wh;
    boardHeight = o.maxHeightPx;
    widthPx = std::max(200, static_cast<int>(std::lround(ww * scale)));
  }
  std::vector<std::string> lines = headerLines(s);
  lines.insert(lines.end(), o.notes.begin(), o.notes.end());
  const int textScale = widthPx >= 900 ? 2 : 1;
  const int lineHeight = 10 * textScale;
  const int headerHeight = o.header ? static_cast<int>(lines.size() + 1) * lineHeight + 8 : 0;
  Raster raster(widthPx, boardHeight + headerHeight, background);
  const double top = headerHeight;
  auto X = [&](double x) { return (x - w[0]) * scale; };
  auto Y = [&](double y) { return top + (w[3] - y) * scale; };
  auto toPx = [&](const std::vector<double>& xy) {
    std::vector<double> px(xy.size());
    for (size_t i = 0; i + 1 < xy.size(); i += 2) {
      px[i] = X(xy[i]);
      px[i + 1] = Y(xy[i + 1]);
    }
    return px;
  };
  const std::vector<int> order = drawOrder(s, o);
  auto layerColors = [&](int layer) -> const gui::rendering::LayerColors& {
    return palette.layers[static_cast<size_t>(std::clamp(layer, 0, static_cast<int>(palette.layers.size()) - 1))];
  };

  // Areas: planes dimmed and filled, keepouts as outlines.
  for (int layer : order) {
    for (const SnapArea& a : s.areaList) {
      if (a.layer != layer || polyOutside(a.xy, 0, w)) continue;
      const auto& lc = layerColors(layer);
      std::vector<double> px = toPx(a.xy);
      if (a.kind == AreaKind::CONDUCTION) {
        raster.fillPolygon(px, lc.conductionAreas.over(background, palette.intensities.conductionAreas));
      } else {
        Rgb c = a.kind == AreaKind::VIA_KEEPOUT ? lc.viaKeepouts
                : a.kind == AreaKind::PLACE_KEEPOUT ? lc.placeKeepouts
                                                    : lc.keepouts;
        c = c.over(background, 0.5);
        for (size_t i = 0; i + 1 < px.size(); i += 2) {
          size_t j = (i + 2) % px.size();
          raster.line(px[i], px[i + 1], px[j], px[j + 1], 1, c);
        }
      }
    }
  }
  // Traces and pins, bottom layer first.
  for (int layer : order) {
    const auto& lc = layerColors(layer);
    for (const SnapTrace& t : s.traceList) {
      if (t.layer != layer || polyOutside(t.xy, t.halfWidth, w)) continue;
      double width = std::max(1.0, 2 * t.halfWidth * scale);
      Rgb c = t.fixed ? lc.fixedTraces : lc.traces;
      for (size_t i = 0; i + 3 < t.xy.size(); i += 2) {
        raster.line(X(t.xy[i]), Y(t.xy[i + 1]), X(t.xy[i + 2]), Y(t.xy[i + 3]), width, c);
      }
    }
    for (const SnapPin& p : s.pinList) {
      if (p.layer != layer) continue;
      if (p.radius > 0) {
        if (boxOutside(p.x - p.radius, p.y - p.radius, p.x + p.radius, p.y + p.radius, w)) continue;
        raster.fillCircle(X(p.x), Y(p.y), std::max(0.5, p.radius * scale), lc.pins);
      } else {
        if (polyOutside(p.xy, 0, w)) continue;
        raster.fillPolygon(toPx(p.xy), lc.pins);
      }
    }
  }
  // Vias on a drawn layer.
  std::set<int> drawn(order.begin(), order.end());
  for (const SnapVia& v : s.viaList) {
    bool visible = false;
    for (int layer = v.firstLayer; layer <= v.lastLayer && !visible; layer++) visible = drawn.count(layer) > 0;
    if (!visible || boxOutside(v.x - v.radius, v.y - v.radius, v.x + v.radius, v.y + v.radius, w)) continue;
    const auto& lc = layerColors(v.firstLayer);
    raster.fillCircle(X(v.x), Y(v.y), std::max(1.0, v.radius * scale), v.fixed ? lc.fixedVias : lc.vias);
  }
  // Board outline.
  for (const auto& poly : s.outline) {
    std::vector<double> px = toPx(poly);
    for (size_t i = 0; i + 1 < px.size(); i += 2) {
      size_t j = (i + 2) % px.size();
      raster.line(px[i], px[i + 1], px[j], px[j + 1], 1.5, palette.other.outline);
    }
  }
  // Component names.
  if (o.componentNames) {
    for (const SnapComponent& c : s.components) {
      if (boxOutside(c.x, c.y, c.x, c.y, w)) continue;
      raster.text(static_cast<int>(X(c.x)) + 2, static_cast<int>(Y(c.y)) - 3, c.name,
                  c.front ? palette.other.componentFront : palette.other.componentBack, 1);
    }
  }
  // Zones.
  const Rgb zoneColor{255, 220, 60};
  if (o.zones) {
    for (const SnapZone& z : s.zones) {
      if (boxOutside(z.x0, z.y0, z.x1, z.y1, w)) continue;
      raster.strokeRect(X(z.x0), Y(z.y1), X(z.x1), Y(z.y0), 2, zoneColor);
      std::string label = "Z" + std::to_string(z.id);
      auto it = o.zoneLabels.find(z.id);
      if (it != o.zoneLabels.end()) label += " " + it->second;
      int lx = static_cast<int>(X(z.x0)) + 4, ly = static_cast<int>(Y(z.y1)) + 4;
      raster.fillRect(lx - 2, ly - 2, lx + Raster::textWidth(label, textScale) + 2, ly + 7 * textScale + 2, background);
      raster.text(lx, ly, label, zoneColor, textScale);
    }
  }
  // Ratsnest.
  if (o.ratsnest) {
    Rgb c = palette.other.incompletes;
    for (const SnapAirline& a : s.airlines) {
      if (boxOutside(std::min(a.x0, a.x1), std::min(a.y0, a.y1), std::max(a.x0, a.x1), std::max(a.y0, a.y1), w)) continue;
      raster.line(X(a.x0), Y(a.y0), X(a.x1), Y(a.y1), 1, c);
    }
  }
  // Violations.
  if (o.violations) {
    Rgb c = palette.other.violations;
    for (const SnapViolation& v : s.violationList) {
      if (!drawn.count(v.layer) && !o.layers.empty()) continue;
      if (boxOutside(v.x0, v.y0, v.x1, v.y1, w)) continue;
      double x0 = X(v.x0), x1 = X(v.x1), y0 = Y(v.y1), y1 = Y(v.y0);
      double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
      double half = std::max({6.0, (x1 - x0) / 2 + 3, (y1 - y0) / 2 + 3});
      raster.strokeRect(cx - half, cy - half, cx + half, cy + half, 2, c);
    }
  }
  // Header and layer legend.
  if (o.header) {
    raster.fillRect(0, 0, widthPx, headerHeight, Rgb{0, 0, 0});
    int y = 4;
    for (const std::string& line : lines) {
      raster.text(6, y, line, Rgb{230, 230, 230}, textScale);
      y += lineHeight;
    }
    int x = 6;
    for (int layer = 0; layer < static_cast<int>(s.layers.size()); layer++) {
      bool shown = drawn.count(layer) > 0;
      Rgb c = layerColors(layer).traces;
      if (c == Rgb{0, 0, 0}) c = Rgb{90, 90, 90};
      raster.fillRect(x, y, x + 8 * textScale, y + 7 * textScale, shown ? c : Rgb{60, 60, 60});
      x += 8 * textScale + 3;
      x += raster.text(x, y, s.layers[static_cast<size_t>(layer)], shown ? Rgb{200, 200, 200} : Rgb{90, 90, 90},
                       textScale) +
           8 * textScale;
    }
    x += raster.text(x, y, "ratsnest", palette.other.incompletes, textScale) + 6 * textScale;
    raster.text(x, y, "DRC", palette.other.violations, textScale);
  }
  return raster;
}

std::string renderSvg(const BoardSnapshot& s, const RenderOptions& o) {
  const BoardPalette palette = paletteOf(s);
  const std::array<double, 4> w = renderWindow(s, o);
  const double ww = w[2] - w[0], wh = w[3] - w[1];
  std::vector<std::string> lines = headerLines(s);
  lines.insert(lines.end(), o.notes.begin(), o.notes.end());
  const double font = std::max(ww, wh) / 80.0;
  const double headerHeight = o.header ? (static_cast<double>(lines.size()) + 0.6) * font * 1.3 : 0;
  std::ostringstream out;
  auto P = [&](double x, double y) { return fixed(x, 4) + "," + fixed(-y, 4); };
  out << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"" << fixed(w[0], 4) << " " << fixed(-w[3] - headerHeight, 4)
      << " " << fixed(ww, 4) << " " << fixed(wh + headerHeight, 4) << "\" width=\"" << std::clamp(o.widthPx, 200, 4000)
      << "\">\n";
  out << "<rect x=\"" << fixed(w[0], 4) << "\" y=\"" << fixed(-w[3] - headerHeight, 4) << "\" width=\"" << fixed(ww, 4)
      << "\" height=\"" << fixed(wh + headerHeight, 4) << "\" fill=\"" << hex(palette.other.background) << "\"/>\n";
  const std::vector<int> order = drawOrder(s, o);
  std::set<int> drawn(order.begin(), order.end());
  auto lc = [&](int layer) -> const gui::rendering::LayerColors& {
    return palette.layers[static_cast<size_t>(std::clamp(layer, 0, static_cast<int>(palette.layers.size()) - 1))];
  };
  auto points = [&](const std::vector<double>& xy) {
    std::string p;
    for (size_t i = 0; i + 1 < xy.size(); i += 2) p += (i > 0 ? " " : "") + P(xy[i], xy[i + 1]);
    return p;
  };
  for (int layer : order) {
    out << "<g id=\"layer-" << xmlEscape(s.layers[static_cast<size_t>(layer)]) << "\">\n";
    for (const SnapArea& a : s.areaList) {
      if (a.layer != layer || polyOutside(a.xy, 0, w)) continue;
      if (a.kind == AreaKind::CONDUCTION) {
        out << "<polygon points=\"" << points(a.xy) << "\" fill=\"" << hex(lc(layer).conductionAreas)
            << "\" fill-opacity=\"0.2\"/>\n";
      } else {
        out << "<polygon points=\"" << points(a.xy) << "\" fill=\"none\" stroke=\"" << hex(lc(layer).keepouts)
            << "\" stroke-opacity=\"0.5\" stroke-width=\"0.05\"/>\n";
      }
    }
    for (const SnapTrace& t : s.traceList) {
      if (t.layer != layer || polyOutside(t.xy, t.halfWidth, w)) continue;
      out << "<polyline points=\"" << points(t.xy) << "\" fill=\"none\" stroke=\""
          << hex(t.fixed ? lc(layer).fixedTraces : lc(layer).traces) << "\" stroke-width=\"" << fixed(2 * t.halfWidth, 4)
          << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
    }
    for (const SnapPin& p : s.pinList) {
      if (p.layer != layer) continue;
      if (p.radius > 0) {
        if (boxOutside(p.x - p.radius, p.y - p.radius, p.x + p.radius, p.y + p.radius, w)) continue;
        out << "<circle cx=\"" << fixed(p.x, 4) << "\" cy=\"" << fixed(-p.y, 4) << "\" r=\"" << fixed(p.radius, 4)
            << "\" fill=\"" << hex(lc(layer).pins) << "\"/>\n";
      } else if (!polyOutside(p.xy, 0, w)) {
        out << "<polygon points=\"" << points(p.xy) << "\" fill=\"" << hex(lc(layer).pins) << "\"/>\n";
      }
    }
    out << "</g>\n";
  }
  for (const SnapVia& v : s.viaList) {
    bool visible = false;
    for (int layer = v.firstLayer; layer <= v.lastLayer && !visible; layer++) visible = drawn.count(layer) > 0;
    if (!visible || boxOutside(v.x - v.radius, v.y - v.radius, v.x + v.radius, v.y + v.radius, w)) continue;
    out << "<circle cx=\"" << fixed(v.x, 4) << "\" cy=\"" << fixed(-v.y, 4) << "\" r=\"" << fixed(v.radius, 4)
        << "\" fill=\"" << hex(lc(v.firstLayer).vias) << "\"/>\n";
  }
  for (const auto& poly : s.outline) {
    out << "<polygon points=\"" << points(poly) << "\" fill=\"none\" stroke=\"" << hex(palette.other.outline)
        << "\" stroke-width=\"0.1\"/>\n";
  }
  if (o.componentNames) {
    for (const SnapComponent& c : s.components) {
      if (boxOutside(c.x, c.y, c.x, c.y, w)) continue;
      out << "<text x=\"" << fixed(c.x, 3) << "\" y=\"" << fixed(-c.y, 3) << "\" font-size=\"" << fixed(font * 0.6, 3)
          << "\" font-family=\"monospace\" fill=\""
          << hex(c.front ? palette.other.componentFront : palette.other.componentBack) << "\">" << xmlEscape(c.name)
          << "</text>\n";
    }
  }
  if (o.zones) {
    for (const SnapZone& z : s.zones) {
      out << "<rect x=\"" << fixed(z.x0, 4) << "\" y=\"" << fixed(-z.y1, 4) << "\" width=\"" << fixed(z.x1 - z.x0, 4)
          << "\" height=\"" << fixed(z.y1 - z.y0, 4) << "\" fill=\"none\" stroke=\"#ffdc3c\" stroke-width=\""
          << fixed(font * 0.15, 4) << "\"/>\n";
      std::string label = "Z" + std::to_string(z.id);
      auto it = o.zoneLabels.find(z.id);
      if (it != o.zoneLabels.end()) label += " " + it->second;
      out << "<text x=\"" << fixed(z.x0 + font * 0.3, 3) << "\" y=\"" << fixed(-z.y1 + font, 3) << "\" font-size=\""
          << fixed(font * 0.8, 3) << "\" font-family=\"monospace\" fill=\"#ffdc3c\">" << xmlEscape(label) << "</text>\n";
    }
  }
  if (o.ratsnest) {
    out << "<g stroke=\"" << hex(palette.other.incompletes) << "\" stroke-width=\"" << fixed(font * 0.06, 4) << "\">\n";
    for (const SnapAirline& a : s.airlines) {
      out << "<line x1=\"" << fixed(a.x0, 4) << "\" y1=\"" << fixed(-a.y0, 4) << "\" x2=\"" << fixed(a.x1, 4)
          << "\" y2=\"" << fixed(-a.y1, 4) << "\"><title>" << xmlEscape(a.net) << "</title></line>\n";
    }
    out << "</g>\n";
  }
  if (o.violations) {
    for (const SnapViolation& v : s.violationList) {
      double cx = (v.x0 + v.x1) / 2, cy = (v.y0 + v.y1) / 2;
      double half = std::max({font * 0.4, (v.x1 - v.x0) / 2, (v.y1 - v.y0) / 2});
      out << "<rect x=\"" << fixed(cx - half, 4) << "\" y=\"" << fixed(-cy - half, 4) << "\" width=\"" << fixed(2 * half, 4)
          << "\" height=\"" << fixed(2 * half, 4) << "\" fill=\"none\" stroke=\"" << hex(palette.other.violations)
          << "\" stroke-width=\"" << fixed(font * 0.12, 4) << "\"><title>" << xmlEscape(v.kind + ": " + v.items)
          << " layer " << v.layer << "</title></rect>\n";
    }
  }
  if (o.header) {
    double y = -w[3] - headerHeight + font * 1.2;
    for (const std::string& line : lines) {
      out << "<text x=\"" << fixed(w[0] + font * 0.5, 3) << "\" y=\"" << fixed(y, 3) << "\" font-size=\"" << fixed(font, 3)
          << "\" font-family=\"monospace\" fill=\"#e6e6e6\">" << xmlEscape(line) << "</text>\n";
      y += font * 1.3;
    }
  }
  out << "</svg>\n";
  return out.str();
}

}  // namespace freerouting::debugview
