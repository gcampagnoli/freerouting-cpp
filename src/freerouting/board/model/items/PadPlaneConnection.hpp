#pragma once
// Port of app.freerouting.board.model.items.PadPlaneConnection

#include <algorithm>
#include <cmath>
#include <vector>

namespace freerouting::board::model::items {

/// How a pad connects to a copper plane (thermal relief, solid, none) and its geometry.
struct PadPlaneConnection {
  enum class Mode { INHERITED, NONE, THERMAL, SOLID, THT_THERMAL };

  struct Spoke {
    double startX;
    double startY;
    double endX;
    double endY;
    double halfWidth;
  };

  Mode mode;
  bool throughHole;
  double centerX;
  double centerY;
  double halfWidth;
  double halfHeight;
  double orientationDeg;
  double spokeAngleDeg;
  bool circular;
  int thermalGap;
  int spokeWidth;

  /// The effective mode, given the mode of the plane.
  Mode resolve(Mode planeMode) const {
    Mode result = this->mode != Mode::INHERITED ? this->mode : planeMode;
    if (result == Mode::THT_THERMAL) result = this->throughHole ? Mode::THERMAL : Mode::SOLID;
    return result;
  }

  double gapOn(double planeGap) const { return thermalGap > 0 ? thermalGap : planeGap; }

  /// The four thermal spokes; empty if they do not fit.
  std::vector<Spoke> spokes(double planeGap, double planeSpokeWidth, double minWidth,
                            double endSlack) const {
    double width = spokeWidth > 0 ? std::max(static_cast<double>(spokeWidth), minWidth)
                                  : planeSpokeWidth;
    if (width <= 0) width = minWidth;
    width = std::min(width, 2 * std::min(halfWidth, halfHeight));
    if (width < minWidth || width <= 0) return {};
    double reach = gapOn(planeGap) + minWidth / 2.0 + endSlack;
    constexpr double kToRadians = 0.017453292519943295;  // Math.toRadians
    std::vector<Spoke> result(4);
    for (int i = 0; i < 4; i++) {
      double inPad = (spokeAngleDeg + 90.0 * i) * kToRadians;
      double cos = std::cos(inPad);
      double sin = std::sin(inPad);
      double start;
      double end;
      if (circular) {
        start = halfWidth;
        end = halfWidth + reach;
      } else {
        start = toBoxEdge(cos, sin, halfWidth, halfHeight);
        end = toBoxEdge(cos, sin, halfWidth + reach, halfHeight + reach);
      }
      double onBoard = (orientationDeg + spokeAngleDeg + 90.0 * i) * kToRadians;
      double dx = std::cos(onBoard);
      double dy = std::sin(onBoard);
      result[static_cast<size_t>(i)] = Spoke{centerX + dx * start, centerY + dy * start,
                                             centerX + dx * end, centerY + dy * end, width / 2.0};
    }
    return result;
  }

 private:
  static double toBoxEdge(double cos, double sin, double halfWidth, double halfHeight) {
    double absCos = std::abs(cos);
    double absSin = std::abs(sin);
    if (absCos < 1e-9) return halfHeight;
    if (absSin < 1e-9) return halfWidth;
    return std::min(halfWidth / absCos, halfHeight / absSin);
  }
};

}  // namespace freerouting::board::model::items
