#pragma once
// Port of app.freerouting.board.state.ChangedArea

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <vector>

namespace freerouting::board::state {

/// Used internally for marking changed areas on the board after shoving and optimizing items.
class ChangedArea {
 public:
  explicit ChangedArea(int layerCount) : layerCount_(layerCount), arr_(static_cast<size_t>(layerCount)) {
    for (auto& o : arr_) o.setEmpty();
  }

  /// Enlarges the octagon on layer so that it contains point.
  void join(const geometry::planar::FloatPoint& point, int layer) {
    MutableOctagon& current = arr_[static_cast<size_t>(layer)];
    current.lx = std::min(point.x, current.lx);
    current.ly = std::min(point.y, current.ly);
    current.rx = std::max(current.rx, point.x);
    current.uy = std::max(current.uy, point.y);
    double tmp = point.x - point.y;
    current.ulx = std::min(current.ulx, tmp);
    current.lrx = std::max(current.lrx, tmp);
    tmp = point.x + point.y;
    current.llx = std::min(current.llx, tmp);
    current.urx = std::max(current.urx, tmp);
  }

  /// Enlarges the octagon on layer so that it contains shape.
  void join(const geometry::planar::TileShape* shape, int layer) {
    if (shape == nullptr) return;
    int cornerCount = shape->borderLineCount();
    for (int i = 0; i < cornerCount; i++) join(shape->cornerApprox(i), layer);
  }

  /// The changed area on layer.
  geometry::planar::IntOctagonPtr getArea(int layer) const {
    return arr_[static_cast<size_t>(layer)].toInt();
  }

  /// Box containing all changed areas.
  geometry::planar::IntBoxPtr surroundingBox() const {
    int llx = INT_MAX;
    int lly = INT_MAX;
    int urx = INT_MIN;
    int ury = INT_MIN;
    for (const MutableOctagon& current : arr_) {
      llx = std::min(llx, javaDoubleToInt(std::floor(current.lx)));
      lly = std::min(lly, javaDoubleToInt(std::floor(current.ly)));
      urx = std::max(urx, javaDoubleToInt(std::ceil(current.rx)));
      ury = std::max(ury, javaDoubleToInt(std::ceil(current.uy)));
    }
    if (llx > urx || lly > ury) return geometry::planar::IntBox::EMPTY();
    return geometry::planar::IntBox::make(llx, lly, urx, ury);
  }

  void setEmpty(int layer) { arr_[static_cast<size_t>(layer)].setEmpty(); }

 private:
  struct MutableOctagon {
    double lx, ly, rx, uy, ulx, lrx, llx, urx;
    void setEmpty() {
      lx = INT_MAX;
      ly = INT_MAX;
      rx = INT_MIN;
      uy = INT_MIN;
      ulx = INT_MAX;
      lrx = INT_MIN;
      llx = INT_MAX;
      urx = INT_MIN;
    }
    geometry::planar::IntOctagonPtr toInt() const {
      if (rx < lx || uy < ly || lrx < ulx || urx < llx) return geometry::planar::IntOctagon::EMPTY();
      return geometry::planar::IntOctagon::make(
          javaDoubleToInt(std::floor(lx)), javaDoubleToInt(std::floor(ly)),
          javaDoubleToInt(std::ceil(rx)), javaDoubleToInt(std::ceil(uy)),
          javaDoubleToInt(std::floor(ulx)), javaDoubleToInt(std::ceil(lrx)),
          javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::ceil(urx)));
    }
  };

  int layerCount_;
  std::vector<MutableOctagon> arr_;
};

}  // namespace freerouting::board::state
