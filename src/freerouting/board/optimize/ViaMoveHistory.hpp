#pragma once
// Port of app.freerouting.board.optimize.ViaMoveHistory (package-private in Java)

#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"

#include <map>
#include <vector>

namespace freerouting::board::optimize {

/// Remembers the via moves of one optimization pass to detect a via moving back and forth.
class ViaMoveHistory {
 public:
  bool allowsMove(const model::items::Via& via, const geometry::planar::Point& from,
                  const geometry::planar::Point& to, int accuracy) const {
    auto it = tracks_.find(via.getId());
    if (it == tracks_.end() || it->second.returns + 1 < RETURNS_FOR_CYCLE) return true;
    return !it->second.isReturn(from.toFloat(), to.toFloat(), accuracy);
  }

  void recordMove(const model::items::Via& via, const geometry::planar::Point& from,
                  const geometry::planar::Point& to, int accuracy) {
    Track& track = tracks_[via.getId()];
    geometry::planar::FloatPoint fromPoint = from.toFloat();
    geometry::planar::FloatPoint toPoint = to.toFloat();
    if (track.locations.empty()) track.locations.push_back(fromPoint);
    if (track.isReturn(fromPoint, toPoint, accuracy)) ++track.returns;
    track.locations.push_back(toPoint);
  }

 private:
  static constexpr int RETURNS_FOR_CYCLE = 2;

  struct Track {
    std::vector<geometry::planar::FloatPoint> locations;
    int returns = 0;

    bool isReturn(const geometry::planar::FloatPoint& from, const geometry::planar::FloatPoint& to,
                  int accuracy) const {
      if (to.distance(from) <= accuracy) return false;
      for (const geometry::planar::FloatPoint& location : locations) {
        if (location.distance(to) <= accuracy && location.distance(from) > accuracy) return true;
      }
      return false;
    }
  };

  std::map<int, Track> tracks_;
};

}  // namespace freerouting::board::optimize
