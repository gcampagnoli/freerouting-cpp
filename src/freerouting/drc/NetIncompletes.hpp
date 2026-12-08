#pragma once
// Port of app.freerouting.drc.NetIncompletes and app.freerouting.drc.AirLine

#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::rules {
class Net;
}

namespace freerouting::drc {

/// An incomplete connection (rats nest line) between two items of a net.
struct AirLine {
  rules::Net* net;
  board::model::items::Item* fromItem;
  geometry::planar::FloatPoint fromCorner;
  board::model::items::Item* toItem;
  geometry::planar::FloatPoint toCorner;

  /// Java compareTo: by net name.
  int compareTo(const AirLine& other) const;
};

/// The incomplete connections of a single net.
class NetIncompletes {
 public:
  NetIncompletes(int netNumber, const std::vector<board::model::items::Item*>& netItems,
                 board::facade::BasicBoard& board);

  const std::vector<AirLine>& getIncompletes() const { return incompletes_; }
  rules::Net* getNet() const { return net_; }
  double getMarkerRadius() const { return drawMarkerRadius_; }
  int count() const { return static_cast<int>(incompletes_.size()); }
  int getConnectedGroupCount() const { return connectedGroupCount_; }
  /// Recalculates the length violation; true if it changed.
  bool calcLengthViolation();
  double getLengthViolation() const { return lengthViolation_; }

 private:
  std::vector<AirLine> incompletes_;
  rules::Net* net_;
  double drawMarkerRadius_;
  double lengthViolation_ = 0;
  int connectedGroupCount_ = 0;
};

}  // namespace freerouting::drc
