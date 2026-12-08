#pragma once
// Port of app.freerouting.autoroute.plane.PlaneOutlineSmoothing

#include "freerouting/geometry/planar/PlanarFwd.hpp"

namespace freerouting::autoroute::plane {

/// Rounds (fillets) or cuts (chamfers) the corners of a plane outline.
class PlaneOutlineSmoothing {
 public:
  /// The smoothed area; area itself if nothing can be smoothed.
  static geometry::planar::AreaPtr smooth(const geometry::planar::AreaPtr& area, bool fillets,
                                          double distance);

 private:
  static constexpr double MAX_ARC_ERROR = 50.0;
};

}  // namespace freerouting::autoroute::plane
