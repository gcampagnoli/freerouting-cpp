#pragma once
// Zoned routing (router.autorouter.zoned=true): not a port of Java code, and its results differ from
// the Java router.
//
// 1. Zones: every open connection (rats nest airline) adds a normalized Gaussian on the centre of
//    its circle, with the circle radius as standard deviation; the hills of the sum, separated by
//    persistence, are the zones (the same analysis as the board study, -study). Each zone gets the
//    rectangle of its pins plus a margin, clipped to the board; zones whose rectangles overlap are
//    joined, so the rectangles are disjoint.
// 2. Connections: an airline with both pins in a rectangle is local to that zone. An airline with
//    one pin inside is a backbone: it is cut at the border of the rectangle, where a fixed stub via
//    is placed in the direction of the other pin, at a free spot inside the board.
// 3. Zones in parallel: each zone is routed on its own copy of the board, by its own thread, with
//    a keepout outside its rectangle. In the copy the nets of the zone are split: the items inside
//    the rectangle move to a new net, every other net is ignored by the autorouter.
// 4. Merge: the routes of each zone go back to the board with the original nets, in zone order, so
//    the result does not depend on the number of threads.
// 5. Backbones: the normal routing stage connects what is left, stub vias included. Afterwards a
//    stub via whose traces all arrive on one layer is removed, the traces meet at its centre.

#include <memory>
#include <vector>

namespace freerouting::core {
class RoutingJob;
}

namespace freerouting::autoroute::zoned {

class ZonedRouter {
 public:
  explicit ZonedRouter(core::RoutingJob& job);

  /// Routes the zones in parallel and merges them into the job board. Before the routing stage.
  void routeZones();
  /// Removes the stub vias that are not needed any more. After the routing stage.
  void cleanupStubs();

 private:
  core::RoutingJob& job_;
  std::vector<int> stubViaIds_;  // ids in the job board
};

}  // namespace freerouting::autoroute::zoned
