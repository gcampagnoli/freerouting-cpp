#pragma once
// Zoned routing (router.autorouter.zoned=true): not a port of Java code, and its results differ from
// the Java router.
//
// 1. Zones: every open connection (rats nest airline) adds a normalized Gaussian on the centre of
//    its circle, with the circle radius as standard deviation; the hills of the sum, separated by
//    persistence, are the zones (the same analysis as the board study, -study). Each zone gets the
//    rectangle of its pins plus a margin, clipped to the board; overlapping rectangles are cut
//    apart between their centres (joined only when the centres almost coincide), so the
//    rectangles are disjoint.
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
#include <string>
#include <vector>

namespace freerouting::core {
class RoutingJob;
}

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::autoroute::zoned {

/// A zone of findZones. Coordinates in mm, in the board coordinate system (Specctra orientation).
struct ZoneSummary {
  int id = 0;  // 1-based, in rectangle order (the zone N of the zoned routing log)
  double x0Mm = 0, y0Mm = 0, x1Mm = 0, y1Mm = 0;  // rectangle
  double centreXMm = 0, centreYMm = 0;            // mean midpoint of the local connections
  int localConnections = 0;                       // both pins inside: routed in the zone
  int backbones = 0;                              // one pin inside: cut at a stub via on the border
  double airlineLengthMm = 0;                     // total airline length of the local connections
  int netCount = 0;
  std::vector<std::string> nets;                  // only with includeNets
};

struct ZoneSearchSummary {
  int openConnections = 0;      // open connections of the routed, non plane nets
  int localConnections = 0;     // local to a zone
  int backboneConnections = 0;  // leaving a zone (not local to any)
  int unzonedConnections = 0;   // in no zone
  std::vector<ZoneSummary> zones;
};

/// Steps 1 and 2 of the zoned routing on the board as it is (no routing): the zones the zoned
/// router would route, with router.autorouter.zoned_persistence and zoned_min_connections.
ZoneSearchSummary findZones(board::facade::RoutingBoard& board, double persistence = 0.2, int minConnections = 16,
                            bool includeNets = false);

/// A connection leaving a zone: the end inside and the remote end outside (board units).
struct ZoneRemoteEnd {
  int net = 0;
  int insideItemId = 0;
  int outsideItemId = 0;
  double insideX = 0, insideY = 0;
  double outsideX = 0, outsideY = 0;
};

/// One zone of findZones in board units, with the item ids of its local connections and the
/// remote ends of its backbones.
struct ZoneDetail {
  bool found = false;
  int zoneCount = 0;
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;  // rectangle
  std::vector<int> localItemIds;          // both ends of the local connections
  std::vector<ZoneRemoteEnd> remoteEnds;  // one per backbone
};

ZoneDetail findZoneDetail(board::facade::RoutingBoard& board, double persistence, int minConnections, int zoneId);

/// The result of routeZoneRect.
struct ZoneRouteResult {
  bool ok = false;
  std::string error;
  int localConnections = 0;  // open connections with both ends in the rectangle
  int backbones = 0;         // open connections leaving it (cut at a stub via on the border)
  int stubsPlaced = 0;
  int stubsMissing = 0;
  int rippedUp = 0;          // traces and vias of the zone nets removed first (ripUp)
  int unroutedBefore = 0;    // open connections of the zone copy before routing
  int unroutedAfter = 0;
  int traces = 0;            // traces and vias the router added (stub vias not counted)
  int vias = 0;
  double traceLengthMm = 0;
  double setupSeconds = 0;
  double routeSeconds = 0;
  std::string violationsBefore;
};

/// Routes one rectangle (board units) of the job board as a zone of the zoned router: the open
/// connections inside are local, those leaving it end at stub vias on its border, the copper
/// outside goes, and a keepout closes the border. The job board itself is not routed. With ripUp the
/// unfixed and fixed traces and vias of the nets that have a pin in the rectangle are removed from
/// the job board first, so the zone is routed from scratch. Uses the job's router settings
/// (optimizer and fanout off) and job.timeoutAt.
ZoneRouteResult routeZoneRect(core::RoutingJob& job, double x0, double y0, double x1, double y1, bool ripUp);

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
