#pragma once
// Plain copy of what the board drawing needs (millimetres, board y axis up): outline, traces, vias,
// pins, areas, components, the ratsnest of the open connections and the clearance violations, with
// the routing counts. The routing thread captures it (read only) and the debug view renders it in
// another process (JSON file, see DebugPublisher), so nothing here points into the board.

#include "freerouting/mcp/Json.hpp"

#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::debugview {

struct SnapTrace {
  int layer = 0;
  double halfWidth = 0;
  int net = 0;
  bool fixed = false;
  std::vector<double> xy;  // corners x0 y0 x1 y1 ...
};

struct SnapVia {
  double x = 0, y = 0, radius = 0;
  int firstLayer = 0, lastLayer = 0;
  int net = 0;
  bool fixed = false;
};

/// A pin on one layer: a circle (radius > 0) or a polygon.
struct SnapPin {
  int layer = 0;
  double x = 0, y = 0, radius = 0;
  std::vector<double> xy;
  int net = 0;
};

enum class AreaKind { CONDUCTION = 0, KEEPOUT = 1, VIA_KEEPOUT = 2, PLACE_KEEPOUT = 3 };

struct SnapArea {
  int layer = 0;
  AreaKind kind = AreaKind::KEEPOUT;
  std::vector<double> xy;
};

struct SnapAirline {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  std::string net;
};

struct SnapViolation {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;  // bounding box of the violation shape
  int layer = 0;
  std::string kind;  // ClearanceViolation category
  std::string items;  // "trace net A / pin U1-3"
  double expectedMm = 0, actualMm = 0;
};

struct SnapComponent {
  std::string name;
  double x = 0, y = 0;
  bool front = true;
};

/// A zone rectangle; on a zoned job the zones it routes, on a zone copy the zone itself.
struct SnapZone {
  int id = 0;
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  std::string channel;  // the channel of the zone's own routing
};

struct BoardSnapshot {
  // --- what and when
  std::string channel;  // e.g. "job-1a2b/zone3"
  std::string design;
  std::string label;    // free text of the publisher ("pass 4", "part 7 of 20 placed", ...)
  std::string stage;    // fanout, routing, optimization, zones, placement, done
  int pass = 0;
  long long seq = 0;    // increasing per channel
  double elapsedSeconds = 0;
  std::string time;     // ISO local time of the capture
  std::optional<SnapZone> zone;  // set when the board is the copy of a zone
  std::vector<SnapZone> zones;

  // --- counts
  int connections = 0;  // all connections (DRC maxConnections)
  int unrouted = 0;     // open connections (airlines)
  int violations = 0;   // clearance violations
  int traces = 0;
  int vias = 0;
  double traceLengthMm = 0;
  std::optional<double> score;
  std::vector<std::pair<std::string, double>> extra;  // publisher counts (priorityOpen, part, ...)

  // --- geometry (mm)
  std::vector<std::string> layers;
  std::vector<bool> signal;
  double bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;  // board bounding box
  std::vector<std::vector<double>> outline;
  std::vector<SnapTrace> traceList;
  std::vector<SnapVia> viaList;
  std::vector<SnapPin> pinList;
  std::vector<SnapArea> areaList;
  std::vector<SnapAirline> airlines;
  std::vector<SnapViolation> violationList;
  std::vector<SnapComponent> components;

  mcp::Json toJson(bool withGeometry = true) const;
  static BoardSnapshot fromJson(const mcp::Json& json);
};

struct CaptureOptions {
  bool geometry = true;     // false: counts only
  bool violations = true;   // run the clearance check (the expensive part)
  size_t maxViolations = 2000;
  size_t maxAirlines = 20000;
  /// > 0: connections, open connections, traces, vias and violations count only the nets from this
  /// number on (a zone copy renumbers the zone nets from firstNewNet); the drawing keeps everything.
  int firstNet = 0;
};

/// Reads the board (no change to it, nothing cached that routing depends on).
BoardSnapshot captureBoard(board::facade::BasicBoard& board, const CaptureOptions& options = {});

}  // namespace freerouting::debugview
