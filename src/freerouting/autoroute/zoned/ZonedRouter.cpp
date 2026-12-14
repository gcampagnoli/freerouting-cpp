#include "freerouting/autoroute/zoned/ZonedRouter.hpp"

#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/core/TimeoutWatch.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/debugview/DebugPublisher.hpp"
#include "freerouting/drc/NetIncompletes.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/HoleSpacing.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/ViaInfo.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <string>
#include <thread>

namespace freerouting::autoroute::zoned {

namespace {

using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::Trace;
using board::model::items::Via;
using board::model::structure::FixedState;
using geometry::planar::FloatPoint;

struct Box {
  double x0, y0, x1, y1;
  bool contains(const FloatPoint& p) const { return p.x > x0 && p.x < x1 && p.y > y0 && p.y < y1; }
  bool overlaps(const Box& o) const { return x0 < o.x1 && o.x0 < x1 && y0 < o.y1 && o.y0 < y1; }
};

struct Connection {
  int net;
  int fromId;
  int toId;
  FloatPoint a;
  FloatPoint b;
  double length;
};

struct Stub {
  int connection;
  bool insideIsFrom;  // the pin in the zone is the from end of the airline
};

struct Zone {
  Box box;
  std::vector<int> locals;
  std::vector<Stub> stubs;
  double work = 0;
  double cx = 0;  // centre of the local connections (mean of their midpoints)
  double cy = 0;
};

struct ZoneTask {
  int id = 0;
  Zone zone;
  std::shared_ptr<RoutingBoard> board;
  std::shared_ptr<settings::RouterSettings> settings;
  int firstNewNet = 0;
  std::map<int, int> originalNet;  // zone net -> net of the job board
  int maxIdBefore = 0;
  std::set<int> stubIds;
  int stubsPlaced = 0;
  int stubsMissing = 0;
  double seconds = 0;
  int unroutedBefore = 0;
  std::string violationsBefore;
  int unroutedAfter = 0;
  bool ok = false;
  std::string error;
};

std::string fmt(double value, int decimals) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.*f", decimals, value);
  return buffer;
}

/// A zone rectangle of the debug view (mm) from board units.
core::DebugZoneRect debugRect(int id, double x0, double y0, double x1, double y1, double unitsPerMm,
                              const std::string& channel) {
  const double k = unitsPerMm > 0 ? 1.0 / unitsPerMm : 1.0;
  return core::DebugZoneRect{id, x0 * k, y0 * k, x1 * k, y1 * k, channel};
}

std::string zoneChannel(const core::RoutingJob& parent, int zoneId) {
  return parent.debug.channel.empty() ? std::string() : parent.debug.channel + "/zone" + std::to_string(zoneId);
}

/// The open connections (airlines) of the routed, non plane nets.
std::vector<Connection> collectConnections(RoutingBoard& board) {
  std::vector<Connection> connections;
  rules::Nets& nets = board.rules->nets;
  for (int netNo = 1; netNo <= nets.maxNetNumber(); netNo++) {
    rules::Net* net = nets.get(netNo);
    if (net == nullptr || net->isIgnoredByAutorouter() || net->containsPlane()) continue;
    std::vector<Item*> items = board.getConnectableItems(netNo);
    if (items.size() < 2) continue;
    drc::NetIncompletes incompletes(netNo, items, board);
    for (const drc::AirLine& line : incompletes.getIncompletes()) {
      connections.push_back(Connection{netNo, line.fromItem->getId(), line.toItem->getId(), line.fromCorner,
                                       line.toCorner, line.fromCorner.distance(line.toCorner)});
    }
  }
  return connections;
}

/// Density zones (as in the board study): for every connection the zone of each end, -1 outside.
/// Each connection adds a normalized Gaussian on its circle centre with the circle radius as
/// standard deviation (at least sigma); the hills are separated by persistence (ToMATo).
std::vector<std::pair<int, int>> densityZones(const std::vector<Connection>& connections, double sigma,
                                              double persistence) {
  Box area{INFINITY, INFINITY, -INFINITY, -INFINITY};
  for (const Connection& c : connections) {
    area.x0 = std::min({area.x0, c.a.x, c.b.x});
    area.y0 = std::min({area.y0, c.a.y, c.b.y});
    area.x1 = std::max({area.x1, c.a.x, c.b.x});
    area.y1 = std::max({area.y1, c.a.y, c.b.y});
  }
  double margin = 6 * sigma;
  area = Box{area.x0 - margin, area.y0 - margin, area.x1 + margin, area.y1 + margin};
  const double cell = std::max({sigma, (area.x1 - area.x0) / 512, (area.y1 - area.y0) / 512});
  const int nx = static_cast<int>((area.x1 - area.x0) / cell) + 1;
  const int ny = static_cast<int>((area.y1 - area.y0) / cell) + 1;
  std::vector<double> density(static_cast<size_t>(nx) * static_cast<size_t>(ny), 0.0);
  std::vector<double> gx;
  std::vector<double> gy;
  for (const Connection& c : connections) {
    FloatPoint centre((c.a.x + c.b.x) / 2, (c.a.y + c.b.y) / 2);
    double s = std::max(c.length / 2, sigma);
    double amplitude = 1.0 / (2 * std::numbers::pi * s * s);
    int x0 = std::max(0, static_cast<int>((centre.x - 3 * s - area.x0) / cell));
    int x1 = std::min(nx - 1, static_cast<int>((centre.x + 3 * s - area.x0) / cell));
    int y0 = std::max(0, static_cast<int>((centre.y - 3 * s - area.y0) / cell));
    int y1 = std::min(ny - 1, static_cast<int>((centre.y + 3 * s - area.y0) / cell));
    if (x0 > x1 || y0 > y1) continue;
    gx.assign(static_cast<size_t>(x1 - x0 + 1), 0.0);
    gy.assign(static_cast<size_t>(y1 - y0 + 1), 0.0);
    for (int x = x0; x <= x1; x++) {
      double dx = area.x0 + (x + 0.5) * cell - centre.x;
      gx[static_cast<size_t>(x - x0)] = std::exp(-dx * dx / (2 * s * s));
    }
    for (int y = y0; y <= y1; y++) {
      double dy = area.y0 + (y + 0.5) * cell - centre.y;
      gy[static_cast<size_t>(y - y0)] = amplitude * std::exp(-dy * dy / (2 * s * s));
    }
    for (int y = y0; y <= y1; y++) {
      double fy = gy[static_cast<size_t>(y - y0)];
      double* row = &density[static_cast<size_t>(y) * static_cast<size_t>(nx)];
      for (int x = x0; x <= x1; x++) row[x] += fy * gx[static_cast<size_t>(x - x0)];
    }
  }
  std::vector<int> order;
  double maxDensity = 0;
  for (size_t k = 0; k < density.size(); k++) {
    if (density[k] > 0) order.push_back(static_cast<int>(k));
    maxDensity = std::max(maxDensity, density[k]);
  }
  auto higher = [&](int a, int b) {
    double da = density[static_cast<size_t>(a)];
    double db = density[static_cast<size_t>(b)];
    return da != db ? da > db : a < b;
  };
  std::sort(order.begin(), order.end(), higher);
  const double threshold = persistence * maxDensity;
  std::vector<int> parent(density.size(), -1);
  auto find = [&](int x) {
    while (parent[static_cast<size_t>(x)] != x) {
      int& p = parent[static_cast<size_t>(x)];
      p = parent[static_cast<size_t>(p)];
      x = p;
    }
    return x;
  };
  for (int cellIndex : order) {
    int cx = cellIndex % nx;
    int cy = cellIndex / nx;
    double level = density[static_cast<size_t>(cellIndex)];
    int roots[8];
    int rootCount = 0;
    for (int dy = -1; dy <= 1; dy++) {
      for (int dx = -1; dx <= 1; dx++) {
        if (dx == 0 && dy == 0) continue;
        int x = cx + dx;
        int y = cy + dy;
        if (x < 0 || y < 0 || x >= nx || y >= ny) continue;
        int neighbour = y * nx + x;
        if (parent[static_cast<size_t>(neighbour)] < 0) continue;
        int root = find(neighbour);
        bool seen = false;
        for (int r = 0; r < rootCount; r++) seen = seen || roots[r] == root;
        if (!seen) roots[rootCount++] = root;
      }
    }
    if (rootCount == 0) {
      parent[static_cast<size_t>(cellIndex)] = cellIndex;
      continue;
    }
    int best = roots[0];
    for (int r = 1; r < rootCount; r++) {
      if (higher(roots[r], best)) best = roots[r];
    }
    parent[static_cast<size_t>(cellIndex)] = best;
    for (int r = 0; r < rootCount; r++) {
      if (roots[r] != best && density[static_cast<size_t>(roots[r])] - level < threshold) {
        parent[static_cast<size_t>(roots[r])] = best;
      }
    }
  }
  auto zoneOf = [&](const FloatPoint& p) {
    int x = std::clamp(static_cast<int>((p.x - area.x0) / cell), 0, nx - 1);
    int y = std::clamp(static_cast<int>((p.y - area.y0) / cell), 0, ny - 1);
    int k = y * nx + x;
    return parent[static_cast<size_t>(k)] < 0 ? -1 : find(k);
  };
  std::vector<std::pair<int, int>> result;
  result.reserve(connections.size());
  for (const Connection& c : connections) result.emplace_back(zoneOf(c.a), zoneOf(c.b));
  return result;
}

/// True if a via with padstack at centre keeps the clearances of the board (hole spacing included).
/// Like the router's vias it may cross the copper planes (conduction areas that are no obstacle);
/// BasicBoard::checkShape would refuse every spot under a plane of another net.
bool viaFits(RoutingBoard& board, core::library::Padstack* padstack, const geometry::planar::IntPointPtr& centre,
             int netNo, int clearanceClass) {
  if (!rules::HoleSpacing::clear(&board, padstack, *centre)) return false;
  const geometry::planar::IntBox& boardBox = *board.getBoundingBox();
  board::searchtree::ShapeSearchTree& tree = board.searchTreeManager->getDefaultTree();
  geometry::planar::VectorPtr offset = centre->differenceBy(*geometry::planar::Point::ZERO());
  for (int layer = padstack->fromLayer(); layer <= padstack->toLayer(); layer++) {
    geometry::planar::ConvexShapePtr shape = padstack->getShape(layer);
    if (shape == nullptr) continue;
    auto moved = std::dynamic_pointer_cast<const geometry::planar::ConvexShape>(shape->translateBy(*offset));
    if (moved == nullptr) return false;
    if (!moved->isContainedIn(boardBox)) return false;
    for (Item* item : tree.overlappingItemsWithClearance(moved.get(), layer, {}, clearanceClass)) {
      // Not on a pin, not even of its own net (via in pad).
      if (dynamic_cast<board::model::items::Pin*>(item) != nullptr) return false;
      if (auto* area = dynamic_cast<board::model::items::ConductionArea*>(item)) {
        if (!area->getIsObstacle()) continue;
      }
      if (item->isObstacle(netNo)) return false;
    }
  }
  return true;
}

/// Places the stub via of a backbone: on the border of the zone, inset to keep the via and the
/// clearance inside, where the airline leaves the zone; if that spot is taken, along the border.
geometry::planar::IntPointPtr findStubSpot(RoutingBoard& board, const Box& box, const FloatPoint& inside,
                                           const FloatPoint& outside, core::library::Padstack* padstack,
                                           int netNo, int clearanceClass, double inset, double step) {
  // Where the segment inside -> outside leaves the box.
  double t = 1.0;
  double dx = outside.x - inside.x;
  double dy = outside.y - inside.y;
  if (dx > 0) t = std::min(t, (box.x1 - inside.x) / dx);
  if (dx < 0) t = std::min(t, (box.x0 - inside.x) / dx);
  if (dy > 0) t = std::min(t, (box.y1 - inside.y) / dy);
  if (dy < 0) t = std::min(t, (box.y0 - inside.y) / dy);
  FloatPoint exit(inside.x + t * dx, inside.y + t * dy);
  Box inner{box.x0 + inset, box.y0 + inset, box.x1 - inset, box.y1 - inset};
  if (inner.x0 >= inner.x1 || inner.y0 >= inner.y1) return nullptr;
  // Tangent of the side that is left: along x for the bottom/top sides, along y otherwise.
  double toVertical = std::min(std::abs(exit.x - box.x0), std::abs(exit.x - box.x1));
  double toHorizontal = std::min(std::abs(exit.y - box.y0), std::abs(exit.y - box.y1));
  bool alongX = toHorizontal <= toVertical;
  constexpr int MAX_SHIFTS = 24;
  for (int k = 0; k <= 2 * MAX_SHIFTS; k++) {
    int shift = (k + 1) / 2 * (k % 2 == 1 ? 1 : -1);  // 0, +1, -1, +2, -2, ...
    for (int depth = 0; depth < 3; depth++) {          // then a little deeper into the zone
      double px = exit.x + (alongX ? shift * step : 0);
      double py = exit.y + (alongX ? 0 : shift * step);
      double deeper = depth * step;
      px = std::clamp(px, inner.x0, inner.x1);
      py = std::clamp(py, inner.y0, inner.y1);
      if (alongX) py += (exit.y < (box.y0 + box.y1) / 2 ? deeper : -deeper);
      else px += (exit.x < (box.x0 + box.x1) / 2 ? deeper : -deeper);
      if (!inner.contains(FloatPoint(px, py)) && depth > 0) continue;
      auto centre = geometry::planar::IntPoint::make(static_cast<int>(std::lround(px)), static_cast<int>(std::lround(py)));
      if (viaFits(board, padstack, centre, netNo, clearanceClass)) return centre;
    }
  }
  return nullptr;
}

/// Debug log: the clearance violations of the board, one line each.
void logViolations(core::RoutingJob& job, RoutingBoard& board, const std::string& label, const std::vector<int>& stubIds) {
  if (logger::FRLogger::level() > logger::LogLevel::Debug) return;
  drc::DesignRulesChecker checker(board);
  std::vector<drc::ClearanceViolation> violations = checker.getAllClearanceViolations();
  double mm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  auto describe = [&](Item* item) {
    std::string text = item->className() + "#" + std::to_string(item->getId());
    if (item->netCount() > 0) text += " " + board.rules->nets.get(item->getNetNumber(0))->name;
    if (std::find(stubIds.begin(), stubIds.end(), item->getId()) != stubIds.end()) text += " (stub)";
    text += " fixed=" + std::to_string(static_cast<int>(item->getFixedState()));
    return text;
  };
  job.logDebug("Zoned routing: " + label + ": " + std::to_string(violations.size()) + " violations");
  for (const drc::ClearanceViolation& v : violations) {
    FloatPoint at = v.shape->centreOfGravity();
    job.logDebug("  " + describe(v.firstItem) + " vs " + describe(v.secondItem) + " layer " + std::to_string(v.layer) +
                " at " + fmt(at.x / mm, 2) + "," + fmt(at.y / mm, 2) + " mm, " + fmt(v.actualClearance / mm, 3) + " of " +
                fmt(v.expectedClearance / mm, 3));
  }
}

/// The clearance violations of a board by kind of item pair, most frequent first: "N (Pin/Trace 3, ...)".
std::string violationSummary(RoutingBoard& board) {
  drc::DesignRulesChecker checker(board);
  std::vector<drc::ClearanceViolation> violations = checker.getAllClearanceViolations();
  std::map<std::string, int> byKind;
  for (const drc::ClearanceViolation& v : violations) {
    std::string first = v.firstItem->className() + (v.firstItem->netCount() == 0 ? "(netless)" : "");
    std::string second = v.secondItem->className() + (v.secondItem->netCount() == 0 ? "(netless)" : "");
    if (second < first) std::swap(first, second);
    byKind[first + "/" + second]++;
  }
  std::vector<std::pair<int, std::string>> kinds;
  for (const auto& [kind, count] : byKind) kinds.emplace_back(-count, kind);
  std::sort(kinds.begin(), kinds.end());
  std::string text = std::to_string(violations.size());
  for (size_t k = 0; k < kinds.size() && k < 4; k++) {
    text += (k == 0 ? " (" : ", ") + kinds[k].second + " " + std::to_string(-kinds[k].first);
  }
  return kinds.empty() ? text : text + ")";
}

int openConnections(RoutingBoard& board, int firstNet, int lastNet) {
  int count = 0;
  for (int net = firstNet; net <= lastNet; net++) {
    std::vector<Item*> items = board.getConnectableItems(net);
    if (items.size() < 2) continue;
    count += drc::NetIncompletes(net, items, board).count();
  }
  return count;
}

/// The zones and their connections (steps 1 and 2 of the header): zones sorted by rectangle, each
/// with its local connections and its backbone stubs; zones under minConnections are dropped.
struct ZoneSearch {
  std::vector<Connection> connections;
  std::vector<Zone> zones;
};

ZoneSearch searchZones(RoutingBoard& board, double sigma, double unitsPerMm, double persistence, int minConnections) {
  ZoneSearch result;
  std::vector<Connection>& connections = result.connections;
  connections = collectConnections(board);
  if (connections.empty()) return result;

  // ---- zones and their rectangles ----
  std::vector<std::pair<int, int>> ends = densityZones(connections, sigma, persistence);
  std::map<int, Zone> byRoot;
  for (size_t i = 0; i < connections.size(); i++) {
    if (ends[i].first >= 0 && ends[i].first == ends[i].second) byRoot[ends[i].first].locals.push_back(static_cast<int>(i));
  }
  const geometry::planar::IntBox& boardBox = *board.getBoundingBox();
  const double margin = 2.0 * unitsPerMm;
  std::vector<Zone>& zones = result.zones;
  for (auto& [root, zone] : byRoot) {
    if (static_cast<int>(zone.locals.size()) < minConnections) continue;
    Box box{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (int i : zone.locals) {
      const Connection& c = connections[static_cast<size_t>(i)];
      box.x0 = std::min({box.x0, c.a.x, c.b.x});
      box.y0 = std::min({box.y0, c.a.y, c.b.y});
      box.x1 = std::max({box.x1, c.a.x, c.b.x});
      box.y1 = std::max({box.y1, c.a.y, c.b.y});
    }
    zone.box = Box{std::max(box.x0 - margin, static_cast<double>(boardBox.ll->x)),
                   std::max(box.y0 - margin, static_cast<double>(boardBox.ll->y)),
                   std::min(box.x1 + margin, static_cast<double>(boardBox.ur->x)),
                   std::min(box.y1 + margin, static_cast<double>(boardBox.ur->y))};
    for (int i : zone.locals) {
      const Connection& c = connections[static_cast<size_t>(i)];
      zone.cx += (c.a.x + c.b.x) / 2;
      zone.cy += (c.a.y + c.b.y) / 2;
    }
    zone.cx /= static_cast<double>(zone.locals.size());
    zone.cy /= static_cast<double>(zone.locals.size());
    zones.push_back(std::move(zone));
  }
  // Disjoint rectangles. Two overlapping rectangles are cut apart by a line between their centres,
  // across the axis where the centres lie further apart (the connections across the line become
  // backbones); only zones with almost the same centre are joined. Merging every overlap made one
  // rectangle of most of a dense board.
  const double sameCentre = 2 * margin;
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t i = 0; i < zones.size() && !changed; i++) {
      for (size_t j = i + 1; j < zones.size() && !changed; j++) {
        if (!zones[i].box.overlaps(zones[j].box)) continue;
        changed = true;
        Zone& p = zones[i];
        Zone& q = zones[j];
        double dx = std::abs(p.cx - q.cx);
        double dy = std::abs(p.cy - q.cy);
        if (std::max(dx, dy) < sameCentre) {
          double wp = static_cast<double>(p.locals.size());
          double wq = static_cast<double>(q.locals.size());
          p.cx = (p.cx * wp + q.cx * wq) / (wp + wq);
          p.cy = (p.cy * wp + q.cy * wq) / (wp + wq);
          p.box = Box{std::min(p.box.x0, q.box.x0), std::min(p.box.y0, q.box.y0), std::max(p.box.x1, q.box.x1),
                      std::max(p.box.y1, q.box.y1)};
          p.locals.insert(p.locals.end(), q.locals.begin(), q.locals.end());
          zones.erase(zones.begin() + static_cast<long>(j));
          continue;
        }
        bool alongX = dx >= dy;
        Zone& low = (alongX ? p.cx <= q.cx : p.cy <= q.cy) ? p : q;
        Zone& high = &low == &p ? q : p;
        double& lowEnd = alongX ? low.box.x1 : low.box.y1;
        double& highStart = alongX ? high.box.x0 : high.box.y0;
        double middle = (std::max(alongX ? low.box.x0 : low.box.y0, highStart) + std::min(lowEnd, alongX ? high.box.x1 : high.box.y1)) / 2;
        double cut = std::clamp(middle, alongX ? low.cx : low.cy, alongX ? high.cx : high.cy);
        lowEnd = std::min(lowEnd, cut);
        highStart = std::max(highStart, cut);
        zones.erase(std::remove_if(zones.begin(), zones.end(),
                                   [](const Zone& z) { return z.box.x1 <= z.box.x0 || z.box.y1 <= z.box.y0; }),
                    zones.end());
      }
    }
  }
  // Connections by rectangle: local if both pins are inside, a stub where one pin is inside.
  for (Zone& zone : zones) {
    zone.locals.clear();
    zone.work = 0;
  }
  auto zoneContaining = [&](const FloatPoint& p) {
    for (size_t z = 0; z < zones.size(); z++) {
      if (zones[z].box.contains(p)) return static_cast<int>(z);
    }
    return -1;
  };
  for (size_t i = 0; i < connections.size(); i++) {
    const Connection& c = connections[i];
    int za = zoneContaining(c.a);
    int zb = zoneContaining(c.b);
    if (za >= 0 && za == zb) {
      zones[static_cast<size_t>(za)].locals.push_back(static_cast<int>(i));
      zones[static_cast<size_t>(za)].work += c.length;
      continue;
    }
    if (za >= 0) zones[static_cast<size_t>(za)].stubs.push_back(Stub{static_cast<int>(i), true});
    if (zb >= 0) zones[static_cast<size_t>(zb)].stubs.push_back(Stub{static_cast<int>(i), false});
  }
  zones.erase(std::remove_if(zones.begin(), zones.end(),
                             [&](const Zone& z) { return static_cast<int>(z.locals.size()) < minConnections; }),
              zones.end());
  std::sort(zones.begin(), zones.end(), [](const Zone& a, const Zone& b) {
    return a.box.x0 != b.box.x0 ? a.box.x0 < b.box.x0 : a.box.y0 < b.box.y0;
  });
  return result;
}

/// Step 3 setup: the board copy of one zone (task.id and task.zone set): zone nets, fixed copper,
/// no copper outside, stub vias on the border, keepout around the rectangle, routing settings.
void prepareZoneTask(RoutingBoard& board, const std::vector<Connection>& connections, ZoneTask& task,
                     const settings::RouterSettings& routerSettings, double unitsPerMm, int defaultClass, double sigma,
                     const geometry::planar::IntBox& boardBox) {
  task.board = board.deepCopy();
  RoutingBoard& copy = *task.board;
  const Box& box = task.zone.box;
  std::set<int> zoneNets;
  for (int i : task.zone.locals) zoneNets.insert(connections[static_cast<size_t>(i)].net);
  for (const Stub& s : task.zone.stubs) zoneNets.insert(connections[static_cast<size_t>(s.connection)].net);
  task.firstNewNet = copy.rules->nets.maxNetNumber() + 1;
  std::map<int, int> newNetOf;
  for (int net : zoneNets) {
    rules::Net* original = copy.rules->nets.get(net);
    rules::Net* zoneNet = copy.rules->nets.add(original->name + "~zone" + std::to_string(task.id), 1, false);
    zoneNet->setClass(original->getNetClass());
    newNetOf[net] = zoneNet->netNumber;
    task.originalNet[zoneNet->netNumber] = net;
  }
  // The items of a zone net inside the rectangle move to the zone net.
  for (int net : zoneNets) {
    std::vector<Item*> items = copy.getConnectableItems(net);
    for (Item* item : items) {
      if (item->netCount() != 1) continue;
      geometry::planar::IntBoxPtr itemBox = item->boundingBox();
      if (itemBox == nullptr || itemBox->ll->x <= box.x0 || itemBox->ll->y <= box.y0 || itemBox->ur->x >= box.x1 ||
          itemBox->ur->y >= box.y1) {
        continue;
      }
      item->assignNetNumbers({newNetOf[net]});
    }
  }
  // Every other net is ignored, its copper fixed.
  for (int net = 1; net < task.firstNewNet; net++) {
    rules::Net* other = copy.rules->nets.get(net);
    if (other != nullptr) other->setIgnoredByAutorouter(true);
  }
  for (Trace* trace : copy.getTraces()) {
    if (trace->netCount() > 0 && trace->getNetNumber(0) >= task.firstNewNet) continue;
    if (trace->getFixedState() == FixedState::UNFIXED || trace->getFixedState() == FixedState::SHOVE_FIXED) {
      trace->setFixedState(FixedState::SYSTEM_FIXED);
    }
  }
  for (Via* via : copy.getVias()) {
    if (via->netCount() > 0 && via->getNetNumber(0) >= task.firstNewNet) continue;
    if (via->getFixedState() == FixedState::UNFIXED || via->getFixedState() == FixedState::SHOVE_FIXED) {
      via->setFixedState(FixedState::SYSTEM_FIXED);
    }
  }
  // Copper entirely outside the rectangle goes: the keepout covers it, and its open connections
  // would count as unrouted in the zone (the autorouter counts the ignored nets too).
  std::vector<Item*> outside;
  for (Item* item : copy.getItems()) {
    if (!item->isConnectableType()) continue;
    geometry::planar::IntBoxPtr itemBox = item->boundingBox();
    if (itemBox == nullptr) continue;
    if (itemBox->ur->x < box.x0 || itemBox->ll->x > box.x1 || itemBox->ur->y < box.y0 || itemBox->ll->y > box.y1) {
      outside.push_back(item);
    }
  }
  for (Item* item : outside) {
    // User fixed copper outside goes too (only from this copy): kept, it lay under the keepout
    // and counted as hundreds of violations in every zone.
    if (item->isDeletionForbidden() && item->getComponentId() <= 0 &&
        dynamic_cast<board::model::items::Pin*>(item) == nullptr) {
      item->setFixedState(FixedState::UNFIXED);
    }
    // Pins cannot be deleted: without nets they have no open connections. The pins of a plane
    // net keep it: the plane connects them, and a netless pin in its plane is a violation.
    if (item->isDeletionForbidden()) {
      bool onPlane = item->netCount() == 1 && copy.rules->nets.get(item->getNetNumber(0)) != nullptr &&
                     copy.rules->nets.get(item->getNetNumber(0))->containsPlane();
      if (item->netCount() > 0 && !onPlane) item->assignNetNumbers({});
    } else {
      copy.removeItem(*item);
    }
  }
  for (Item* item : copy.getItems()) task.maxIdBefore = std::max(task.maxIdBefore, item->getId());
  // Stub vias of the backbones.
  for (const Stub& stub : task.zone.stubs) {
    const Connection& c = connections[static_cast<size_t>(stub.connection)];
    const FloatPoint& inside = stub.insideIsFrom ? c.a : c.b;
    const FloatPoint& outside = stub.insideIsFrom ? c.b : c.a;
    rules::Net* original = copy.rules->nets.get(c.net);
    rules::NetClass* netClass = original->getNetClass();
    if (netClass == nullptr || netClass->getViaRule() == nullptr || netClass->getViaRule()->viaCount() == 0) {
      task.stubsMissing++;
      continue;
    }
    const rules::ViaInfoPtr& viaInfo = netClass->getViaRule()->getVia(0);
    core::library::Padstack* padstack = viaInfo->getPadstack();
    int clearanceClass = viaInfo->getClearanceClassIndex();
    geometry::planar::ConvexShapePtr viaShape = padstack->getShape(padstack->fromLayer());
    double viaRadius = viaShape != nullptr ? 0.5 * std::max(viaShape->boundingBox()->width(),
                                                            viaShape->boundingBox()->height())
                                           : sigma;
    double clearance = copy.rules->clearanceMatrix.getValue(clearanceClass, defaultClass, 0, false);
    double inset = viaRadius + 2 * clearance;
    double step = 2 * viaRadius + clearance;
    geometry::planar::IntPointPtr spot =
        findStubSpot(copy, box, inside, outside, padstack, newNetOf[c.net], clearanceClass, inset, step);
    if (spot == nullptr) {
      task.stubsMissing++;
      continue;
    }
    Via* via = copy.insertVia(padstack, spot, {newNetOf[c.net]}, clearanceClass, FixedState::USER_FIXED,
                              viaInfo->attachSmdAllowed());
    if (via == nullptr) {
      task.stubsMissing++;
      continue;
    }
    task.stubIds.insert(via->getId());
    task.stubsPlaced++;
  }
  // Keepout around the rectangle on every layer.
  const double outer = 10 * unitsPerMm;
  Box all{boardBox.ll->x - outer, boardBox.ll->y - outer, boardBox.ur->x + outer, boardBox.ur->y + outer};
  std::vector<Box> keepouts = {Box{all.x0, all.y0, box.x0, all.y1}, Box{box.x1, all.y0, all.x1, all.y1},
                               Box{box.x0, all.y0, box.x1, box.y0}, Box{box.x0, box.y1, box.x1, all.y1}};
  for (int layer = 0; layer < copy.getLayerCount(); layer++) {
    for (const Box& k : keepouts) {
      if (k.x1 <= k.x0 || k.y1 <= k.y0) continue;
      auto area = std::make_shared<const geometry::planar::IntBox>(
          static_cast<int>(std::floor(k.x0)), static_cast<int>(std::floor(k.y0)), static_cast<int>(std::ceil(k.x1)),
          static_cast<int>(std::ceil(k.y1)));
      copy.insertObstacle(area, layer, defaultClass, FixedState::SYSTEM_FIXED);
    }
  }
  task.unroutedBefore = openConnections(copy, task.firstNewNet, copy.rules->nets.maxNetNumber());
  task.violationsBefore = violationSummary(copy);
  auto zoneSettings = std::make_shared<settings::RouterSettings>(routerSettings.clone());
  zoneSettings->autorouter->zoned = false;
  if (zoneSettings->optimizer) zoneSettings->optimizer->enabled = false;
  if (zoneSettings->fanout) zoneSettings->fanout->enabled = false;
  task.settings = zoneSettings;
}

/// Step 3 routing: routes the board copy of a zone with its own autorouter (own stop state).
/// subChannel: the zone publishes to <parent channel>/zone<id> (zoned routing), else to the parent's
/// channel (one rectangle routed for a tool).
void runZoneTask(const core::RoutingJob& parent, ZoneTask& task, bool subChannel = true) {
  auto zoneStarted = std::chrono::steady_clock::now();
  try {
    core::RoutingJob zoneJob;
    zoneJob.name = parent.name;
    zoneJob.shortName = parent.shortName + "/zone" + std::to_string(task.id);
    zoneJob.board = task.board;
    zoneJob.routerSettings = task.settings;
    zoneJob.timeoutAt = parent.timeoutAt;  // own stop state: an autorouter stops its thread when done
    zoneJob.state = core::RoutingJobState::RUNNING;
    zoneJob.debug.channel = subChannel ? zoneChannel(parent, task.id) : parent.debug.channel;
    zoneJob.debug.design = parent.debug.design;
    zoneJob.debug.firstNet = task.firstNewNet;
    if (!zoneJob.debug.channel.empty()) {
      const double upm = task.board->communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
      zoneJob.debug.zone = debugRect(task.id, task.zone.box.x0, task.zone.box.y0, task.zone.box.x1, task.zone.box.y1,
                                     upm, zoneJob.debug.channel);
    }
    core::TimeoutWatch watch(zoneJob);
    pipeline::BatchAutorouter autorouter(zoneJob);
    autorouter.runBatchLoop();
    task.board->finishAutoroute();
    task.unroutedAfter = openConnections(*task.board, task.firstNewNet, task.board->rules->nets.maxNetNumber());
    task.ok = true;
  } catch (const std::exception& e) {
    task.error = e.what();
  }
  task.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - zoneStarted).count();
}

}  // namespace

ZonedRouter::ZonedRouter(core::RoutingJob& job) : job_(job) {}

void ZonedRouter::routeZones() {
  auto started = std::chrono::steady_clock::now();
  RoutingBoard& board = *job_.board;
  const settings::AutorouterSettings& autorouterSettings = *job_.routerSettings->autorouter;
  const double persistence = autorouterSettings.zonedPersistence.value_or(0.2);
  const int minConnections = autorouterSettings.zonedMinConnections.value_or(16);
  const double unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  const int defaultClass = board.rules->clearanceMatrix.getClassCount() > 1 ? 1 : 0;
  const double pitch = 2.0 * board.rules->getDefaultTraceHalfWidth(0) +
                       board.rules->clearanceMatrix.getValue(defaultClass, defaultClass, 0, false);
  const double sigma = pitch > 0 ? pitch : 0.25 * unitsPerMm;

  ZoneSearch search = searchZones(board, sigma, unitsPerMm, persistence, minConnections);
  std::vector<Connection>& connections = search.connections;
  std::vector<Zone>& zones = search.zones;
  const geometry::planar::IntBox& boardBox = *board.getBoundingBox();
  if (connections.empty()) {
    job_.logInfo("Zoned routing: no open connections.");
    return;
  }
  if (zones.size() < 2) {
    job_.logInfo("Zoned routing: " + std::to_string(zones.size()) + " zone(s) with at least " +
                 std::to_string(minConnections) + " local connections; routing the board as a whole.");
    return;
  }

  // The library is shared by the board copies: fill its lazy caches before the threads start.
  for (int k = 1; k <= board.library->padstacks->count(); k++) {
    core::library::Padstack* padstack = board.library->padstacks->get(k);
    if (padstack != nullptr) (void)padstack->getDrillRadius();
  }

  // ---- one board copy per zone (sequential) ----
  std::vector<ZoneTask> tasks(zones.size());
  for (size_t z = 0; z < zones.size(); z++) {
    ZoneTask& task = tasks[z];
    task.id = static_cast<int>(z) + 1;
    task.zone = zones[z];
    prepareZoneTask(board, connections, task, *job_.routerSettings, unitsPerMm, defaultClass, sigma, boardBox);
  }

  // ---- zones in parallel, largest first ----
  int threads = autorouterSettings.maxThreads.value_or(0);
  if (threads <= 0) threads = static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
  threads = std::min(threads, static_cast<int>(tasks.size()));
  std::vector<size_t> order(tasks.size());
  for (size_t k = 0; k < order.size(); k++) order[k] = k;
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t a, size_t b) { return tasks[a].zone.work > tasks[b].zone.work; });
  job_.logInfo("Zoned routing: " + std::to_string(tasks.size()) + " zones, " + std::to_string(connections.size()) +
               " open connections, " + std::to_string(threads) + " threads.");
  if (!job_.debug.channel.empty()) {
    job_.debug.zones.clear();
    for (const ZoneTask& task : tasks) {
      job_.debug.zones.push_back(debugRect(task.id, task.zone.box.x0, task.zone.box.y0, task.zone.box.x1,
                                           task.zone.box.y1, unitsPerMm, zoneChannel(job_, task.id)));
    }
    debugview::DebugPublisher::publish(job_.debug, board,
                                       {"zones", 0, "routing " + std::to_string(tasks.size()) + " zones", true,
                                        std::nullopt, {{"zones", static_cast<double>(tasks.size())}}});
  }
  std::atomic<size_t> next{0};
  auto worker = [&]() {
    for (;;) {
      size_t k = next.fetch_add(1);
      if (k >= order.size()) return;
      ZoneTask& task = tasks[order[k]];
      runZoneTask(job_, task);
    }
  };
  std::vector<std::thread> pool;
  for (int t = 0; t < threads; t++) pool.emplace_back(worker);
  for (std::thread& t : pool) t.join();

  // ---- merge in zone order ----
  int mergedTraces = 0;
  int mergedVias = 0;
  for (ZoneTask& task : tasks) {
    double width = (task.zone.box.x1 - task.zone.box.x0) / unitsPerMm;
    double height = (task.zone.box.y1 - task.zone.box.y0) / unitsPerMm;
    if (!task.ok) {
      job_.logWarning("Zoned routing: zone " + std::to_string(task.id) + " failed: " + task.error);
      continue;
    }
    job_.logInfo("Zoned routing: zone " + std::to_string(task.id) + " " + fmt(width, 1) + "x" + fmt(height, 1) +
                 " mm, " + std::to_string(task.zone.locals.size()) + " local connections, " +
                 std::to_string(task.stubsPlaced) + " stubs (" + std::to_string(task.stubsMissing) +
                 " not placed), open " + std::to_string(task.unroutedBefore) + " -> " +
                 std::to_string(task.unroutedAfter) + ", " + fmt(task.seconds, 2) + " s, " + task.violationsBefore + " violations in the zone copy before routing.");
    std::vector<Item*> created;
    for (Item* item : task.board->getItems()) {
      if (item->getId() <= task.maxIdBefore || item->netCount() != 1) continue;
      if (item->getNetNumber(0) < task.firstNewNet) continue;
      if (dynamic_cast<Trace*>(item) == nullptr && dynamic_cast<Via*>(item) == nullptr) continue;
      created.push_back(item);
    }
    std::sort(created.begin(), created.end(), [](Item* a, Item* b) { return a->getId() < b->getId(); });
    for (Item* item : created) {
      int originalNet = task.originalNet[item->getNetNumber(0)];
      if (auto* trace = dynamic_cast<board::model::trace::PolylineTrace*>(item)) {
        board.insertTraceWithoutCleaning(trace->polyline(), trace->getLayer(), trace->getHalfWidth(), {originalNet},
                                         trace->clearanceClassIndex(), trace->getFixedState());
        mergedTraces++;
      } else if (auto* via = dynamic_cast<Via*>(item)) {
        Via* merged = board.insertVia(via->getPadstack(), via->getCenter(), {originalNet}, via->clearanceClassIndex(),
                                      via->getFixedState(), via->attachAllowed);
        if (merged != nullptr && task.stubIds.count(via->getId()) > 0) stubViaIds_.push_back(merged->getId());
        mergedVias++;
      }
    }
    task.board.reset();
  }
  logViolations(job_, board, "after merge", stubViaIds_);
  debugview::DebugPublisher::publish(job_.debug, board,
                                     {"zones", 0, "zones merged, backbones next", true, std::nullopt, {}});
  double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  job_.logInfo("Zoned routing: merged " + std::to_string(mergedTraces) + " traces and " + std::to_string(mergedVias) +
               " vias (" + std::to_string(stubViaIds_.size()) + " stub vias) in " + fmt(seconds, 2) +
               " s; the backbones follow in the routing stage.");
}

void ZonedRouter::cleanupStubs() {
  if (stubViaIds_.empty()) return;
  RoutingBoard& board = *job_.board;
  int removed = 0;
  int kept = 0;
  for (int id : stubViaIds_) {
    auto* via = dynamic_cast<Via*>(board.getItem(id));
    if (via == nullptr) continue;
    via->setFixedState(FixedState::UNFIXED);
    int traces = 0;
    int layer = -1;
    bool oneLayer = true;
    bool others = false;
    for (Item* contact : via->getNormalContacts()) {
      if (auto* trace = dynamic_cast<Trace*>(contact)) {
        traces++;
        if (layer < 0) layer = trace->getLayer();
        else if (layer != trace->getLayer()) oneLayer = false;
      } else {
        others = true;
      }
    }
    if (others || traces < 2 || !oneLayer || via->netCount() != 1) {
      kept++;
      continue;
    }
    int net = via->getNetNumber(0);
    int before = drc::NetIncompletes(net, board.getConnectableItems(net), board).count();
    core::library::Padstack* padstack = via->getPadstack();
    geometry::planar::PointPtr centre = via->getCenter();
    int clearanceClass = via->clearanceClassIndex();
    bool attach = via->attachAllowed;
    board.removeItem(*via);
    int after = drc::NetIncompletes(net, board.getConnectableItems(net), board).count();
    if (after > before) {  // the traces did not meet: the via stays
      board.insertVia(padstack, centre, {net}, clearanceClass, FixedState::UNFIXED, attach);
      kept++;
    } else {
      removed++;
    }
  }
  logViolations(job_, board, "after cleanup", {});
  job_.logInfo("Zoned routing: " + std::to_string(removed) + " stub vias removed (traces on one layer), " +
               std::to_string(kept) + " kept.");
  stubViaIds_.clear();
}

ZoneSearchSummary findZones(board::facade::RoutingBoard& board, double persistence, int minConnections,
                            bool includeNets) {
  const double unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  const int defaultClass = board.rules->clearanceMatrix.getClassCount() > 1 ? 1 : 0;
  const double pitch = 2.0 * board.rules->getDefaultTraceHalfWidth(0) +
                       board.rules->clearanceMatrix.getValue(defaultClass, defaultClass, 0, false);
  const double sigma = pitch > 0 ? pitch : 0.25 * unitsPerMm;
  ZoneSearch search = searchZones(board, sigma, unitsPerMm, persistence, minConnections);

  ZoneSearchSummary summary;
  summary.openConnections = static_cast<int>(search.connections.size());
  std::vector<int> touched(search.connections.size(), 0);  // 1 local, 2 backbone
  for (size_t z = 0; z < search.zones.size(); z++) {
    const Zone& zone = search.zones[z];
    ZoneSummary out;
    out.id = static_cast<int>(z) + 1;
    out.x0Mm = zone.box.x0 / unitsPerMm;
    out.y0Mm = zone.box.y0 / unitsPerMm;
    out.x1Mm = zone.box.x1 / unitsPerMm;
    out.y1Mm = zone.box.y1 / unitsPerMm;
    out.localConnections = static_cast<int>(zone.locals.size());
    out.backbones = static_cast<int>(zone.stubs.size());
    double cx = 0;
    double cy = 0;
    std::set<int> nets;
    for (int i : zone.locals) {
      const Connection& c = search.connections[static_cast<size_t>(i)];
      cx += (c.a.x + c.b.x) / 2;
      cy += (c.a.y + c.b.y) / 2;
      out.airlineLengthMm += c.length / unitsPerMm;
      nets.insert(c.net);
      touched[static_cast<size_t>(i)] = 1;
    }
    for (const Stub& stub : zone.stubs) {
      nets.insert(search.connections[static_cast<size_t>(stub.connection)].net);
      if (touched[static_cast<size_t>(stub.connection)] == 0) touched[static_cast<size_t>(stub.connection)] = 2;
    }
    if (!zone.locals.empty()) {
      out.centreXMm = cx / static_cast<double>(zone.locals.size()) / unitsPerMm;
      out.centreYMm = cy / static_cast<double>(zone.locals.size()) / unitsPerMm;
    } else {
      out.centreXMm = (out.x0Mm + out.x1Mm) / 2;
      out.centreYMm = (out.y0Mm + out.y1Mm) / 2;
    }
    out.netCount = static_cast<int>(nets.size());
    if (includeNets) {
      for (int net : nets) {
        const rules::Net* n = board.rules->nets.get(net);
        if (n != nullptr) out.nets.push_back(n->name);
      }
    }
    summary.zones.push_back(std::move(out));
  }
  for (int t : touched) {
    if (t == 1) summary.localConnections++;
    else if (t == 2) summary.backboneConnections++;
    else summary.unzonedConnections++;
  }
  return summary;
}

ZoneDetail findZoneDetail(board::facade::RoutingBoard& board, double persistence, int minConnections, int zoneId) {
  const double unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  const int defaultClass = board.rules->clearanceMatrix.getClassCount() > 1 ? 1 : 0;
  const double pitch = 2.0 * board.rules->getDefaultTraceHalfWidth(0) +
                       board.rules->clearanceMatrix.getValue(defaultClass, defaultClass, 0, false);
  const double sigma = pitch > 0 ? pitch : 0.25 * unitsPerMm;
  ZoneSearch search = searchZones(board, sigma, unitsPerMm, persistence, minConnections);
  ZoneDetail detail;
  detail.zoneCount = static_cast<int>(search.zones.size());
  if (zoneId < 1 || zoneId > detail.zoneCount) return detail;
  const Zone& zone = search.zones[static_cast<size_t>(zoneId - 1)];
  detail.found = true;
  detail.x0 = zone.box.x0;
  detail.y0 = zone.box.y0;
  detail.x1 = zone.box.x1;
  detail.y1 = zone.box.y1;
  for (int i : zone.locals) {
    const Connection& c = search.connections[static_cast<size_t>(i)];
    detail.localItemIds.push_back(c.fromId);
    detail.localItemIds.push_back(c.toId);
  }
  for (const Stub& stub : zone.stubs) {
    const Connection& c = search.connections[static_cast<size_t>(stub.connection)];
    ZoneRemoteEnd end;
    end.net = c.net;
    end.insideItemId = stub.insideIsFrom ? c.fromId : c.toId;
    end.outsideItemId = stub.insideIsFrom ? c.toId : c.fromId;
    const FloatPoint& inside = stub.insideIsFrom ? c.a : c.b;
    const FloatPoint& outside = stub.insideIsFrom ? c.b : c.a;
    end.insideX = inside.x;
    end.insideY = inside.y;
    end.outsideX = outside.x;
    end.outsideY = outside.y;
    detail.remoteEnds.push_back(end);
  }
  return detail;
}

namespace {

/// A rectangle of the job board as a zone task: with ripUp the wiring of the nets with a pin inside
/// goes first; the open connections inside are local, those leaving it are stubs. The board copy is
/// prepared (prepareZoneTask) only when the zone has a connection.
struct RectTask {
  ZoneTask task;
  std::vector<Connection> connections;
  int rippedUp = 0;
  double unitsPerMm = 0;
  double pitch = 0;
  bool prepared = false;
};

std::vector<ZoneRouteResult::Open> listOpen(const ZoneTask& task, RoutingBoard& copy) {
  std::vector<ZoneRouteResult::Open> open;
  auto describe = [&](Item* item) -> std::string {
    if (auto* pin = dynamic_cast<board::model::items::Pin*>(item)) {
      return pin->componentName().value_or("?") + "-" + pin->name().value_or("?");
    }
    if (dynamic_cast<Via*>(item) != nullptr) return task.stubIds.count(item->getId()) > 0 ? "stub" : "via";
    return "trace";
  };
  for (int net = task.firstNewNet; net <= copy.rules->nets.maxNetNumber() && open.size() < 200; net++) {
    std::vector<Item*> items = copy.getConnectableItems(net);
    if (items.size() < 2) continue;
    drc::NetIncompletes incompletes(net, items, copy);
    for (const drc::AirLine& line : incompletes.getIncompletes()) {
      std::string name = line.net != nullptr ? line.net->name : std::to_string(net);
      size_t cut = name.rfind("~zone");
      if (cut != std::string::npos) name = name.substr(0, cut);
      open.push_back(ZoneRouteResult::Open{name, describe(line.fromItem), describe(line.toItem), line.fromCorner.x,
                                           line.fromCorner.y, line.toCorner.x, line.toCorner.y});
    }
  }
  return open;
}

RectTask makeRectTask(core::RoutingJob& job, const Box& box, bool ripUp) {
  RectTask rt;
  RoutingBoard& board = *job.board;
  rt.unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  const int defaultClass = board.rules->clearanceMatrix.getClassCount() > 1 ? 1 : 0;
  rt.pitch = 2.0 * board.rules->getDefaultTraceHalfWidth(0) +
             board.rules->clearanceMatrix.getValue(defaultClass, defaultClass, 0, false);
  const double sigma = rt.pitch > 0 ? rt.pitch : 0.25 * rt.unitsPerMm;
  if (ripUp) {
    std::set<int> nets;
    for (Item* item : board.getItems()) {
      if (dynamic_cast<board::model::items::Pin*>(item) == nullptr) continue;
      geometry::planar::IntBoxPtr b = item->boundingBox();
      if (b == nullptr) continue;
      FloatPoint centre{0.5 * (b->ll->x + b->ur->x), 0.5 * (b->ll->y + b->ur->y)};
      if (!box.contains(centre)) continue;
      for (int k = 0; k < item->netCount(); k++) nets.insert(item->getNetNumber(k));
    }
    std::vector<Item*> wiring;
    for (Trace* trace : board.getTraces()) {
      if (trace->netCount() == 1 && nets.count(trace->getNetNumber(0)) > 0) wiring.push_back(trace);
    }
    for (Via* via : board.getVias()) {
      if (via->netCount() == 1 && nets.count(via->getNetNumber(0)) > 0) wiring.push_back(via);
    }
    for (Item* item : wiring) {
      if (item->isDeletionForbidden()) item->setFixedState(FixedState::UNFIXED);
      board.removeItem(*item);
      rt.rippedUp++;
    }
  }
  rt.connections = collectConnections(board);
  rt.task.id = 1;
  rt.task.zone.box = box;
  for (size_t i = 0; i < rt.connections.size(); i++) {
    const Connection& c = rt.connections[i];
    bool a = box.contains(c.a);
    bool b = box.contains(c.b);
    if (a && b) {
      rt.task.zone.locals.push_back(static_cast<int>(i));
      rt.task.zone.work += c.length;
    } else if (a || b) {
      rt.task.zone.stubs.push_back(Stub{static_cast<int>(i), a});
    }
  }
  if (rt.task.zone.locals.empty() && rt.task.zone.stubs.empty()) return rt;
  for (int k = 1; k <= board.library->padstacks->count(); k++) {
    core::library::Padstack* padstack = board.library->padstacks->get(k);
    if (padstack != nullptr) (void)padstack->getDrillRadius();
  }
  prepareZoneTask(board, rt.connections, rt.task, *job.routerSettings, rt.unitsPerMm, defaultClass, sigma,
                  *board.getBoundingBox());
  rt.prepared = true;
  return rt;
}

/// Traces and vias the router added to the zone copy (stub vias not counted).
void countRouting(ZoneTask& task, double unitsPerMm, int& traces, int& vias, double& lengthMm) {
  for (Item* item : task.board->getItems()) {
    if (item->getId() <= task.maxIdBefore || item->netCount() != 1) continue;
    if (item->getNetNumber(0) < task.firstNewNet || task.stubIds.count(item->getId()) > 0) continue;
    if (auto* trace = dynamic_cast<Trace*>(item)) {
      traces++;
      lengthMm += trace->getLength() / unitsPerMm;
    } else if (dynamic_cast<Via*>(item) != nullptr) {
      vias++;
    }
  }
}

}  // namespace

ZoneRouteResult routeZoneRect(core::RoutingJob& job, double x0, double y0, double x1, double y1, bool ripUp) {
  ZoneRouteResult result;
  auto started = std::chrono::steady_clock::now();
  RectTask rt = makeRectTask(job, Box{x0, y0, x1, y1}, ripUp);
  ZoneTask& task = rt.task;
  result.rippedUp = rt.rippedUp;
  result.localConnections = static_cast<int>(task.zone.locals.size());
  result.backbones = static_cast<int>(task.zone.stubs.size());
  if (!rt.prepared) {
    result.ok = true;
    result.setupSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return result;
  }
  result.stubsPlaced = task.stubsPlaced;
  result.stubsMissing = task.stubsMissing;
  result.unroutedBefore = task.unroutedBefore;
  result.violationsBefore = task.violationsBefore;
  result.setupSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();

  runZoneTask(job, task, false);
  result.ok = task.ok;
  result.error = task.error;
  result.unroutedAfter = task.unroutedAfter;
  result.routeSeconds = task.seconds;
  if (task.ok) {
    countRouting(task, rt.unitsPerMm, result.traces, result.vias, result.traceLengthMm);
    result.open = listOpen(task, *task.board);
  }
  return result;
}

namespace {

using board::model::items::Pin;
using board::model::structure::Component;
using geometry::planar::IntPoint;
using geometry::planar::IntPointPtr;

/// A moveable part: its pins and body relative to its location, at the original pose.
struct PartGeometry {
  int componentId = 0;
  std::string name;
  FloatPoint origin;               // original location
  std::vector<int> pinIds;
  std::vector<FloatPoint> pinOffsets;
  std::vector<int> pinNets;        // zone net of each pin, 0 none
  double bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;  // body box relative to the location
  bool front = true;
  bool through = false;
  int signalPins = 0;
};

/// Rotation by quarter x 90 degrees, as FloatPoint::rotate (counter clockwise, board frame).
FloatPoint turn(const FloatPoint& p, int quarter) {
  switch (((quarter % 4) + 4) % 4) {
    case 1: return FloatPoint(-p.y, p.x);
    case 2: return FloatPoint(-p.x, -p.y);
    case 3: return FloatPoint(p.y, -p.x);
    default: return p;
  }
}

Box turnedBox(const PartGeometry& g, const FloatPoint& at, int quarter) {
  FloatPoint a = turn(FloatPoint(g.bx0, g.by0), quarter);
  FloatPoint b = turn(FloatPoint(g.bx1, g.by1), quarter);
  return Box{at.x + std::min(a.x, b.x), at.y + std::min(a.y, b.y), at.x + std::max(a.x, b.x),
             at.y + std::max(a.y, b.y)};
}

std::vector<Item*> componentItems(RoutingBoard& board, int componentId) {
  std::vector<Item*> items;
  for (Item* item : board.getItems()) {
    if (item->getComponentId() == componentId) items.push_back(item);
  }
  return items;
}

/// Moves a component (all its items) to target, turned by quarter x 90 degrees about its location.
void moveComponent(RoutingBoard& board, int componentId, const FloatPoint& target, int quarter) {
  Component* component = board.components.get(componentId);
  std::vector<Item*> items = componentItems(board, componentId);
  for (Item* item : items) board.searchTreeManager->remove(*item);
  IntPointPtr location = component->getLocation()->toFloat().round();
  if (quarter % 4 != 0) {
    double angle = 90.0 * (quarter % 4);
    component->rotate(angle, *location, board.components.getFlipStyleRotateFirst());
    for (Item* item : items) item->rotateApprox(angle, location->toFloat());
  }
  IntPointPtr to = target.round();
  geometry::planar::VectorPtr shift = to->differenceBy(*location);
  component->translateBy(*shift);
  for (Item* item : items) item->translateBy(*shift);
  for (Item* item : items) board.searchTreeManager->insert(*item);
  board.invalidateEdgePinNetCache();
}

struct Obstacle {
  Box box;
  bool front;
  bool through;
};

bool clashes(const std::vector<Obstacle>& obstacles, const Box& body, bool front, bool through, double spacing) {
  for (const Obstacle& o : obstacles) {
    if (!(through || o.through || o.front == front)) continue;
    if (body.x0 < o.box.x1 + spacing && o.box.x0 < body.x1 + spacing && body.y0 < o.box.y1 + spacing &&
        o.box.y0 < body.y1 + spacing) {
      return true;
    }
  }
  return false;
}

struct Candidate {
  FloatPoint at;
  int quarter = 0;
  double score = 0;
};

bool isConnector(const std::string& name) {
  size_t n = 0;
  while (n < name.size() && std::isalpha(static_cast<unsigned char>(name[n]))) n++;
  std::string prefix = name.substr(0, n);
  for (char& c : prefix) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return prefix == "J" || prefix == "P" || prefix == "CN" || prefix == "X" || prefix == "CON" || prefix == "USB";
}

/// Routes only the given zone nets: the other zone nets are ignored and their copper fixed (shove
/// fixed copper can still be ripped up); everything goes back afterwards.
int routeNets(const core::RoutingJob& parent, const std::shared_ptr<RoutingBoard>& board,
              const std::shared_ptr<settings::RouterSettings>& routerSettings, int firstNewNet,
              const std::set<int>& nets, std::optional<std::chrono::steady_clock::time_point> until);

int routeOnce(const core::RoutingJob& parent, const std::shared_ptr<RoutingBoard>& board,
              const std::shared_ptr<settings::RouterSettings>& routerSettings, int firstNewNet,
              std::optional<std::chrono::steady_clock::time_point> until = std::nullopt) {
  core::RoutingJob zoneJob;
  zoneJob.name = parent.name;
  zoneJob.shortName = parent.shortName + "/place";
  zoneJob.debug = parent.debug;
  zoneJob.board = board;
  zoneJob.routerSettings = routerSettings;
  zoneJob.timeoutAt = until.has_value() ? until : parent.timeoutAt;
  zoneJob.state = core::RoutingJobState::RUNNING;
  core::TimeoutWatch watch(zoneJob);
  pipeline::BatchAutorouter autorouter(zoneJob);
  autorouter.runBatchLoop();
  return openConnections(*board, firstNewNet, board->rules->nets.maxNetNumber());
}

int routeNets(const core::RoutingJob& parent, const std::shared_ptr<RoutingBoard>& board,
              const std::shared_ptr<settings::RouterSettings>& routerSettings, int firstNewNet,
              const std::set<int>& nets, std::optional<std::chrono::steady_clock::time_point> until) {
  const int last = board->rules->nets.maxNetNumber();
  std::vector<rules::Net*> ignored;
  for (int net = firstNewNet; net <= last; net++) {
    if (nets.count(net) > 0) continue;
    rules::Net* other = board->rules->nets.get(net);
    if (other == nullptr || other->isIgnoredByAutorouter()) continue;
    other->setIgnoredByAutorouter(true);
    ignored.push_back(other);
  }
  std::vector<Item*> frozen;
  auto freeze = [&](Item* item) {
    if (item->netCount() != 1 || item->getNetNumber(0) < firstNewNet || nets.count(item->getNetNumber(0)) > 0) return;
    if (item->getFixedState() != FixedState::UNFIXED) return;
    item->setFixedState(FixedState::SYSTEM_FIXED);
    frozen.push_back(item);
  };
  for (Trace* trace : board->getTraces()) freeze(trace);
  for (Via* via : board->getVias()) freeze(via);
  int open = routeOnce(parent, board, routerSettings, firstNewNet, until);
  for (rules::Net* net : ignored) net->setIgnoredByAutorouter(false);
  // Zone nets have no system fixed copper of their own, so a sweep restores them.
  for (Trace* trace : board->getTraces()) {
    if (trace->getFixedState() == FixedState::SYSTEM_FIXED && trace->netCount() == 1 &&
        trace->getNetNumber(0) >= firstNewNet) {
      trace->setFixedState(FixedState::UNFIXED);
    }
  }
  for (Via* via : board->getVias()) {
    if (via->getFixedState() == FixedState::SYSTEM_FIXED && via->netCount() == 1 && via->getNetNumber(0) >= firstNewNet) {
      via->setFixedState(FixedState::UNFIXED);
    }
  }
  return open;
}

}  // namespace

ZonePlaceResult placeAndRouteZone(core::RoutingJob& job, double x0, double y0, double x1, double y1,
                                  const ZonePlaceOptions& options) {
  ZonePlaceResult result;
  auto started = std::chrono::steady_clock::now();
  Box box{x0, y0, x1, y1};
  RectTask rt = makeRectTask(job, box, options.ripUp);
  ZoneTask& task = rt.task;
  result.localConnections = static_cast<int>(task.zone.locals.size());
  result.backbones = static_cast<int>(task.zone.stubs.size());
  if (!rt.prepared) {
    result.ok = true;
    return result;
  }
  const double upm = rt.unitsPerMm;
  const double spacing = options.spacingMm > 0 ? options.spacingMm * upm : 2 * rt.pitch;
  const double step = std::max(0.05, options.stepMm) * upm;
  const double radius = options.searchRadiusMm * upm;
  auto routerSettings = std::make_shared<settings::RouterSettings>(task.settings->clone());
  routerSettings->autorouter->maxPasses = std::max(1, options.passesPerPart);
  std::shared_ptr<RoutingBoard> current = task.board;
  if (!job.debug.channel.empty()) {
    job.debug.zone = debugRect(0, x0, y0, x1, y1, upm, job.debug.channel);
    job.debug.firstNet = task.firstNewNet;
  }

  // ---- the moveable parts of the rectangle ----
  std::vector<PartGeometry> parts;
  for (Component* component : current->components.getAll()) {
    if (component->positionFixed || !component->isPlaced()) continue;
    if (options.keepConnectors && isConnector(component->name)) continue;
    FloatPoint location = component->getLocation()->toFloat();
    if (!box.contains(location)) continue;
    PartGeometry g;
    g.componentId = component->id;
    g.name = component->name;
    g.origin = location;
    g.front = component->placedOnFront();
    bool first = true;
    for (Item* item : componentItems(*current, component->id)) {
      geometry::planar::IntBoxPtr b = item->boundingBox();
      if (b != nullptr) {
        double bx0 = b->ll->x - location.x, by0 = b->ll->y - location.y;
        double bx1 = b->ur->x - location.x, by1 = b->ur->y - location.y;
        if (first) {
          g.bx0 = bx0, g.by0 = by0, g.bx1 = bx1, g.by1 = by1;
          first = false;
        } else {
          g.bx0 = std::min(g.bx0, bx0), g.by0 = std::min(g.by0, by0);
          g.bx1 = std::max(g.bx1, bx1), g.by1 = std::max(g.by1, by1);
        }
      }
      auto* pin = dynamic_cast<Pin*>(item);
      if (pin == nullptr) continue;
      g.pinIds.push_back(pin->getId());
      g.pinOffsets.push_back(FloatPoint(pin->getCenter()->toFloat().x - location.x,
                                        pin->getCenter()->toFloat().y - location.y));
      int net = pin->netCount() > 0 ? pin->getNetNumber(0) : 0;
      g.pinNets.push_back(net >= task.firstNewNet ? net : 0);
      if (net >= task.firstNewNet) g.signalPins++;
      core::library::Padstack* padstack = pin->getPadstack();
      if (padstack != nullptr && padstack->fromLayer() != padstack->toLayer()) g.through = true;
    }
    if (g.pinIds.empty() || first) continue;
    parts.push_back(std::move(g));
  }
  if (parts.empty()) {
    result.ok = true;
    return result;
  }
  // ---- the time budget: timeoutFactor x secondsPerPart a part, capped by the job's timeout ----
  if (options.secondsPerPart > 0) {
    auto until = started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(
                               options.timeoutFactor * options.secondsPerPart * static_cast<double>(parts.size())));
    if (!job.timeoutAt.has_value() || until < *job.timeoutAt) job.timeoutAt = until;
  }
  if (job.timeoutAt.has_value()) result.budgetSeconds = std::chrono::duration<double>(*job.timeoutAt - started).count();

  // ---- the priority nets (zone net numbers) and their open connections ----
  // The order of priorityNets is a rank: the first net weighs more than all those after it.
  std::set<int> priority;
  std::map<int, int> rankOf;  // zone net -> index in priorityNets
  const int ranks = static_cast<int>(options.priorityNets.size());
  for (int net = task.firstNewNet; net <= current->rules->nets.maxNetNumber(); net++) {
    rules::Net* zoneNet = current->rules->nets.get(net);
    if (zoneNet == nullptr) continue;
    std::string name = zoneNet->name;
    size_t cut = name.rfind("~zone");
    if (cut != std::string::npos) name = name.substr(0, cut);
    for (int r = 0; r < ranks; r++) {
      if (options.priorityNets[r] == name) {
        priority.insert(net);
        rankOf.emplace(net, r);
        break;
      }
    }
  }
  // Open connections per rank; compared lexicographically, fewer open on an earlier net wins.
  using RankedOpen = std::vector<int>;
  auto priorityOpen = [&](RoutingBoard& b) {
    RankedOpen count(ranks, 0);
    for (int net : priority) {
      std::vector<Item*> items = b.getConnectableItems(net);
      if (items.size() < 2) continue;
      drc::NetIncompletes incompletes(net, items, b);
      count[rankOf[net]] += static_cast<int>(incompletes.getIncompletes().size());
    }
    return count;
  };
  auto noWorse = [](const RankedOpen& a, const RankedOpen& b) {
    for (size_t k = 0; k < a.size(); k++) {
      if (a[k] > b[k]) return false;
    }
    return true;
  };
  auto total = [](const RankedOpen& a) {
    int sum = 0;
    for (int v : a) sum += v;
    return sum;
  };

  // ---- lift them: far from the board, nets of their pins taken away ----
  const geometry::planar::IntBox& boardBox = *current->getBoundingBox();
  FloatPoint park(boardBox.ur->x + 100 * upm, boardBox.ur->y + 100 * upm);
  for (const PartGeometry& g : parts) {
    moveComponent(*current, g.componentId, park, 0);
    for (int id : g.pinIds) {
      Item* pin = current->getItem(id);
      if (pin != nullptr) pin->assignNetNumbers({});
    }
  }

  // ---- fixed obstacles and fixed ends inside the rectangle ----
  std::vector<Obstacle> obstacles;
  // SMD pins by side: a pin over a pin of the other side leaves no room for the via between them.
  struct SidePin {
    FloatPoint at;
    bool front;
  };
  std::vector<SidePin> sidePins;
  double viaGap = 2 * rt.pitch;
  for (int net = task.firstNewNet; net <= current->rules->nets.maxNetNumber(); net++) {
    rules::Net* zoneNet = current->rules->nets.get(net);
    rules::NetClass* netClass = zoneNet != nullptr ? zoneNet->getNetClass() : nullptr;
    if (netClass == nullptr || netClass->getViaRule() == nullptr || netClass->getViaRule()->viaCount() == 0) continue;
    const rules::ViaInfoPtr& viaInfo = netClass->getViaRule()->getVia(0);
    core::library::Padstack* padstack = viaInfo->getPadstack();
    geometry::planar::ConvexShapePtr viaShape = padstack->getShape(padstack->fromLayer());
    if (viaShape == nullptr) continue;
    double diameter = std::max(viaShape->boundingBox()->width(), viaShape->boundingBox()->height());
    // A via between the two pads: its diameter and a clearance on each side, beyond the pad halves
    // (taken as one pitch together).
    viaGap = diameter + 2 * (rt.pitch - 2.0 * current->rules->getDefaultTraceHalfWidth(0)) + rt.pitch;
    break;
  }
  // Around a pin of a priority net: free room (both sides) for its via and its way out.
  const double reserve = options.reserveMm > 0 ? options.reserveMm * upm : 0.5 * viaGap;
  auto reserveBox = [&](const FloatPoint& p) { return Box{p.x - reserve, p.y - reserve, p.x + reserve, p.y + reserve}; };
  auto pinGapOk = [&](const PartGeometry& g, const FloatPoint& at, int quarter) {
    if (g.through) return true;
    for (const FloatPoint& offset : g.pinOffsets) {
      FloatPoint q = turn(offset, quarter);
      FloatPoint p(at.x + q.x, at.y + q.y);
      for (const SidePin& other : sidePins) {
        if (other.front == g.front) continue;
        if (std::fabs(other.at.x - p.x) < viaGap && std::fabs(other.at.y - p.y) < viaGap) return false;
      }
    }
    return true;
  };
  std::map<int, std::vector<FloatPoint>> ends;  // zone net -> placed pins and stub vias
  std::vector<Obstacle> reserved;               // room kept around the pins of priority nets
  std::set<int> liftedComponents;
  for (const PartGeometry& g : parts) liftedComponents.insert(g.componentId);
  for (Component* component : current->components.getAll()) {
    if (liftedComponents.count(component->id) > 0 || !component->isPlaced()) continue;
    bool any = false;
    Box body{0, 0, 0, 0};
    bool through = false;
    for (Item* item : componentItems(*current, component->id)) {
      geometry::planar::IntBoxPtr b = item->boundingBox();
      if (b == nullptr) continue;
      Box ib{static_cast<double>(b->ll->x), static_cast<double>(b->ll->y), static_cast<double>(b->ur->x),
             static_cast<double>(b->ur->y)};
      if (!ib.overlaps(Box{box.x0 - spacing, box.y0 - spacing, box.x1 + spacing, box.y1 + spacing})) continue;
      body = any ? Box{std::min(body.x0, ib.x0), std::min(body.y0, ib.y0), std::max(body.x1, ib.x1),
                       std::max(body.y1, ib.y1)}
                 : ib;
      any = true;
      if (auto* pin = dynamic_cast<Pin*>(item)) {
        core::library::Padstack* padstack = pin->getPadstack();
        if (padstack != nullptr && padstack->fromLayer() != padstack->toLayer()) through = true;
        else sidePins.push_back(SidePin{pin->getCenter()->toFloat(), component->placedOnFront()});
        if (pin->netCount() > 0 && pin->getNetNumber(0) >= task.firstNewNet) {
          ends[pin->getNetNumber(0)].push_back(pin->getCenter()->toFloat());
          if (priority.count(pin->getNetNumber(0)) > 0) {
            reserved.push_back(Obstacle{reserveBox(pin->getCenter()->toFloat()), true, true});
          }
        }
      }
    }
    if (any) obstacles.push_back(Obstacle{body, component->placedOnFront(), through});
  }
  obstacles.insert(obstacles.end(), reserved.begin(), reserved.end());
  for (int id : task.stubIds) {
    Item* via = current->getItem(id);
    if (via == nullptr || via->netCount() == 0) continue;
    geometry::planar::IntBoxPtr b = via->boundingBox();
    obstacles.push_back(Obstacle{Box{static_cast<double>(b->ll->x), static_cast<double>(b->ll->y),
                                     static_cast<double>(b->ur->x), static_cast<double>(b->ur->y)},
                                 true, true});
    ends[via->getNetNumber(0)].push_back(dynamic_cast<Via*>(via)->getCenter()->toFloat());
  }

  auto pinScore = [&](const PartGeometry& g, const FloatPoint& at, int quarter, int& connected) {
    double score = 0;
    connected = 0;
    for (size_t k = 0; k < g.pinIds.size(); k++) {
      auto it = ends.find(g.pinNets[k]);
      if (g.pinNets[k] == 0 || it == ends.end() || it->second.empty()) continue;
      FloatPoint p = turn(g.pinOffsets[k], quarter);
      p = FloatPoint(at.x + p.x, at.y + p.y);
      double best = std::numeric_limits<double>::max();
      for (const FloatPoint& e : it->second) best = std::min(best, std::fabs(e.x - p.x) + std::fabs(e.y - p.y));
      score += best;
      connected++;
    }
    return score;
  };
  // The parts are placed and routed until placeUntil; the rest of the budget is the final routing's.
  std::optional<std::chrono::steady_clock::time_point> placeUntil = job.timeoutAt;
  if (job.timeoutAt.has_value() && options.finalShare > 0) {
    auto budget = *job.timeoutAt - started;
    placeUntil = started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                               budget * (1.0 - std::min(0.9, options.finalShare)));
  }
  auto deadlinePassed = [&]() {
    return placeUntil.has_value() && std::chrono::steady_clock::now() >= *placeUntil;
  };

  // Places part g at a pose on board b: back on the board, its pins get their nets again.
  auto putDown = [&](RoutingBoard& b, const PartGeometry& g, const Candidate& c) {
    moveComponent(b, g.componentId, c.at, c.quarter);
    for (size_t k = 0; k < g.pinIds.size(); k++) {
      Item* pin = b.getItem(g.pinIds[k]);
      if (pin != nullptr && g.pinNets[k] != 0) pin->assignNetNumbers({g.pinNets[k]});
    }
  };
  auto settle = [&](const PartGeometry& g, const Candidate& c) {
    Box body = turnedBox(g, c.at, c.quarter);
    obstacles.push_back(Obstacle{body, g.front, g.through});
    for (size_t k = 0; k < g.pinIds.size() && !g.through; k++) {
      FloatPoint p = turn(g.pinOffsets[k], c.quarter);
      sidePins.push_back(SidePin{FloatPoint(c.at.x + p.x, c.at.y + p.y), g.front});
    }
    for (size_t k = 0; k < g.pinIds.size(); k++) {
      if (g.pinNets[k] == 0) continue;
      FloatPoint p = turn(g.pinOffsets[k], c.quarter);
      ends[g.pinNets[k]].push_back(FloatPoint(c.at.x + p.x, c.at.y + p.y));
      if (priority.count(g.pinNets[k]) > 0) {
        obstacles.push_back(Obstacle{reserveBox(FloatPoint(c.at.x + p.x, c.at.y + p.y)), true, true});
      }
    }
  };

  std::vector<bool> placed(parts.size(), false);
  int open = openConnections(*current, task.firstNewNet, current->rules->nets.maxNetNumber());
  RankedOpen openPriority(ranks, 0);
  int order = 0;

  // ---- the anchor: most signal pins, at its place, turned towards its fixed ends ----
  size_t anchor = 0;
  for (size_t i = 1; i < parts.size(); i++) {
    if (parts[i].signalPins > parts[anchor].signalPins) anchor = i;
  }
  for (size_t step0 = 0; step0 < parts.size(); step0++) {
    size_t i = anchor;
    if (step0 > 0) {
      // Next: the unplaced part with most pins on nets that already have a placed end.
      // A part with a priority net among those goes first, the earlier its net in priorityNets the sooner.
      int bestShared = -1;
      int bestUrgent = -1;
      i = parts.size();
      for (size_t k = 0; k < parts.size(); k++) {
        if (placed[k]) continue;
        int shared = 0;
        int urgent = 0;
        for (int net : parts[k].pinNets) {
          auto it = ends.find(net);
          if (net != 0 && it != ends.end() && !it->second.empty()) {
            shared++;
            auto rank = rankOf.find(net);
            if (rank != rankOf.end()) urgent = std::max(urgent, ranks - rank->second);
          }
        }
        if (urgent > bestUrgent || (urgent == bestUrgent && shared > bestShared) ||
            (urgent == bestUrgent && shared == bestShared && parts[k].signalPins > parts[i].signalPins)) {
          bestUrgent = urgent;
          bestShared = shared;
          i = k;
        }
      }
    }
    const PartGeometry& g = parts[i];
    // Candidates: the anchor only turns; the others take the free spots nearest their ends.
    std::vector<Candidate> candidates;
    FloatPoint target = g.origin;
    if (step0 == 0) {
      for (int q = 0; q < 4; q++) {
        int connected = 0;
        double score = pinScore(g, g.origin, q, connected);
        candidates.push_back(Candidate{g.origin, q, score + (q == 0 ? 0 : 1e-6)});
      }
      std::sort(candidates.begin(), candidates.end(),
                [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
      candidates.resize(1);
    } else {
      // Target: the mean of the placed ends of its nets, else its original place.
      double tx = 0, ty = 0;
      int n = 0;
      for (int net : g.pinNets) {
        auto it = ends.find(net);
        if (net == 0 || it == ends.end()) continue;
        for (const FloatPoint& e : it->second) tx += e.x, ty += e.y, n++;
      }
      if (n > 0) target = FloatPoint(tx / n, ty / n);
      std::vector<Candidate> all;
      for (double dy = -radius; dy <= radius; dy += step) {
        for (double dx = -radius; dx <= radius; dx += step) {
          FloatPoint at(target.x + dx, target.y + dy);
          for (int q = 0; q < 4; q++) {
            Box body = turnedBox(g, at, q);
            if (body.x0 < box.x0 || body.y0 < box.y0 || body.x1 > box.x1 || body.y1 > box.y1) continue;
            if (clashes(obstacles, body, g.front, g.through, spacing)) continue;
            if (!pinGapOk(g, at, q)) continue;
            int connected = 0;
            double score = pinScore(g, at, q, connected);
            if (connected == 0) score = std::fabs(at.x - g.origin.x) + std::fabs(at.y - g.origin.y);
            all.push_back(Candidate{at, q, score});
          }
        }
      }
      std::sort(all.begin(), all.end(), [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
      // Distinct candidates: another turn, or at least a body width apart.
      double apart = std::max(step, 0.5 * std::min(g.bx1 - g.bx0, g.by1 - g.by0));
      for (const Candidate& c : all) {
        bool near = false;
        for (const Candidate& o : candidates) {
          if (o.quarter == c.quarter && std::fabs(o.at.x - c.at.x) + std::fabs(o.at.y - c.at.y) < apart) near = true;
        }
        if (!near) candidates.push_back(c);
        if (static_cast<int>(candidates.size()) >= std::max(1, options.candidates)) break;
      }
      if (candidates.empty()) {
        // No free spot: its original pose (the routing judges it).
        candidates.push_back(Candidate{g.origin, 0, 0});
      }
    }

    ZonePlacedPart out;
    out.name = g.name;
    out.order = ++order;
    if (deadlinePassed() && options.stopOnTimeout) {
      // Out of time: the zone goes back to the caller with what is known so far.
      result.timedOut = true;
      for (size_t k = 0; k < parts.size(); k++) {
        if (!placed[k]) result.unplaced.push_back(parts[k].name);
      }
      break;
    }
    if (deadlinePassed()) {
      putDown(*current, g, candidates.front());
      settle(g, candidates.front());
      out.routed = false;
      out.turnedBy = 90 * candidates.front().quarter;
      placed[i] = true;
      result.parts.push_back(out);
      continue;
    }
    std::shared_ptr<RoutingBoard> best;
    int bestOpen = std::numeric_limits<int>::max();
    RankedOpen bestPriority;
    size_t bestIndex = 0;
    for (size_t c = 0; c < candidates.size(); c++) {
      std::shared_ptr<RoutingBoard> trial = candidates.size() == 1 ? current : current->deepCopy();
      putDown(*trial, g, candidates[c]);
      std::set<int> partNets;
      for (int net : g.pinNets) {
        if (net != 0) partNets.insert(net);
      }
      int trialOpen = options.focused
                          ? routeNets(job, trial, routerSettings, task.firstNewNet, partNets, placeUntil)
                          : routeOnce(job, trial, routerSettings, task.firstNewNet, placeUntil);
      result.routerRuns++;
      out.tries++;
      RankedOpen trialPriority = priorityOpen(*trial);
      if (best == nullptr || trialPriority < bestPriority || (trialPriority == bestPriority && trialOpen < bestOpen)) {
        bestPriority = trialPriority;
        bestOpen = trialOpen;
        best = trial;
        bestIndex = c;
      }
      if ((trialOpen <= open && noWorse(trialPriority, openPriority)) || deadlinePassed()) break;  // nothing new open
    }
    current = best;
    open = bestOpen;
    openPriority = bestPriority;
    out.targetDistanceMm = std::hypot(candidates[bestIndex].at.x - target.x, candidates[bestIndex].at.y - target.y) / upm;
    settle(g, candidates[bestIndex]);
    out.turnedBy = 90 * candidates[bestIndex].quarter;
    out.openAfter = open;
    placed[i] = true;
    if (step0 == 0) result.anchor = g.name;
    result.parts.push_back(out);
    debugview::DebugPublisher::publish(
        job.debug, *current,
        {"placement", 0, "placed " + g.name + " (" + std::to_string(result.parts.size()) + " of " +
                             std::to_string(parts.size()) + ")",
         true, std::nullopt,
         {{"placed", static_cast<double>(result.parts.size())},
          {"parts", static_cast<double>(parts.size())},
          {"open", static_cast<double>(open)},
          {"priorityOpen", static_cast<double>(total(openPriority))}}});
  }

  // ---- a last full routing of everything still open ----
  result.finalOpenBefore = open;
  bool timeLeft = !job.timeoutAt.has_value() || std::chrono::steady_clock::now() < *job.timeoutAt;
  if (open > 0 && timeLeft && !result.timedOut) {
    auto finalSettings = std::make_shared<settings::RouterSettings>(task.settings->clone());
    if (options.finalPasses > 0) finalSettings->autorouter->maxPasses = options.finalPasses;
    // On a copy: an interrupted rip-up can leave more open than before; then the copy goes.
    std::shared_ptr<RoutingBoard> trial = current->deepCopy();
    int finalOpen = routeOnce(job, trial, finalSettings, task.firstNewNet);
    result.routerRuns++;
    RankedOpen finalPriority = priorityOpen(*trial);
    if (finalPriority < openPriority || (finalPriority == openPriority && finalOpen < open)) {
      current = trial;
      open = finalOpen;
      openPriority = finalPriority;
      result.finalKept = true;
    }
  }

  // ---- result: the poses, and a self check of the pins ----
  task.board = current;
  debugview::DebugPublisher::publish(
      job.debug, *current,
      {"placement", 0, std::string("placement done") + (result.timedOut ? " (timed out)" : ""), true, std::nullopt,
       {{"placed", static_cast<double>(result.parts.size())},
        {"parts", static_cast<double>(parts.size())},
        {"open", static_cast<double>(open)},
        {"priorityOpen", static_cast<double>(total(openPriority))}}});
  current->finishAutoroute();
  result.unroutedAfter = openConnections(*current, task.firstNewNet, current->rules->nets.maxNetNumber());
  result.open = listOpen(task, *current);
  result.priorityOpen = total(priorityOpen(*current));
  countRouting(task, upm, result.traces, result.vias, result.traceLengthMm);
  for (ZonePlacedPart& out : result.parts) {
    Component* component = current->components.get(out.name);
    if (component == nullptr) continue;
    FloatPoint location = component->getLocation()->toFloat();
    out.x = location.x;
    out.y = location.y;
    out.rotation = component->getRotationInDegree();
    out.front = component->placedOnFront();
  }
  for (const PartGeometry& g : parts) {
    Component* component = current->components.get(g.componentId);
    FloatPoint location = component->getLocation()->toFloat();
    int quarter = 0;
    for (const ZonePlacedPart& out : result.parts) {
      if (out.name == g.name) quarter = out.turnedBy / 90;
    }
    for (size_t k = 0; k < g.pinIds.size(); k++) {
      auto* pin = dynamic_cast<Pin*>(current->getItem(g.pinIds[k]));
      if (pin == nullptr) continue;
      FloatPoint expected = turn(g.pinOffsets[k], quarter);
      FloatPoint actual = pin->getCenter()->toFloat();
      if (std::fabs(actual.x - location.x - expected.x) + std::fabs(actual.y - location.y - expected.y) > 2) {
        result.poseMismatches++;
      }
    }
  }
  if (result.timedOut) {
    // The zone was not finished: the job board keeps its parts where they were.
    result.ok = true;
    result.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return result;
  }
  // ---- back onto the whole board: the new poses and the routing (stub vias stay out) ----
  RoutingBoard& parent = *job.board;
  for (const PartGeometry& g : parts) {
    Component* placedComponent = current->components.get(g.componentId);
    Component* original = parent.components.get(g.componentId);
    if (placedComponent == nullptr || original == nullptr) continue;
    int quarter = 0;
    for (const ZonePlacedPart& out : result.parts) {
      if (out.name == g.name) quarter = out.turnedBy / 90;
    }
    moveComponent(parent, g.componentId, placedComponent->getLocation()->toFloat(), quarter);
  }
  std::vector<Item*> created;
  for (Item* item : current->getItems()) {
    if (item->getId() <= task.maxIdBefore || item->netCount() != 1) continue;
    if (item->getNetNumber(0) < task.firstNewNet) continue;
    if (task.stubIds.count(item->getId()) > 0) continue;
    if (dynamic_cast<Trace*>(item) == nullptr && dynamic_cast<Via*>(item) == nullptr) continue;
    created.push_back(item);
  }
  std::sort(created.begin(), created.end(), [](Item* a, Item* b) { return a->getId() < b->getId(); });
  for (Item* item : created) {
    int originalNet = task.originalNet[item->getNetNumber(0)];
    if (auto* trace = dynamic_cast<board::model::trace::PolylineTrace*>(item)) {
      parent.insertTraceWithoutCleaning(trace->polyline(), trace->getLayer(), trace->getHalfWidth(), {originalNet},
                                        trace->clearanceClassIndex(), FixedState::UNFIXED);
      result.mergedTraces++;
    } else if (auto* via = dynamic_cast<Via*>(item)) {
      parent.insertVia(via->getPadstack(), via->getCenter(), {originalNet}, via->clearanceClassIndex(),
                       FixedState::UNFIXED, via->attachAllowed);
      result.mergedVias++;
    }
  }
  result.ok = true;
  result.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  return result;
}

}  // namespace freerouting::autoroute::zoned
