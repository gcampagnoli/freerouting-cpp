#include "freerouting/autoroute/study/BoardStudy.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/drc/NetIncompletes.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <numbers>
#include <ostream>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace freerouting::autoroute::study {

namespace {

using geometry::planar::FloatPoint;
using board::model::items::Item;
using board::model::items::Pin;

struct Connection {
  int net = 0;
  const std::string* netName = nullptr;
  FloatPoint from;
  FloatPoint to;
  FloatPoint center;
  double radius = 0;
  double length = 0;
  Item* fromItem = nullptr;
  Item* toItem = nullptr;
  int foreignPinsInside = 0;
  int crossings = 0;
  int touches = 0;
  int contains = 0;  // circles inside this one
  int depth = 0;     // circles this one is inside of
  int intersects = 0;  // circles whose border crosses this one (neither contains the other)
  double conflictWeight = 0;  // sum of the logistic conflict weights with the other circles
};

struct PinPoint {
  FloatPoint center;
  Item* item;
};

struct Box {
  double x0, y0, x1, y1;
};

class UnionFind {
 public:
  explicit UnionFind(size_t n) : parent_(n) {
    for (size_t i = 0; i < n; i++) parent_[i] = static_cast<int>(i);
  }
  int find(int x) {
    while (parent_[static_cast<size_t>(x)] != x) {
      int& p = parent_[static_cast<size_t>(x)];
      p = parent_[static_cast<size_t>(p)];
      x = p;
    }
    return x;
  }
  // The smaller index becomes the root: the result does not depend on the order of the unions.
  void unite(int a, int b) {
    a = find(a);
    b = find(b);
    if (a == b) return;
    if (a < b) parent_[static_cast<size_t>(b)] = a;
    else parent_[static_cast<size_t>(a)] = b;
  }

 private:
  std::vector<int> parent_;
};

/// Uniform grid over the board bounds.
class Grid {
 public:
  Grid(const Box& bounds, double cellSize) : bounds_(bounds) {
    double width = std::max(bounds.x1 - bounds.x0, 1.0);
    double height = std::max(bounds.y1 - bounds.y0, 1.0);
    cell_ = std::max({cellSize, width / MAX_CELLS, height / MAX_CELLS, 1.0});
    nx_ = static_cast<int>(width / cell_) + 1;
    ny_ = static_cast<int>(height / cell_) + 1;
  }
  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int cellX(double x) const { return std::clamp(static_cast<int>((x - bounds_.x0) / cell_), 0, nx_ - 1); }
  int cellY(double y) const { return std::clamp(static_cast<int>((y - bounds_.y0) / cell_), 0, ny_ - 1); }
  size_t index(int x, int y) const { return static_cast<size_t>(y) * static_cast<size_t>(nx_) + static_cast<size_t>(x); }

 private:
  static constexpr double MAX_CELLS = 1024;
  Box bounds_;
  double cell_;
  int nx_;
  int ny_;
};

double cross(const FloatPoint& o, const FloatPoint& a, const FloatPoint& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

bool samePoint(const FloatPoint& a, const FloatPoint& b) { return a.x == b.x && a.y == b.y; }

/// True if the segments cross in a point inside both; a shared end point is not a crossing.
bool segmentsCross(const Connection& a, const Connection& b) {
  if (samePoint(a.from, b.from) || samePoint(a.from, b.to) || samePoint(a.to, b.from) || samePoint(a.to, b.to)) {
    return false;
  }
  double d1 = cross(a.from, a.to, b.from);
  double d2 = cross(a.from, a.to, b.to);
  double d3 = cross(b.from, b.to, a.from);
  double d4 = cross(b.from, b.to, a.to);
  return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

enum class CircleRelation { EXTERNAL, EXTERNAL_TANGENT, INTERSECTING, INTERNAL_TANGENT, INTERNAL, COINCIDENT };

struct CirclePair {
  CircleRelation relation;
  bool firstIsLarger;  // for the internal relations: the first circle contains the second
  bool exact;
};

/// Integer value of a coordinate, if it is one and small enough for the exact predicate.
bool exactCoordinate(double value, int64_t& result) {
  constexpr double LIMIT = static_cast<double>(int64_t{1} << 28);
  if (!(std::abs(value) < LIMIT) || value != std::floor(value)) return false;
  result = static_cast<int64_t>(value);
  return true;
}

/// Sign of D2 - (sqrt(a) + sign * sqrt(b))^2 for integers D2, a, b >= 0 and sign = +1 or -1,
/// computed without square roots. With coordinates below 2^28 every product fits in 128 bits.
int compareWithRootSum(__int128 D2, __int128 a, __int128 b, int sign) {
  // D2 - (a + b + sign * 2 sqrt(ab)) = t - sign * 2 sqrt(ab), with t = D2 - a - b.
  __int128 t = D2 - a - b;
  __int128 fourAB = 4 * a * b;
  if (sign > 0) {  // sign of t - 2 sqrt(ab)
    if (t < 0) return -1;
    __int128 s = t * t - fourAB;
    return s > 0 ? 1 : s < 0 ? -1 : 0;
  }
  // sign of t + 2 sqrt(ab)
  if (t > 0) return 1;
  __int128 s = fourAB - t * t;
  return s > 0 ? 1 : s < 0 ? -1 : 0;
}

/// Relation of the circles with the airlines as diameters. On the line through the centres each
/// circle spans [-r, +r] around its centre, so the order of the four points (A1 A2 B1 B2 external,
/// A1 B1 A2 B2 intersecting, A1 B1 B2 A2 internal) depends only on the centre distance d compared
/// with rA + rB and |rA - rB|. With integer end points the comparison is exact: doubled,
/// 2d = sqrt(D2), 2rA = sqrt(a), 2rB = sqrt(b) with integer D2, a, b, and the comparisons of square
/// root sums reduce to integer products (compareWithRootSum). Otherwise a relative tolerance.
CirclePair classifyCircles(const Connection& first, const Connection& second) {
  int64_t p[8];
  bool integral = exactCoordinate(first.from.x, p[0]) && exactCoordinate(first.from.y, p[1]) &&
                  exactCoordinate(first.to.x, p[2]) && exactCoordinate(first.to.y, p[3]) &&
                  exactCoordinate(second.from.x, p[4]) && exactCoordinate(second.from.y, p[5]) &&
                  exactCoordinate(second.to.x, p[6]) && exactCoordinate(second.to.y, p[7]);
  if (integral) {
    auto square = [](int64_t v) { return static_cast<__int128>(v) * v; };
    __int128 a = square(p[2] - p[0]) + square(p[3] - p[1]);
    __int128 b = square(p[6] - p[4]) + square(p[7] - p[5]);
    __int128 D2 = square((p[0] + p[2]) - (p[4] + p[6])) + square((p[1] + p[3]) - (p[5] + p[7]));
    bool firstIsLarger = a >= b;
    if (D2 == 0 && a == b) return {CircleRelation::COINCIDENT, firstIsLarger, true};
    int toSum = compareWithRootSum(D2, a, b, 1);
    if (toSum > 0) return {CircleRelation::EXTERNAL, firstIsLarger, true};
    if (toSum == 0) return {CircleRelation::EXTERNAL_TANGENT, firstIsLarger, true};
    int toDifference = compareWithRootSum(D2, a, b, -1);
    if (toDifference > 0) return {CircleRelation::INTERSECTING, firstIsLarger, true};
    if (toDifference == 0) return {CircleRelation::INTERNAL_TANGENT, firstIsLarger, true};
    return {CircleRelation::INTERNAL, firstIsLarger, true};
  }
  double d = first.center.distance(second.center);
  double sum = first.radius + second.radius;
  double difference = std::abs(first.radius - second.radius);
  double eps = 1e-9 * sum + 1e-6;
  bool firstIsLarger = first.radius >= second.radius;
  if (d > sum + eps) return {CircleRelation::EXTERNAL, firstIsLarger, false};
  if (d >= sum - eps) return {CircleRelation::EXTERNAL_TANGENT, firstIsLarger, false};
  if (d > difference + eps) return {CircleRelation::INTERSECTING, firstIsLarger, false};
  if (d <= eps && difference <= eps) return {CircleRelation::COINCIDENT, firstIsLarger, false};
  if (d >= difference - eps) return {CircleRelation::INTERNAL_TANGENT, firstIsLarger, false};
  return {CircleRelation::INTERNAL, firstIsLarger, false};
}

// ---- narrower regions than the circle ----

/// Lens of the circle based beta-skeleton for 0 < beta <= 1: the intersection of the two disks of
/// diameter L / beta whose borders pass through both end points. beta = 1 is the circle on the
/// airline; for beta -> 0 the lens thins to the segment. Half width in the middle:
/// L / (2 beta) (1 - sqrt(1 - beta^2)). As a convex polygon with 2 * arcSamples vertices, inscribed.
std::vector<FloatPoint> lensPolygon(const Connection& c, double beta, int arcSamples) {
  std::vector<FloatPoint> polygon;
  if (c.length <= 0) {
    polygon.push_back(c.from);
    return polygon;
  }
  double radius = c.length / (2 * beta);
  double offset = std::sqrt(std::max(0.0, radius * radius - c.radius * c.radius));
  double nx = -(c.to.y - c.from.y) / c.length;  // unit normal
  double ny = (c.to.x - c.from.x) / c.length;
  // The arc on the +n side belongs to the disk centred on the -n side, and the other way round.
  for (int side = 0; side < 2; side++) {
    double sign = side == 0 ? -1.0 : 1.0;
    FloatPoint centre(c.center.x + sign * offset * nx, c.center.y + sign * offset * ny);
    const FloatPoint& start = side == 0 ? c.from : c.to;
    const FloatPoint& end = side == 0 ? c.to : c.from;
    double a0 = std::atan2(start.y - centre.y, start.x - centre.x);
    double a1 = std::atan2(end.y - centre.y, end.x - centre.x);
    double delta = a1 - a0;  // the short way: the arc spans 2 asin(beta) <= pi
    while (delta > std::numbers::pi) delta -= 2 * std::numbers::pi;
    while (delta <= -std::numbers::pi) delta += 2 * std::numbers::pi;
    for (int k = 0; k < arcSamples; k++) {
      double a = a0 + delta * k / arcSamples;
      polygon.emplace_back(centre.x + radius * std::cos(a), centre.y + radius * std::sin(a));
    }
  }
  return polygon;
}

/// True if the convex polygons share interior points (separating axis test; touching is no overlap).
bool convexOverlap(const std::vector<FloatPoint>& a, const std::vector<FloatPoint>& b) {
  for (const std::vector<FloatPoint>* polygon : {&a, &b}) {
    size_t count = polygon->size();
    if (count < 2) continue;
    for (size_t i = 0; i < count; i++) {
      const FloatPoint& p = (*polygon)[i];
      const FloatPoint& q = (*polygon)[(i + 1) % count];
      double ax = -(q.y - p.y);
      double ay = q.x - p.x;
      if (ax == 0 && ay == 0) continue;
      double minA = INFINITY, maxA = -INFINITY, minB = INFINITY, maxB = -INFINITY;
      for (const FloatPoint& v : a) {
        double t = v.x * ax + v.y * ay;
        minA = std::min(minA, t);
        maxA = std::max(maxA, t);
      }
      for (const FloatPoint& v : b) {
        double t = v.x * ax + v.y * ay;
        minB = std::min(minB, t);
        maxB = std::max(maxB, t);
      }
      if (maxA <= minB || maxB <= minA) return false;
    }
  }
  return true;
}

double pointSegmentDistance(const FloatPoint& p, const FloatPoint& a, const FloatPoint& b) {
  double dx = b.x - a.x;
  double dy = b.y - a.y;
  double lengthSquare = dx * dx + dy * dy;
  double t = lengthSquare > 0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / lengthSquare, 0.0, 1.0) : 0.0;
  return p.distance(FloatPoint(a.x + t * dx, a.y + t * dy));
}

/// Distance between the airlines (0 if they cross or share an end point).
double segmentDistance(const Connection& a, const Connection& b) {
  if (segmentsCross(a, b)) return 0;
  return std::min({pointSegmentDistance(a.from, b.from, b.to), pointSegmentDistance(a.to, b.from, b.to),
                   pointSegmentDistance(b.from, a.from, a.to), pointSegmentDistance(b.to, a.from, a.to)});
}

/// The pairs i < j whose boxes overlap and that satisfy overlaps(i, j), sorted.
template <typename Overlaps>
std::vector<std::pair<int, int>> overlappingPairs(const std::vector<Box>& boxes, const Box& bounds, double cellSize,
                                                  Overlaps overlaps) {
  const Grid grid(bounds, cellSize);
  struct CellRange {
    int x0, y0, x1, y1;
  };
  std::vector<CellRange> ranges(boxes.size());
  std::vector<std::vector<int>> cells(static_cast<size_t>(grid.nx()) * static_cast<size_t>(grid.ny()));
  for (size_t i = 0; i < boxes.size(); i++) {
    const Box& b = boxes[i];
    CellRange r{grid.cellX(b.x0), grid.cellY(b.y0), grid.cellX(b.x1), grid.cellY(b.y1)};
    ranges[i] = r;
    for (int y = r.y0; y <= r.y1; y++) {
      for (int x = r.x0; x <= r.x1; x++) cells[grid.index(x, y)].push_back(static_cast<int>(i));
    }
  }
  std::vector<std::pair<int, int>> pairs;
  for (int y = 0; y < grid.ny(); y++) {
    for (int x = 0; x < grid.nx(); x++) {
      const std::vector<int>& list = cells[grid.index(x, y)];
      for (size_t a = 0; a < list.size(); a++) {
        for (size_t b = a + 1; b < list.size(); b++) {
          int i = list[a];
          int j = list[b];
          const CellRange& ri = ranges[static_cast<size_t>(i)];
          const CellRange& rj = ranges[static_cast<size_t>(j)];
          if (std::max(ri.x0, rj.x0) != x || std::max(ri.y0, rj.y0) != y) continue;  // each pair once
          const Box& bi = boxes[static_cast<size_t>(i)];
          const Box& bj = boxes[static_cast<size_t>(j)];
          if (bi.x1 <= bj.x0 || bj.x1 <= bi.x0 || bi.y1 <= bj.y0 || bj.y1 <= bi.y0) continue;
          if (overlaps(i, j)) pairs.emplace_back(i, j);
        }
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  return pairs;
}

double logistic(double s) { return 1.0 / (1.0 + std::exp(-s)); }

/// Logistic conflict weight of two circles: z1 = logistic((rA + rB - d) / sigma) is 0.5 at the
/// external tangency, towards 1 for a deep intersection and towards 0 apart; z2 =
/// logistic((|rA - rB| - d) / sigma) is 0.5 at the internal tangency and towards 1 for a circle well
/// inside the other. w = z1 (1 - z2): high for intersecting circles, low for separate or nested
/// ones, about 0.25 at the borders. A continuous measure, never exactly 0 or 1.
double conflictWeight(const Connection& first, const Connection& second, double sigma) {
  double d = first.center.distance(second.center);
  double z1 = logistic((first.radius + second.radius - d) / sigma);
  double z2 = logistic((std::abs(first.radius - second.radius) - d) / sigma);
  return z1 * (1 - z2);
}

const char* relationName(CircleRelation relation) {
  switch (relation) {
    case CircleRelation::EXTERNAL: return "external (near)";
    case CircleRelation::EXTERNAL_TANGENT: return "external tangent";
    case CircleRelation::INTERSECTING: return "intersecting";
    case CircleRelation::INTERNAL_TANGENT: return "internal tangent";
    case CircleRelation::INTERNAL: return "internal";
    case CircleRelation::COINCIDENT: return "coincident";
  }
  return "?";
}

struct Group {
  int id = 0;
  std::vector<int> members;
  double work = 0;
  int crossings = 0;
  int foreignPins = 0;
  int netCount = 0;
  Box box{0, 0, 0, 0};
  std::string kind;
  std::vector<std::pair<std::string, int>> topComponents;
};

std::string fmt(double value, int decimals) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.*f", decimals, value);
  return buffer;
}

std::string ratio(double whole, double part) { return part > 0 ? fmt(whole / part, 2) + "x" : "-"; }

/// Ranking: value -> number of circles with it, highest value first, several columns per line.
void writeRanking(std::ostream& out, const char* valueTitle, const std::map<int, int>& frequency, size_t total) {
  constexpr int COLUMNS = 4;
  char cell[64];
  out << " ";
  for (int c = 0; c < COLUMNS; c++) {
    std::snprintf(cell, sizeof cell, " %13s %7s %6s", valueTitle, "circles", "cum%");
    out << cell;
  }
  out << "\n";
  int column = 0;
  size_t cumulative = 0;
  out << " ";
  for (auto it = frequency.rbegin(); it != frequency.rend(); ++it) {
    cumulative += static_cast<size_t>(it->second);
    std::snprintf(cell, sizeof cell, " %13d %7d %6.1f", it->first, it->second,
                  100.0 * static_cast<double>(cumulative) / static_cast<double>(total));
    out << cell;
    if (++column == COLUMNS) {
      column = 0;
      out << "\n ";
    }
  }
  out << "\n";
}

std::string percent(double part, double whole) { return whole > 0 ? fmt(100.0 * part / whole, 1) + "%" : "-"; }

/// Groups from the pairs: connected components, ordered by work (largest first), then first member.
std::vector<Group> buildGroups(const std::vector<Connection>& connections,
                               const std::vector<std::pair<int, int>>& pairs,
                               const std::vector<bool>* excluded = nullptr) {
  UnionFind uf(connections.size());
  for (const auto& [a, b] : pairs) {
    if (excluded != nullptr && ((*excluded)[static_cast<size_t>(a)] || (*excluded)[static_cast<size_t>(b)])) continue;
    uf.unite(a, b);
  }
  std::map<int, Group> byRoot;
  for (size_t i = 0; i < connections.size(); i++) {
    if (excluded != nullptr && (*excluded)[i]) continue;
    Group& group = byRoot[uf.find(static_cast<int>(i))];
    group.members.push_back(static_cast<int>(i));
    group.work += connections[i].length;
  }
  std::vector<Group> groups;
  groups.reserve(byRoot.size());
  for (auto& [root, group] : byRoot) groups.push_back(std::move(group));
  std::stable_sort(groups.begin(), groups.end(), [](const Group& a, const Group& b) {
    if (a.work != b.work) return a.work > b.work;
    return a.members.front() < b.members.front();
  });
  for (size_t i = 0; i < groups.size(); i++) groups[i].id = static_cast<int>(i) + 1;
  return groups;
}

/// Makespan of the groups on the given number of workers, longest processing time first.
double lptMakespan(const std::vector<Group>& groups, int workers) {
  std::vector<double> load(static_cast<size_t>(workers), 0.0);
  for (const Group& group : groups) {  // already sorted by work, descending
    auto least = std::min_element(load.begin(), load.end());
    *least += group.work;
  }
  return *std::max_element(load.begin(), load.end());
}

}  // namespace

void writeBoardStudy(board::facade::BasicBoard& board, const BoardStudyOptions& options, std::ostream& out) {
  auto startTime = std::chrono::steady_clock::now();
  const double unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  auto mm = [unitsPerMm](double value) { return value / unitsPerMm; };

  // ---- connections: the airlines of every routed net ----
  std::vector<Connection> connections;
  int netsWithConnections = 0;
  int planeNets = 0;
  int planeConnections = 0;
  int ignoredNets = 0;
  rules::Nets& nets = board.rules->nets;
  for (int netNo = 1; netNo <= nets.maxNetNumber(); netNo++) {
    rules::Net* net = nets.get(netNo);
    if (net == nullptr) continue;
    std::vector<Item*> items = board.getConnectableItems(netNo);
    if (items.size() < 2) continue;
    drc::NetIncompletes incompletes(netNo, items, board);
    if (incompletes.count() == 0) continue;
    if (net->isIgnoredByAutorouter()) {
      ignoredNets++;
      continue;
    }
    if (net->containsPlane()) {
      planeNets++;
      planeConnections += incompletes.count();
      continue;
    }
    netsWithConnections++;
    for (const drc::AirLine& line : incompletes.getIncompletes()) {
      Connection c;
      c.net = netNo;
      c.netName = &net->name;
      c.from = line.fromCorner;
      c.to = line.toCorner;
      c.center = FloatPoint((c.from.x + c.to.x) / 2, (c.from.y + c.to.y) / 2);
      c.length = c.from.distance(c.to);
      c.radius = c.length / 2;
      c.fromItem = line.fromItem;
      c.toItem = line.toItem;
      connections.push_back(c);
    }
  }
  const size_t n = connections.size();

  out << "Board study\n===========\n";
  out << "Signal layers: " << board.layerStructure->signalLayerCount() << " of " << board.getLayerCount() << "\n";
  out << "Routed nets with open connections: " << netsWithConnections << ", connections: " << n << "\n";
  out << "Excluded: plane nets " << planeNets << " (" << planeConnections << " connections), ignored nets "
      << ignoredNets << "\n";
  if (n == 0) {
    out << "Nothing to route.\n";
    return;
  }

  // ---- grids ----
  Box bounds{connections[0].center.x, connections[0].center.y, connections[0].center.x, connections[0].center.y};
  std::vector<double> diameters;
  diameters.reserve(n);
  for (const Connection& c : connections) {
    bounds.x0 = std::min(bounds.x0, c.center.x - c.radius);
    bounds.y0 = std::min(bounds.y0, c.center.y - c.radius);
    bounds.x1 = std::max(bounds.x1, c.center.x + c.radius);
    bounds.y1 = std::max(bounds.y1, c.center.y + c.radius);
    diameters.push_back(c.length);
  }
  std::nth_element(diameters.begin(), diameters.begin() + static_cast<long>(n / 2), diameters.end());
  const Grid grid(bounds, diameters[n / 2]);

  // Scale of the logistic weight: one routing pitch (trace width plus clearance).
  double sigma = 2.0 * board.rules->getDefaultTraceHalfWidth(0) + board.rules->clearanceMatrix.getValue(1, 1, 0, false);
  if (!(sigma > 0)) sigma = std::max(1.0, 0.01 * diameters[n / 2]);
  // Pairs farther apart than rA + rB + WEIGHT_REACH sigma get a weight below 0.003: not examined.
  constexpr double WEIGHT_REACH = 6.0;
  const double reach = WEIGHT_REACH * sigma / 2;  // each circle's box grows by half of it

  // ---- foreign pins inside the circles ----
  {
    std::vector<std::vector<PinPoint>> pinCells(static_cast<size_t>(grid.nx()) * static_cast<size_t>(grid.ny()));
    for (Pin* pin : board.getPins()) {
      FloatPoint center = pin->getCenter()->toFloat();
      if (center.x < bounds.x0 || center.x > bounds.x1 || center.y < bounds.y0 || center.y > bounds.y1) continue;
      pinCells[grid.index(grid.cellX(center.x), grid.cellY(center.y))].push_back(PinPoint{center, pin});
    }
    for (Connection& c : connections) {
      double r2 = c.radius * c.radius * (1 - 1e-9);
      for (int y = grid.cellY(c.center.y - c.radius); y <= grid.cellY(c.center.y + c.radius); y++) {
        for (int x = grid.cellX(c.center.x - c.radius); x <= grid.cellX(c.center.x + c.radius); x++) {
          for (const PinPoint& p : pinCells[grid.index(x, y)]) {
            if (p.item == c.fromItem || p.item == c.toItem || p.item->containsNet(c.net)) continue;
            if (p.center.distanceSquare(c.center) < r2) c.foreignPinsInside++;
          }
        }
      }
    }
  }

  // ---- pairs: touching circles, nesting, crossing airlines ----
  std::vector<std::pair<int, int>> touchPairs;
  std::vector<std::pair<int, int>> crossPairs;
  struct {
    size_t intersecting = 0;
    size_t externalTangent = 0;
    size_t internalTangent = 0;
    size_t internal = 0;
    size_t coincident = 0;
    size_t exact = 0;        // pairs classified with the exact integer predicate
    size_t approximate = 0;  // pairs classified with the floating point tolerance
  } pairCounts;
  std::vector<std::pair<size_t, double>> weightByRelation(6, {0, 0.0});  // pairs, weight
  size_t nearMisses = 0;  // separate or tangent circles with a weight >= 0.1
  {
    struct CellRange {
      int x0, y0, x1, y1;
    };
    std::vector<CellRange> ranges(n);
    std::vector<std::vector<int>> cells(static_cast<size_t>(grid.nx()) * static_cast<size_t>(grid.ny()));
    for (size_t i = 0; i < n; i++) {
      const Connection& c = connections[i];
      double extent = c.radius + reach;
      CellRange r{grid.cellX(c.center.x - extent), grid.cellY(c.center.y - extent),
                  grid.cellX(c.center.x + extent), grid.cellY(c.center.y + extent)};
      ranges[i] = r;
      for (int y = r.y0; y <= r.y1; y++) {
        for (int x = r.x0; x <= r.x1; x++) cells[grid.index(x, y)].push_back(static_cast<int>(i));
      }
    }
    for (int y = 0; y < grid.ny(); y++) {
      for (int x = 0; x < grid.nx(); x++) {
        const std::vector<int>& list = cells[grid.index(x, y)];
        for (size_t a = 0; a < list.size(); a++) {
          for (size_t b = a + 1; b < list.size(); b++) {
            int i = list[a];
            int j = list[b];
            const CellRange& ri = ranges[static_cast<size_t>(i)];
            const CellRange& rj = ranges[static_cast<size_t>(j)];
            // Each pair once: in the first cell both cover.
            if (std::max(ri.x0, rj.x0) != x || std::max(ri.y0, rj.y0) != y) continue;
            Connection& ci = connections[static_cast<size_t>(i)];
            Connection& cj = connections[static_cast<size_t>(j)];
            CirclePair pair = classifyCircles(ci, cj);
            double w = conflictWeight(ci, cj, sigma);
            ci.conflictWeight += w;
            cj.conflictWeight += w;
            weightByRelation[static_cast<size_t>(pair.relation)].first++;
            weightByRelation[static_cast<size_t>(pair.relation)].second += w;
            if (w >= 0.1 && (pair.relation == CircleRelation::EXTERNAL ||
                             pair.relation == CircleRelation::EXTERNAL_TANGENT)) {
              nearMisses++;
            }
            if (pair.exact) pairCounts.exact++;
            else pairCounts.approximate++;
            if (pair.relation == CircleRelation::EXTERNAL) continue;
            if (pair.relation == CircleRelation::EXTERNAL_TANGENT) {  // 1 point: no conflict
              pairCounts.externalTangent++;
              continue;
            }
            touchPairs.emplace_back(i, j);
            ci.touches++;
            cj.touches++;
            if (pair.relation == CircleRelation::INTERSECTING) {  // 2 points: probable conflict
              pairCounts.intersecting++;
              ci.intersects++;
              cj.intersects++;
            } else {  // internal, internal tangent or coincident
              if (pair.relation == CircleRelation::COINCIDENT) pairCounts.coincident++;
              else if (pair.relation == CircleRelation::INTERNAL_TANGENT) pairCounts.internalTangent++;
              else pairCounts.internal++;
              if (pair.firstIsLarger) {
                ci.contains++;
                cj.depth++;
              } else {
                cj.contains++;
                ci.depth++;
              }
            }
            if (ci.net != cj.net && segmentsCross(ci, cj)) {
              crossPairs.emplace_back(i, j);
              ci.crossings++;
              cj.crossings++;
            }
          }
        }
      }
    }
    std::sort(touchPairs.begin(), touchPairs.end());
    std::sort(crossPairs.begin(), crossPairs.end());
  }

  double totalWork = 0;
  int freeCount = 0;
  int isolatedCount = 0;
  int maxDepth = 0;
  std::vector<int> depthHistogram(5, 0);
  for (const Connection& c : connections) {
    totalWork += c.length;
    if (c.foreignPinsInside == 0 && c.crossings == 0) freeCount++;
    if (c.touches == 0) isolatedCount++;
    maxDepth = std::max(maxDepth, c.depth);
    depthHistogram[static_cast<size_t>(std::min(c.depth, 4))]++;
  }

  out << "Total airline length: " << fmt(mm(totalWork), 1) << " mm (work proxy below: airline length)\n\n";

  out << "Connections\n-----------\n";
  out << "Free (no foreign pin in the circle, no crossing): " << freeCount << " (" << percent(freeCount, n) << ")\n";
  out << "Isolated (circle touches no other circle):        " << isolatedCount << " (" << percent(isolatedCount, n)
      << ")\n";
  out << "Crossing pairs (different nets): " << crossPairs.size() << ", touching circle pairs: " << touchPairs.size()
      << "\n";
  out << "Nesting depth (circles containing the connection): 0=" << depthHistogram[0] << " 1=" << depthHistogram[1]
      << " 2=" << depthHistogram[2] << " 3=" << depthHistogram[3] << " 4+=" << depthHistogram[4]
      << ", max " << maxDepth << "\n\n";

  {
    std::map<int, int> intersectFrequency;
    std::map<int, int> containFrequency;
    size_t intersectingPairs = 0;
    size_t containingPairs = 0;
    for (const Connection& c : connections) {
      intersectFrequency[c.intersects]++;
      containFrequency[c.contains]++;
      intersectingPairs += static_cast<size_t>(c.intersects);
      containingPairs += static_cast<size_t>(c.contains);
    }
    size_t allPairs = n * (n - 1) / 2;
    size_t internalAll = pairCounts.internal + pairCounts.internalTangent + pairCounts.coincident;
    size_t external = allPairs - pairCounts.intersecting - pairCounts.externalTangent - internalAll;
    out << "Circle pairs by common points (order of the points on the line through the centres)\n";
    out << "  2 points, intersecting (A1 B1 A2 B2), probable conflict: " << pairCounts.intersecting << "\n";
    out << "  1 point, external tangent, no conflict:                  " << pairCounts.externalTangent << "\n";
    out << "  1 point, internal tangent:                               " << pairCounts.internalTangent << "\n";
    out << "  0 points, internal (A1 B1 B2 A2):                        " << pairCounts.internal << "\n";
    out << "  coincident (same end points):                            " << pairCounts.coincident << "\n";
    out << "  0 points, external (A1 A2 B1 B2):                        " << external << "\n";
    out << "  all pairs:                                               " << allPairs << "\n";
    out << "  pairs examined (bounding boxes overlap): " << pairCounts.exact + pairCounts.approximate
        << ", exact integer predicate " << pairCounts.exact << ", floating point tolerance "
        << pairCounts.approximate << "\n\n";
    out << "Ranking of intersecting circles (2 points; a pair counts for both circles)\n";
    out << "  intersecting pairs: " << intersectingPairs / 2 << ", intersections counted per circle: "
        << intersectingPairs << "\n";
    writeRanking(out, "intersections", intersectFrequency, n);
    out << "\nRanking of circles containing other circles (internal, internal tangent, coincident)\n";
    out << "  containment pairs: " << containingPairs << ", circles containing at least one: "
        << n - static_cast<size_t>(containFrequency[0]) << ", circles inside at least one: "
        << n - static_cast<size_t>(depthHistogram[0]) << "\n";
    writeRanking(out, "contained", containFrequency, n);
    out << "\n";
  }

  // ---- logistic conflict weight ----
  {
    out << "Logistic conflict weight\n";
    out << "  w = z1 (1 - z2), z1 = 1/(1+e^-((rA+rB-d)/s)), z2 = 1/(1+e^-((|rA-rB|-d)/s)), s = trace width + "
           "clearance = "
        << fmt(mm(sigma), 3) << " mm\n";
    out << "  pairs examined within rA+rB+" << fmt(WEIGHT_REACH, 0) << "s, weight by relation:\n";
    double totalWeight = 0;
    for (const auto& entry : weightByRelation) totalWeight += entry.second;
    for (CircleRelation relation : {CircleRelation::INTERSECTING, CircleRelation::EXTERNAL_TANGENT,
                                    CircleRelation::EXTERNAL, CircleRelation::INTERNAL_TANGENT,
                                    CircleRelation::INTERNAL, CircleRelation::COINCIDENT}) {
      const auto& entry = weightByRelation[static_cast<size_t>(relation)];
      char line[160];
      std::snprintf(line, sizeof line, "    %-17s pairs %7zu  weight %10.1f (%5.1f%%)  mean %.3f\n",
                    relationName(relation), entry.first, entry.second,
                    totalWeight > 0 ? 100 * entry.second / totalWeight : 0.0,
                    entry.first > 0 ? entry.second / static_cast<double>(entry.first) : 0.0);
      out << line;
    }
    out << "  near misses (separate or tangent, w >= 0.1): " << nearMisses << "\n";

    std::vector<int> byWeight(n);
    std::vector<int> byCount(n);
    for (size_t i = 0; i < n; i++) byWeight[i] = byCount[i] = static_cast<int>(i);
    std::stable_sort(byWeight.begin(), byWeight.end(), [&](int a, int b) {
      return connections[static_cast<size_t>(a)].conflictWeight > connections[static_cast<size_t>(b)].conflictWeight;
    });
    std::stable_sort(byCount.begin(), byCount.end(), [&](int a, int b) {
      return connections[static_cast<size_t>(a)].intersects > connections[static_cast<size_t>(b)].intersects;
    });
    std::vector<int> countRank(n);
    for (size_t k = 0; k < n; k++) countRank[static_cast<size_t>(byCount[k])] = static_cast<int>(k) + 1;
    auto weightAt = [&](double q) {
      size_t k = std::min(n - 1, static_cast<size_t>(q * static_cast<double>(n - 1) + 0.5));
      return connections[static_cast<size_t>(byWeight[k])].conflictWeight;
    };
    out << "  weight per circle: max " << fmt(weightAt(0), 1) << ", 10% " << fmt(weightAt(0.1), 1) << ", median "
        << fmt(weightAt(0.5), 1) << ", 90% " << fmt(weightAt(0.9), 1) << ", min " << fmt(weightAt(1), 2) << "\n";
    size_t top = std::max<size_t>(1, n / 10);
    // Ties in the count: a circle is in the top by count if it has at least the count of the last one.
    int countThreshold = connections[static_cast<size_t>(byCount[top - 1])].intersects;
    size_t common = 0;
    for (size_t k = 0; k < top; k++) {
      if (connections[static_cast<size_t>(byWeight[k])].intersects >= countThreshold) common++;
    }
    out << "  top 10% by weight also in the top 10% by intersection count (ties included): " << common << " of "
        << top << "\n";
    out << "  ranking by weight (rank by count in brackets):\n";
    out << "     #  weight  inters  contains  length mm  (count rank)  net\n";
    for (size_t k = 0; k < std::min<size_t>(15, n); k++) {
      const Connection& c = connections[static_cast<size_t>(byWeight[k])];
      char line[200];
      std::snprintf(line, sizeof line, "  %4zu %7.1f %7d %9d %10.2f  (%4d)        ", k + 1, c.conflictWeight,
                    c.intersects, c.contains, mm(c.length), countRank[static_cast<size_t>(byWeight[k])]);
      out << line << *c.netName << "\n";
    }
    out << "\n";
  }

  // ---- groups ----
  auto sizeSummary = [&](const std::vector<Group>& groups, const char* title) {
    int buckets[6] = {0, 0, 0, 0, 0, 0};  // 1, 2-3, 4-15, 16-63, 64-255, 256+
    int large = 0;
    for (const Group& g : groups) {
      size_t s = g.members.size();
      int b = s == 1 ? 0 : s < 4 ? 1 : s < 16 ? 2 : s < 64 ? 3 : s < 256 ? 4 : 5;
      buckets[b]++;
      if (static_cast<int>(s) >= options.minGroupSize) large++;
    }
    out << title << ": " << groups.size() << " groups; sizes 1:" << buckets[0] << " 2-3:" << buckets[1]
        << " 4-15:" << buckets[2] << " 16-63:" << buckets[3] << " 64-255:" << buckets[4] << " 256+:" << buckets[5]
        << "\n";
    const Group& largest = groups.front();
    out << "  largest: " << largest.members.size() << " connections (" << percent(largest.members.size(), n)
        << "), work " << percent(largest.work, totalWork) << "; groups >= " << options.minGroupSize << ": " << large
        << "\n";
  };

  std::vector<Group> crossingGroups = buildGroups(connections, crossPairs);
  std::vector<Group> groups = buildGroups(connections, touchPairs);

  // Group details.
  std::vector<int> groupOf(n, 0);
  for (Group& g : groups) {
    std::set<int> netSet;
    std::map<std::string, int> componentCount;
    const Connection& first = connections[static_cast<size_t>(g.members.front())];
    g.box = Box{first.center.x - first.radius, first.center.y - first.radius, first.center.x + first.radius,
                first.center.y + first.radius};
    for (int m : g.members) {
      groupOf[static_cast<size_t>(m)] = g.id;
      const Connection& c = connections[static_cast<size_t>(m)];
      netSet.insert(c.net);
      g.foreignPins += c.foreignPinsInside;
      g.box.x0 = std::min(g.box.x0, c.center.x - c.radius);
      g.box.y0 = std::min(g.box.y0, c.center.y - c.radius);
      g.box.x1 = std::max(g.box.x1, c.center.x + c.radius);
      g.box.y1 = std::max(g.box.y1, c.center.y + c.radius);
      for (Item* item : {c.fromItem, c.toItem}) {
        int id = item->getComponentId();
        if (id >= 1 && id <= board.components.count()) componentCount[board.components.get(id)->name]++;
      }
    }
    g.netCount = static_cast<int>(netSet.size());
    std::vector<std::pair<std::string, int>> sorted(componentCount.begin(), componentCount.end());
    std::stable_sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    if (sorted.size() > 3) sorted.resize(3);
    g.topComponents = std::move(sorted);
  }
  for (const auto& [a, b] : crossPairs) groups[static_cast<size_t>(groupOf[static_cast<size_t>(a)] - 1)].crossings++;
  std::map<std::string, std::pair<int, double>> kinds;  // kind -> connections, work
  for (Group& g : groups) {
    int size = static_cast<int>(g.members.size());
    if (size >= options.minGroupSize) {
      g.kind = g.crossings >= options.denseCrossingsPerConnection * size ? "dense" : "island";
    } else if (size == 1 && connections[static_cast<size_t>(g.members.front())].foreignPinsInside == 0) {
      g.kind = "free";
    } else {
      g.kind = "local";
    }
    kinds[g.kind].first += size;
    kinds[g.kind].second += g.work;
  }

  out << "Groups\n------\n";
  sizeSummary(crossingGroups, "By crossing airlines");
  sizeSummary(groups, "By touching circles (spatially separate)");
  out << "Classes (touching circles): ";
  for (const char* kind : {"free", "local", "island", "dense"}) {
    auto it = kinds.find(kind);
    int count = it == kinds.end() ? 0 : it->second.first;
    double work = it == kinds.end() ? 0 : it->second.second;
    out << kind << " " << count << " conn / " << percent(work, totalWork) << " work; ";
  }
  out << "\n  free: single connection without conflicts; local: below the critical mass ("
      << options.minGroupSize << "), solved sequentially;\n"
      << "  island: separate group above the critical mass; dense: island with >= "
      << fmt(options.denseCrossingsPerConnection, 2) << " crossings per connection.\n\n";

  out << "Largest groups (touching circles)\n";
  out << "  id  class   conn  nets  cross  x/conn  fpins   size mm         work    components\n";
  int shown = 0;
  for (const Group& g : groups) {
    if (static_cast<int>(g.members.size()) < options.minGroupSize || shown >= 20) break;
    shown++;
    char line[256];
    std::string size = fmt(mm(g.box.x1 - g.box.x0), 1) + "x" + fmt(mm(g.box.y1 - g.box.y0), 1);
    std::snprintf(line, sizeof line, "  %-3d %-7s %5zu %5d %6d %7s %6d  %-14s %7s   ", g.id, g.kind.c_str(),
                  g.members.size(), g.netCount, g.crossings,
                  fmt(static_cast<double>(g.crossings) / static_cast<double>(g.members.size()), 2).c_str(),
                  g.foreignPins, size.c_str(), percent(g.work, totalWork).c_str());
    out << line;
    for (size_t k = 0; k < g.topComponents.size(); k++) {
      out << (k > 0 ? ", " : "") << g.topComponents[k].first << "(" << g.topComponents[k].second << ")";
    }
    out << "\n";
  }
  if (shown == 0) out << "  (none above the critical mass)\n";
  out << "\n";

  // ---- parallel potential ----
  out << "Parallel potential (touching circle groups, work proxy)\n";
  out << "  upper bound (unlimited threads): " << ratio(totalWork, groups.front().work) << "\n";
  out << "  scheduled, largest first:";
  for (int workers : {4, 16, 64, 128}) {
    out << "  " << workers << " thr " << ratio(totalWork, lptMakespan(groups, workers));
  }
  out << "\n";
  out << "  crossing airline groups (not spatially separate: need region locks or speculation):\n";
  out << "    upper bound " << ratio(totalWork, crossingGroups.front().work) << ";";
  for (int workers : {4, 16, 64, 128}) {
    out << "  " << workers << " thr " << ratio(totalWork, lptMakespan(crossingGroups, workers));
  }
  out << "\n";

  // Long connections glue zones together: does the largest group split without them?
  out << "  without the longest connections (routed apart, as backbones or at the end):\n";
  std::vector<int> byLength(n);
  for (size_t i = 0; i < n; i++) byLength[i] = static_cast<int>(i);
  std::stable_sort(byLength.begin(), byLength.end(), [&](int a, int b) {
    return connections[static_cast<size_t>(a)].length > connections[static_cast<size_t>(b)].length;
  });
  for (double fraction : {0.01, 0.02, 0.05, 0.10}) {
    size_t removed = static_cast<size_t>(std::ceil(fraction * static_cast<double>(n)));
    std::vector<bool> excluded(n, false);
    double removedWork = 0;
    for (size_t k = 0; k < removed && k < n; k++) {
      excluded[static_cast<size_t>(byLength[k])] = true;
      removedWork += connections[static_cast<size_t>(byLength[k])].length;
    }
    std::vector<Group> rest = buildGroups(connections, touchPairs, &excluded);
    if (rest.empty()) continue;
    double restWork = totalWork - removedWork;
    int large = 0;
    for (const Group& g : rest) {
      if (static_cast<int>(g.members.size()) >= options.minGroupSize) large++;
    }
    out << "    " << fmt(100 * fraction, 0) << "% (" << removed << " conn, " << percent(removedWork, totalWork)
        << " work): largest group " << percent(rest.front().work, restWork) << " of the rest, groups >= "
        << options.minGroupSize << ": " << large << ", bound " << ratio(restWork, rest.front().work) << "\n";
  }
  out << "\n";

  // ---- narrower regions and zones from the short connections ----
  auto compact = [&](const std::vector<Group>& gs, double work) {
    int large = 0;
    for (const Group& g : gs) {
      if (static_cast<int>(g.members.size()) >= options.minGroupSize) large++;
    }
    return std::to_string(gs.size()) + " groups, >= " + std::to_string(options.minGroupSize) + ": " +
           std::to_string(large) + ", largest " + std::to_string(gs.front().members.size()) + " conn / " +
           percent(gs.front().work, work) + " work, bound " + ratio(work, gs.front().work) + ", 128 thr " +
           ratio(work, lptMakespan(gs, 128));
  };
  auto listGroups = [&](const std::vector<Group>& gs, double work, int maxShown) {
    int shownGroups = 0;
    for (const Group& g : gs) {
      if (shownGroups >= maxShown) break;
      if (static_cast<int>(g.members.size()) < options.minGroupSize) continue;
      shownGroups++;
      std::map<std::string, int> componentCount;
      Box box{INFINITY, INFINITY, -INFINITY, -INFINITY};
      for (int m : g.members) {
        const Connection& c = connections[static_cast<size_t>(m)];
        box.x0 = std::min({box.x0, c.from.x, c.to.x});
        box.y0 = std::min({box.y0, c.from.y, c.to.y});
        box.x1 = std::max({box.x1, c.from.x, c.to.x});
        box.y1 = std::max({box.y1, c.from.y, c.to.y});
        for (Item* item : {c.fromItem, c.toItem}) {
          int id = item->getComponentId();
          if (id >= 1 && id <= board.components.count()) componentCount[board.components.get(id)->name]++;
        }
      }
      std::vector<std::pair<std::string, int>> sorted(componentCount.begin(), componentCount.end());
      std::stable_sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
      char line[160];
      std::snprintf(line, sizeof line, "      %5zu conn %7s work  pins in %6.1f x %-6.1f mm  ", g.members.size(),
                    percent(g.work, work).c_str(), mm(box.x1 - box.x0), mm(box.y1 - box.y0));
      out << line;
      for (size_t k = 0; k < std::min<size_t>(4, sorted.size()); k++) {
        out << (k > 0 ? ", " : "") << sorted[k].first << "(" << sorted[k].second << ")";
      }
      out << "\n";
    }
  };
  const double cellSize = diameters[n / 2];

  out << "Narrower regions than the circle (groups of overlapping regions, all connections)\n";
  out << "  circle, beta 1 (exact):        " << compact(groups, totalWork) << "\n";
  for (double beta : {1.0, 0.5, 0.25, 0.1}) {
    std::vector<std::vector<FloatPoint>> lenses(n);
    std::vector<Box> boxes(n);
    for (size_t i = 0; i < n; i++) {
      lenses[i] = lensPolygon(connections[i], beta, 16);
      Box b{INFINITY, INFINITY, -INFINITY, -INFINITY};
      for (const FloatPoint& p : lenses[i]) {
        b.x0 = std::min(b.x0, p.x);
        b.y0 = std::min(b.y0, p.y);
        b.x1 = std::max(b.x1, p.x);
        b.y1 = std::max(b.y1, p.y);
      }
      boxes[i] = b;
    }
    std::vector<std::pair<int, int>> pairs = overlappingPairs(boxes, bounds, cellSize, [&](int i, int j) {
      const Connection& ci = connections[static_cast<size_t>(i)];
      const Connection& cj = connections[static_cast<size_t>(j)];
      if (ci.center.distance(cj.center) >= ci.radius + cj.radius) return false;  // lenses lie in the circles
      if (segmentsCross(ci, cj)) return true;  // lenses contain the airlines
      return convexOverlap(lenses[static_cast<size_t>(i)], lenses[static_cast<size_t>(j)]);
    });
    double halfWidth = (1 - std::sqrt(1 - beta * beta)) / (2 * beta);
    std::vector<Group> gs = buildGroups(connections, pairs);
    char label[96];
    std::snprintf(label, sizeof label, "  lens beta %.2f (half width %.3f L): ", beta, halfWidth);
    out << label << compact(gs, totalWork) << "\n";
    listGroups(gs, totalWork, 8);
  }
  for (int pitches : {1, 4}) {
    double halfWidth = pitches * sigma / 2;
    std::vector<Box> boxes(n);
    for (size_t i = 0; i < n; i++) {
      const Connection& c = connections[i];
      boxes[i] = Box{std::min(c.from.x, c.to.x) - halfWidth, std::min(c.from.y, c.to.y) - halfWidth,
                     std::max(c.from.x, c.to.x) + halfWidth, std::max(c.from.y, c.to.y) + halfWidth};
    }
    std::vector<std::pair<int, int>> pairs = overlappingPairs(boxes, bounds, cellSize, [&](int i, int j) {
      return segmentDistance(connections[static_cast<size_t>(i)], connections[static_cast<size_t>(j)]) <
             2 * halfWidth;
    });
    std::vector<Group> gs = buildGroups(connections, pairs);
    out << "  corridor " << pitches << " pitch (" << fmt(mm(pitches * sigma), 2) << " mm wide): " << compact(gs, totalWork)
        << "\n";
    listGroups(gs, totalWork, 8);
  }
  out << "  crossing airlines (beta -> 0):  " << compact(crossingGroups, totalWork) << "\n\n";

  out << "Zones from the short connections (touching circles of the connections up to a length)\n";
  for (double limitMm : {5.0, 10.0, 20.0, 40.0}) {
    std::vector<bool> excluded(n, false);
    size_t kept = 0;
    double keptWork = 0;
    for (size_t i = 0; i < n; i++) {
      excluded[i] = mm(connections[i].length) > limitMm;
      if (!excluded[i]) {
        kept++;
        keptWork += connections[i].length;
      }
    }
    out << "  <= " << fmt(limitMm, 0) << " mm: " << kept << " conn (" << percent(kept, n) << "), "
        << percent(keptWork, totalWork) << " of the work";
    if (kept == 0) {
      out << "\n";
      continue;
    }
    std::vector<Group> gs = buildGroups(connections, touchPairs, &excluded);
    out << "; " << compact(gs, keptWork) << "\n";
    listGroups(gs, keptWork, 8);
  }
  out << "\n";

  // ---- zones from the density of the connections ----
  // Every connection adds a normalized Gaussian (volume 1) centred on its circle, with the circle
  // radius as standard deviation: peak 1 / (2 pi r^2). Short connections make high narrow peaks,
  // long ones (backbones) spread thin over the board. The zones are the hills of the sum, separated
  // by persistence (ToMATo): processing the cells from the highest density down, two hills stay
  // separate zones only if the lower peak exceeds the saddle between them by the threshold.
  {
    Box area{INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (const Connection& c : connections) {
      area.x0 = std::min({area.x0, c.from.x, c.to.x});
      area.y0 = std::min({area.y0, c.from.y, c.to.y});
      area.x1 = std::max({area.x1, c.from.x, c.to.x});
      area.y1 = std::max({area.y1, c.from.y, c.to.y});
    }
    double margin = 2 * unitsPerMm;
    area = Box{area.x0 - margin, area.y0 - margin, area.x1 + margin, area.y1 + margin};
    const double cell = std::max({sigma, (area.x1 - area.x0) / 512, (area.y1 - area.y0) / 512});
    const int nx = static_cast<int>((area.x1 - area.x0) / cell) + 1;
    const int ny = static_cast<int>((area.y1 - area.y0) / cell) + 1;
    std::vector<double> density(static_cast<size_t>(nx) * static_cast<size_t>(ny), 0.0);
    std::vector<double> gx;
    std::vector<double> gy;
    for (const Connection& c : connections) {
      double s = std::max(c.radius, sigma);  // at least one routing pitch
      double amplitude = 1.0 / (2 * std::numbers::pi * s * s);
      int x0 = std::max(0, static_cast<int>((c.center.x - 3 * s - area.x0) / cell));
      int x1 = std::min(nx - 1, static_cast<int>((c.center.x + 3 * s - area.x0) / cell));
      int y0 = std::max(0, static_cast<int>((c.center.y - 3 * s - area.y0) / cell));
      int y1 = std::min(ny - 1, static_cast<int>((c.center.y + 3 * s - area.y0) / cell));
      if (x0 > x1 || y0 > y1) continue;
      // Separable: exp(-(dx^2 + dy^2) / 2s^2) = exp(-dx^2 / 2s^2) exp(-dy^2 / 2s^2).
      gx.assign(static_cast<size_t>(x1 - x0 + 1), 0.0);
      gy.assign(static_cast<size_t>(y1 - y0 + 1), 0.0);
      for (int x = x0; x <= x1; x++) {
        double dx = area.x0 + (x + 0.5) * cell - c.center.x;
        gx[static_cast<size_t>(x - x0)] = std::exp(-dx * dx / (2 * s * s));
      }
      for (int y = y0; y <= y1; y++) {
        double dy = area.y0 + (y + 0.5) * cell - c.center.y;
        gy[static_cast<size_t>(y - y0)] = amplitude * std::exp(-dy * dy / (2 * s * s));
      }
      for (int y = y0; y <= y1; y++) {
        double fy = gy[static_cast<size_t>(y - y0)];
        double* row = &density[static_cast<size_t>(y) * static_cast<size_t>(nx)];
        for (int x = x0; x <= x1; x++) row[x] += fy * gx[static_cast<size_t>(x - x0)];
      }
    }
    // Cells from the highest density down; ties by index (deterministic).
    std::vector<int> order;
    order.reserve(density.size());
    double maxDensity = 0;
    for (size_t k = 0; k < density.size(); k++) {
      if (density[k] > 0) order.push_back(static_cast<int>(k));
      maxDensity = std::max(maxDensity, density[k]);
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) {
      double da = density[static_cast<size_t>(a)];
      double db = density[static_cast<size_t>(b)];
      return da != db ? da > db : a < b;
    });
    out << "Zones from the density of the connections (sum of Gaussians, sigma = circle radius)\n";
    out << "  grid " << nx << " x " << ny << " cells of " << fmt(mm(cell), 2) << " mm, peak density "
        << fmt(maxDensity * unitsPerMm * unitsPerMm, 2) << " connections/mm^2\n";
    for (double persistence : {0.02, 0.05, 0.10, 0.20}) {
      const double threshold = persistence * maxDensity;
      std::vector<int> parent(density.size(), -1);  // -1: not processed yet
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
        // Roots of the processed neighbours; the highest peak (the root is the peak cell) wins.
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
          parent[static_cast<size_t>(cellIndex)] = cellIndex;  // a new peak
          continue;
        }
        auto higher = [&](int a, int b) {  // the peak order of the sort
          double da = density[static_cast<size_t>(a)];
          double db = density[static_cast<size_t>(b)];
          return da != db ? da > db : a < b;
        };
        int best = roots[0];
        for (int r = 1; r < rootCount; r++) {
          if (higher(roots[r], best)) best = roots[r];
        }
        parent[static_cast<size_t>(cellIndex)] = best;
        for (int r = 0; r < rootCount; r++) {
          // This cell is the saddle: merge the lower hill if it does not rise enough above it.
          if (roots[r] != best && density[static_cast<size_t>(roots[r])] - level < threshold) {
            parent[static_cast<size_t>(roots[r])] = best;
          }
        }
      }
      // A connection is local to a zone if both its pins lie in the zone; otherwise it is a backbone
      // between zones, routed sequentially. The zones run in parallel: by Amdahl the time is the
      // backbone work plus the largest share a worker gets of the zones.
      auto zoneOf = [&](const FloatPoint& p) {
        int x = std::clamp(static_cast<int>((p.x - area.x0) / cell), 0, nx - 1);
        int y = std::clamp(static_cast<int>((p.y - area.y0) / cell), 0, ny - 1);
        int k = y * nx + x;
        return parent[static_cast<size_t>(k)] < 0 ? -1 : find(k);
      };
      std::map<int, Group> zoneByRoot;
      size_t backboneCount = 0;
      double backboneWork = 0;
      for (size_t i = 0; i < n; i++) {
        const Connection& c = connections[i];
        int fromZone = zoneOf(c.from);
        if (fromZone < 0 || fromZone != zoneOf(c.to)) {
          backboneCount++;
          backboneWork += c.length;
          continue;
        }
        Group& zone = zoneByRoot[fromZone];
        zone.members.push_back(static_cast<int>(i));
        zone.work += c.length;
      }
      std::vector<Group> zones;
      for (auto& [root, zone] : zoneByRoot) zones.push_back(std::move(zone));
      std::stable_sort(zones.begin(), zones.end(), [](const Group& a, const Group& b) {
        if (a.work != b.work) return a.work > b.work;
        return a.members.front() < b.members.front();
      });
      double localWork = totalWork - backboneWork;
      int large = 0;
      for (const Group& z : zones) {
        if (static_cast<int>(z.members.size()) >= options.minGroupSize) large++;
      }
      out << "  persistence " << fmt(100 * persistence, 0) << "% of the peak: " << zones.size() << " zones, >= "
          << options.minGroupSize << ": " << large << "\n";
      out << "    local:    " << n - backboneCount << " conn, " << percent(localWork, totalWork) << " of the work";
      if (!zones.empty()) {
        out << ", largest zone " << zones.front().members.size() << " conn / " << percent(zones.front().work, totalWork)
            << " of the work";
      }
      out << "\n    backbone: " << backboneCount << " conn, " << percent(backboneWork, totalWork)
          << " of the work (sequential)\n";
      out << "    speedup (Amdahl, work proxy): unlimited "
          << ratio(totalWork, backboneWork + (zones.empty() ? 0.0 : zones.front().work));
      for (int workers : {4, 16, 64, 128}) {
        out << ", " << workers << " thr "
            << ratio(totalWork, backboneWork + (zones.empty() ? 0.0 : lptMakespan(zones, workers)));
      }
      out << "\n";
      listGroups(zones, totalWork, 12);
    }
    out << "\n";
  }

  // ---- hubs: connections that touch the most circles ----
  std::vector<int> hubs(n);
  for (size_t i = 0; i < n; i++) hubs[i] = static_cast<int>(i);
  std::stable_sort(hubs.begin(), hubs.end(), [&](int a, int b) {
    return connections[static_cast<size_t>(a)].touches > connections[static_cast<size_t>(b)].touches;
  });
  out << "Hub connections (most touching circles)\n";
  for (size_t k = 0; k < std::min<size_t>(10, n); k++) {
    const Connection& c = connections[static_cast<size_t>(hubs[k])];
    out << "  " << *c.netName << ": length " << fmt(mm(c.length), 2) << " mm, touches " << c.touches
        << ", crossings " << c.crossings << ", contains " << c.contains << ", foreign pins " << c.foreignPinsInside
        << ", group " << groupOf[static_cast<size_t>(hubs[k])] << "\n";
  }
  out << "\n";

  // ---- plan ----
  double sequentialWork = 0;
  int sequentialCount = 0;
  int tasks = 0;
  double largestTask = 0;
  for (const Group& g : groups) {
    if (static_cast<int>(g.members.size()) >= options.minGroupSize) {
      tasks++;
      largestTask = std::max(largestTask, g.work);
    } else {
      sequentialWork += g.work;
      sequentialCount += static_cast<int>(g.members.size());
    }
  }
  out << "Plan (what a planned router would do)\n";
  out << "  1. sequential: " << sequentialCount << " connections in free/local groups ("
      << percent(sequentialWork, totalWork) << " work), inner circles first, then by conflicts\n";
  out << "  2. parallel: " << tasks << " group tasks, largest first; largest task "
      << percent(largestTask, totalWork) << " of the work\n";
  out << "  3. sequential repair: routes that left their group region, in fixed order\n";
  double share = totalWork > 0 ? largestTask / totalWork : 0;
  out << "  verdict: ";
  if (tasks <= 1 && share > 0.5) {
    out << "one dominant group; group parallelism cannot help, split it by sector/layer or speculate\n";
  } else if (share > 0.5) {
    out << "dominant group (" << percent(largestTask, totalWork)
        << " of the work); parallel gain limited by it\n";
  } else if (tasks >= 2) {
    out << "several separate groups; group parallelism is promising\n";
  } else {
    out << "little work above the critical mass; sequential routing is enough\n";
  }

  double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
  out << "\nStudy time: " << fmt(seconds * 1000, 1) << " ms\n";
}

}  // namespace freerouting::autoroute::study
