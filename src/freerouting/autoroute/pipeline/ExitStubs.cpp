#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/pipeline/ExitStubs.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/drc/NetIncompletes.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <cfloat>
#include <climits>
#include <cmath>
#include <limits>
#include <memory>
#include <regex>
#include <tuple>

namespace freerouting::autoroute::pipeline {

using board::facade::BasicBoard;
using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::Trace;
using board::model::structure::FixedState;
using board::model::structure::Unit;
using board::model::trace::PolylineTrace;
using geometry::planar::IntBox;
using geometry::planar::IntPoint;
using geometry::planar::Polyline;
using geometry::planar::TileShape;
using rules::ClearanceMatrix;

namespace {

constexpr double POSITIVE_INFINITY = std::numeric_limits<double>::infinity();

int signum(int v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

ExitStubs::IntPointPtr point(int x, int y) { return std::make_shared<IntPoint>(x, y); }

geometry::planar::PolylinePtr polylineOf(const std::vector<ExitStubs::PointPtr>& corners) {
  return std::make_shared<Polyline>(corners);
}

const std::regex& kicadPadSize() {
  static const std::regex re("Pad_([0-9]+(?:\\.[0-9]+)?)x([0-9]+(?:\\.[0-9]+)?)_");
  return re;
}

const std::regex& toleranceCopy() {
  static const std::regex re("^(.*)#tolerance[0-9]+$");
  return re;
}

bool boxContains(const IntBox& box, const IntPoint& p) {
  return static_cast<const TileShape&>(box).contains(static_cast<const geometry::planar::Point&>(p));
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Stub

std::vector<ExitStubs::PointPtr> ExitStubs::Stub::corners(const IntPointPtr& centre) const {
  if (bend) return {centre, bend, end};
  return {centre, end};
}

std::optional<ExitStubs::Stub> ExitStubs::Stub::mirrored() const {
  if (!mirror) return std::nullopt;
  return Stub{pin, mirror->end, halfWidth, inward, slack, mirror->bend, std::nullopt};
}

// ---------------------------------------------------------------------------------------------
// apply

std::optional<std::string> ExitStubs::apply(const settings::RouterSettings& settings, RoutingBoard& board,
                                            std::vector<int>& itemIds) {
  if (!settings.autorouter || settings.autorouter->exitStubs != std::optional<bool>(true)) {
    return std::nullopt;
  }
  std::set<int> before;
  for (Item* item : board.getItems()) before.insert(item->getId());
  std::vector<Stub> stubs = plan(board, &settings);
  int allowance = copperAllowance(board, &settings);
  int placed = 0;
  int inward = 0;
  int fanned = 0;
  std::set<int> pins;
  std::map<std::string, int> parts;
  struct StubPlacement {
    Stub stub;
    std::vector<std::shared_ptr<Item>> traces;  // kept alive like the Java references
  };
  std::vector<StubPlacement> inserted;
  for (const Stub& planned : stubs) {
    Stub stub = planned;
    int net = stub.pin->getNetNumber(0);
    int layer = stub.pin->firstLayer();
    int traceClassNo = board.rules->nets.get(net)->getNetClass()->getTraceClearanceClass();
    IntPointPtr c = centre(*stub.pin);
    if (pathSlack(board, stub.corners(c), layer, stub.halfWidth, net, traceClassNo, allowance) < 0) {
      std::optional<Stub> mirroredStub = stub.mirrored();
      if (!mirroredStub || pathSlack(board, mirroredStub->corners(c), layer, mirroredStub->halfWidth, net,
                                     traceClassNo, allowance) < 0) {
        continue;
      }
      stub = *mirroredStub;
    }
    std::set<int> beforeStub;
    for (Item* item : board.getItems()) beforeStub.insert(item->getId());
    board.insertTrace(polylineOf(stub.corners(c)), layer, stub.halfWidth, {net}, traceClassNo, PLACED_STATE);
    StubPlacement placement{stub, {}};
    for (Item* item : board.getItems()) {
      if (dynamic_cast<Trace*>(item) != nullptr && !beforeStub.count(item->getId())) {
        placement.traces.push_back(item->shared_from_this());
      }
    }
    inserted.push_back(std::move(placement));
  }
  int unreachable = 0;
  for (bool removed = true; removed;) {
    removed = false;
    std::vector<StubPlacement> snapshot = inserted;
    for (const StubPlacement& entry : snapshot) {
      if (entry.stub.inward || endReachable(board, entry.stub)) continue;
      for (const auto& trace : entry.traces) {
        if (trace->isOnTheBoard()) {
          trace->setFixedState(FixedState::UNFIXED);
          board.removeItem(*trace);
        }
      }
      // Java List.remove(Object): the first placement equal to entry (records compare by value;
      // the trace lists make placements distinct).
      auto it = std::find_if(inserted.begin(), inserted.end(),
                             [&](const StubPlacement& p) {
                               return p.traces == entry.traces && p.stub.pin == entry.stub.pin &&
                                      p.stub.inward == entry.stub.inward && p.stub.end->equals(*entry.stub.end);
                             });
      if (it != inserted.end()) inserted.erase(it);
      unreachable++;
      removed = true;
    }
  }
  for (const StubPlacement& entry : inserted) {
    placed++;
    pins.insert(entry.stub.pin->getId());
    if (entry.stub.inward) inward++;
    if (entry.stub.bend) fanned++;
    auto* component = board.components.get(entry.stub.pin->getComponentId());
    std::string part = component != nullptr ? component->name : std::to_string(entry.stub.pin->getComponentId());
    parts[part] += 1;
  }
  std::vector<int> newIds;
  for (Item* item : board.getItems()) {
    if (dynamic_cast<Trace*>(item) != nullptr && item->getFixedState() == PLACED_STATE && !before.count(item->getId())) {
      newIds.push_back(item->getId());
    }
  }
  std::sort(newIds.begin(), newIds.end());
  itemIds.insert(itemIds.end(), newIds.begin(), newIds.end());
  if (placed == 0) {
    if (unreachable > 0) {
      return "Exit stubs: none placed; the ends of all " + std::to_string(unreachable) +
             " planned were out of the router's reach.";
    }
    return std::nullopt;
  }
  std::string sb = "Exit stubs: " + std::to_string(pins.size()) +
                   " fine-pitch pins whose way out meets the clearances exactly get " + std::to_string(placed) +
                   " stubs (" + std::to_string(inward) + " inward to a pad of their net, " + std::to_string(fanned) +
                   " bent in a fan; ";
  int partIdx = 0;
  for (const auto& [name, count] : parts) {
    if (partIdx > 0) sb += ", ";
    if (partIdx == 6) {
      sb += "...";
      break;
    }
    sb += name + " " + std::to_string(count);
    partIdx++;
  }
  if (unreachable > 0) {
    sb += "; " + std::to_string(unreachable) + " left out, their ends out of the router's reach";
  }
  sb += "), router.autorouter.exit_stubs=true.";
  return sb;
}

bool ExitStubs::endReachable(RoutingBoard& board, const Stub& stub) {
  int net = stub.pin->getNetNumber(0);
  int layer = stub.pin->firstLayer();
  int traceClassNo = board.rules->nets.get(net)->getNetClass()->getTraceClearanceClass();
  IntPointPtr from = stub.bend ? stub.bend : centre(*stub.pin);
  int dx = signum(stub.end->x - from->x);
  int dy = signum(stub.end->y - from->y);
  int length = endProbeLength(board, stub.end, layer, stub.halfWidth, net, traceClassNo);
  const int dirs[3][2] = {{dx, dy}, {signum(dx - dy), signum(dx + dy)}, {signum(dx + dy), signum(dy - dx)}};
  for (const auto& d : dirs) {
    auto path = polylineOf({stub.end, point(stub.end->x + d[0] * length, stub.end->y + d[1] * length)});
    if (board.checkPolylineTrace(path, layer, stub.halfWidth, {net}, traceClassNo)) return true;
  }
  return false;
}

int ExitStubs::endProbeLength(BasicBoard& board, const IntPointPtr& end, int layer, int half, int net,
                              int traceClassNo) {
  const ClearanceMatrix& matrix = board.rules->clearanceMatrix;
  int margin = ClearanceMatrix::clearance_safety_margin;
  int length = half + matrix.getValue(traceClassNo, traceClassNo, layer, false) + margin;
  int widestValue = half + matrix.maxValue(traceClassNo, layer) + margin;
  if (widestValue <= length) return length;
  int reach = length;
  int search = widestValue + reach;
  IntBox area(end->x - search, end->y - search, end->x + search, end->y + search);
  FloatPoint at = end->toFloat();
  for (auto* entry : board.overlappingObjects(area, layer)) {
    auto* item = fastCast<Item>(entry);
    if (item == nullptr || !item->isTraceObstacle(net)) continue;
    int needed = half + matrix.getValue(item->clearanceClassIndex(), traceClassNo, layer, false) + margin;
    if (needed <= length) continue;
    for (int i = 0; i < item->tileShapeCount(); i++) {
      if (item->shapeLayer(i) != layer || !item->isTraceObstacle(net, i)) continue;
      auto shape = item->getTileShape(i);
      if (shape && !shape->isEmpty() && segmentDistance(at, at, *shape) <= needed + reach) {
        length = needed;
        break;
      }
    }
  }
  return length;
}

// ---------------------------------------------------------------------------------------------
// plan

std::vector<ExitStubs::Stub> ExitStubs::plan(BasicBoard& board, const settings::RouterSettings* settings) {
  std::map<int, int> pinsOfNet;
  for (Pin* pin : board.getPins()) {
    for (int i = 0; i < pin->netCount(); i++) pinsOfNet[pin->getNetNumber(i)] += 1;
  }
  int allowance = copperAllowance(board, settings);
  std::vector<Stub> result;
  for (int id = 1; id <= board.components.count(); id++) {
    std::vector<Pin*> pins = board.getComponentPins(id);
    if (static_cast<int>(pins.size()) < MIN_PINS) continue;
    double sumX = 0.0;
    double sumY = 0.0;
    for (Pin* p : pins) {
      IntPointPtr c = centre(*p);
      sumX += c->x;
      sumY += c->y;
    }
    double cx = pins.empty() ? 0.0 : sumX / static_cast<double>(pins.size());
    double cy = pins.empty() ? 0.0 : sumY / static_cast<double>(pins.size());
    std::vector<Stub> part;
    std::vector<Pin*> sortedPins = pins;
    std::stable_sort(sortedPins.begin(), sortedPins.end(), [](Pin* a, Pin* b) { return a->getId() < b->getId(); });
    for (Pin* pin : sortedPins) {
      std::vector<Stub> found = candidates(board, settings, *pin, pins, pinsOfNet, cx, cy, allowance);
      part.insert(part.end(), found.begin(), found.end());
    }
    std::vector<Stub> fanned = fans(board, part, allowance);
    result.insert(result.end(), fanned.begin(), fanned.end());
  }
  return result;
}

std::vector<ExitStubs::Stub> ExitStubs::fans(BasicBoard& board, const std::vector<Stub>& stubs, int allowance) {
  const ClearanceMatrix& matrix = board.rules->clearanceMatrix;
  int margin = ClearanceMatrix::clearance_safety_margin;
  struct RowKey {
    int dx;
    int dy;
    int line;
    bool operator<(const RowKey& o) const {
      return std::tie(dx, dy, line) < std::tie(o.dx, o.dy, o.line);
    }
  };
  std::map<RowKey, std::vector<RowEntry>> rows;
  std::vector<RowKey> keyInsertionOrder;
  std::set<int> inwardPins;
  for (const Stub& s : stubs) {
    if (s.inward) inwardPins.insert(s.pin->getId());
  }
  std::vector<Stub> result;
  std::vector<Stub> diagonalStubs;
  for (const Stub& stub : stubs) {
    if (stub.inward || stub.bend) {
      result.push_back(stub);
      continue;
    }
    IntPointPtr c = centre(*stub.pin);
    int dx = signum(stub.end->x - c->x);
    int dy = signum(stub.end->y - c->y);
    if (dx != 0 && dy != 0) {
      diagonalStubs.push_back(stub);
      continue;
    }
    auto box = stub.pin->getTileShape(0)->boundingBox();
    int line = dx != 0 ? (dx > 0 ? box->ur->x : box->ll->x) : (dy > 0 ? box->ur->y : box->ll->y);
    RowKey key{dx, dy, line};
    auto it = rows.find(key);
    if (it == rows.end()) {
      keyInsertionOrder.push_back(key);
      it = rows.emplace(key, std::vector<RowEntry>{}).first;
    }
    it->second.push_back(RowEntry{stub, c, dx != 0 ? c->y : c->x});
  }
  // Java HashMap<RowKey, ...> iteration order; the record hash is ((dx * 31) + dy) * 31 + line.
  auto recordHash = [](const RowKey& k) {
    uint32_t h = 0;
    h = h * 31u + static_cast<uint32_t>(k.dx);
    h = h * 31u + static_cast<uint32_t>(k.dy);
    h = h * 31u + static_cast<uint32_t>(k.line);
    return static_cast<int32_t>(h);
  };
  for (const RowKey& key : javaHashMapOrder(keyInsertionOrder, recordHash)) {
    std::vector<RowEntry>& all = rows.at(key);
    std::stable_sort(all.begin(), all.end(), [](const RowEntry& a, const RowEntry& b) { return a.lateral < b.lateral; });
    int pitch = 0;
    if (all.size() > 1) {
      pitch = INT_MAX;
      for (size_t i = 1; i < all.size(); i++) pitch = std::min(pitch, all[i].lateral - all[i - 1].lateral);
    }
    std::vector<std::vector<RowEntry>> runs;
    for (const RowEntry& re : all) {
      if (runs.empty() || re.lateral - runs.back().back().lateral > pitch * 3 / 2) runs.emplace_back();
      runs.back().push_back(re);
    }
    for (const auto& run : runs) {
      StubsSupplier fannedSupplier = [&]() {
        return fanOut(board, run, key.dx, key.dy, key.line, allowance, matrix, margin, true);
      };
      StubsSupplier staircaseSupplier = [&]() {
        return staircase(board, run, key.dx, key.dy, key.line, allowance, matrix, margin);
      };
      std::vector<Stub> chosen =
          reachable(board, fanOut(board, run, key.dx, key.dy, key.line, allowance, matrix, margin, false),
                    fannedSupplier, matrix, staircaseSupplier, static_cast<int>(run.size()), &inwardPins);
      result.insert(result.end(), chosen.begin(), chosen.end());
    }
  }
  std::vector<Stub> diag = diagonalFans(board, diagonalStubs, allowance, matrix, margin);
  result.insert(result.end(), diag.begin(), diag.end());
  return result;
}

std::vector<ExitStubs::Stub> ExitStubs::diagonalFans(BasicBoard& board, const std::vector<Stub>& stubs,
                                                     int allowance, const ClearanceMatrix& matrix, int margin) {
  struct DiagRow {
    int dx;
    int dy;
    double line;
    std::vector<DiagEntry> row;
  };
  std::vector<Stub> result;
  std::vector<DiagRow> rows;
  const double root2 = std::sqrt(2.0);
  for (const Stub& stub : stubs) {
    IntPointPtr c = centre(*stub.pin);
    int dx = signum(stub.end->x - c->x);
    int dy = signum(stub.end->y - c->y);
    std::vector<FloatPoint> corners = stub.pin->getTileShape(0)->cornerApproxArr();
    double line = -DBL_MAX;
    for (const FloatPoint& corner : corners) {
      double val = (corner.x * dx + corner.y * dy) / root2;
      if (val > line) line = val;
    }
    double lateral = (c->x * -dy + c->y * dx) / root2;
    DiagRow* matched = nullptr;
    for (DiagRow& r : rows) {
      if (r.dx == dx && r.dy == dy && std::abs(r.line - line) <= 4) {
        matched = &r;
        break;
      }
    }
    if (matched == nullptr) {
      rows.push_back(DiagRow{dx, dy, line, {}});
      matched = &rows.back();
    }
    matched->row.push_back(DiagEntry{stub, c, lateral});
  }
  for (DiagRow& r : rows) {
    std::vector<DiagEntry>& all = r.row;
    std::stable_sort(all.begin(), all.end(),
                     [](const DiagEntry& a, const DiagEntry& b) { return javaDoubleCompare(a.lateral, b.lateral) < 0; });
    double pitch = 0;
    if (all.size() > 1) {
      pitch = DBL_MAX;
      for (size_t i = 1; i < all.size(); i++) pitch = std::min(pitch, all[i].lateral - all[i - 1].lateral);
    }
    std::vector<std::vector<DiagEntry>> runs;
    for (const DiagEntry& entry : all) {
      if (runs.empty() || entry.lateral - runs.back().back().lateral > pitch * 1.5) runs.emplace_back();
      runs.back().push_back(entry);
    }
    for (const auto& run : runs) {
      StubsSupplier fannedSupplier = [&]() {
        return diagonalFanOut(board, run, r.dx, r.dy, allowance, matrix, margin, true);
      };
      std::vector<Stub> chosen = reachable(board, diagonalFanOut(board, run, r.dx, r.dy, allowance, matrix, margin, false),
                                           fannedSupplier, matrix, StubsSupplier{}, 0, nullptr);
      result.insert(result.end(), chosen.begin(), chosen.end());
    }
  }
  return result;
}

std::vector<ExitStubs::Stub> ExitStubs::diagonalFanOut(BasicBoard& board, const std::vector<DiagEntry>& run, int dx,
                                                       int dy, int allowance, const ClearanceMatrix& matrix,
                                                       int margin, bool force) {
  std::vector<Stub> straight;
  for (const DiagEntry& e : run) straight.push_back(e.stub);
  if (run.size() < 2) return straight;
  int layer = run[0].stub.pin->firstLayer();
  int half = 0;
  for (const DiagEntry& e : run) half = std::max(half, e.stub.halfWidth);
  double pitch = DBL_MAX;
  int between = 0;
  for (size_t i = 1; i < run.size(); i++) {
    pitch = std::min(pitch, run[i].lateral - run[i - 1].lateral);
    between = std::max(between, matrix.getValue(traceClass(board, *run[i - 1].stub.pin),
                                                 traceClass(board, *run[i].stub.pin), layer, true));
  }
  if (!force && pitch - 2 * half >= between + TIGHT_SLACK) return straight;
  const double root2 = std::sqrt(2.0);
  std::optional<DiagonalResult> diag = diagonal(*run[0].stub.pin->getTileShape(0));
  if (!diag) return straight;
  int spread = 2 * half + between + TIGHT_SLACK;
  double rise = std::max(static_cast<double>(margin), std::ceil(spread * root2 - pitch));
  int tipSteps = javaDoubleToInt(std::ceil(diag->halfLength / root2));
  IntPointPtr c0 = run[0].centre;
  int netOf0 = run[0].stub.pin->getNetNumber(0);
  int required = 0;
  slack(board, c0, point(c0->x + dx * tipSteps, c0->y + dy * tipSteps), layer, half, netOf0,
        traceClass(board, *run[0].stub.pin), allowance, required);
  double first = std::max(static_cast<double>(margin), std::ceil((half + required) * root2) - (pitch - diag->halfWidth)) +
                 margin;
  double reach = std::ceil(half + between + margin * root2);
  int n = static_cast<int>(run.size());
  std::vector<Stub> result;
  for (int i = 0; i < n; i++) {
    const DiagEntry& de = run[static_cast<size_t>(i)];
    const Stub& stub = de.stub;
    IntPointPtr c = de.centre;
    int net = stub.pin->getNetNumber(0);
    int traceClassNo = traceClass(board, *stub.pin);
    int sideNo = (2 * i + 1 < n) ? -1 : (2 * i + 1 > n) ? 1 : 0;
    int level = sideNo < 0 ? i : (sideNo > 0 ? n - 1 - i : (n - 1) / 2);
    int bendSteps = tipSteps + javaDoubleToInt(std::ceil((first + level * rise) / root2));
    IntPointPtr bendAt = point(c->x + dx * bendSteps, c->y + dy * bendSteps);
    Stub fan;
    if (sideNo == 0) {
      int endSteps = bendSteps + javaDoubleToInt(std::ceil(2 * reach / root2));
      fan = Stub{stub.pin, point(c->x + dx * endSteps, c->y + dy * endSteps), stub.halfWidth, false, stub.slack,
                 nullptr, std::nullopt};
    } else {
      int a[2] = {dx, 0};
      int b[2] = {0, dy};
      const int* turn = signum(a[0] * -dy + a[1] * dx) == sideNo ? a : b;
      int reachInt = javaDoubleToInt(reach);
      fan = Stub{stub.pin, point(bendAt->x + turn[0] * reachInt, bendAt->y + turn[1] * reachInt), stub.halfWidth,
                 false, stub.slack, bendAt, std::nullopt};
    }
    if (pathSlack(board, fan.corners(c), layer, fan.halfWidth, net, traceClassNo, allowance) >= 0) {
      result.push_back(fan);
    }
  }
  return result;
}

std::vector<ExitStubs::Stub> ExitStubs::reachable(BasicBoard& board, const std::vector<Stub>& planned,
                                                  const StubsSupplier& fanned, const ClearanceMatrix& matrix,
                                                  const StubsSupplier& staircaseSupplier, int runCount,
                                                  const std::set<int>* inwardPins) {
  for (const Stub& s : planned) {
    if (s.inward) return planned;
  }
  std::vector<Stub> best = planned;
  int reached = 0;
  for (const Stub& s : planned) {
    if (reachableAmong(board, s, planned, matrix)) reached++;
  }
  bool allStraight = std::all_of(planned.begin(), planned.end(), [](const Stub& s) { return !s.bend; });
  if (planned.size() >= 2 && allStraight && reached < static_cast<int>(planned.size())) {
    std::vector<Stub> fan = fanned();
    int fanReached = 0;
    for (const Stub& s : fan) {
      if (reachableAmong(board, s, fan, matrix)) fanReached++;
    }
    if (fanReached > reached) {
      best = fan;
      reached = fanReached;
    }
  }
  if (staircaseSupplier && runCount >= 2 && reached < runCount) {
    std::vector<Stub> stairs = staircaseSupplier();
    auto score = [&](const std::vector<Stub>& list) {
      int count = 0;
      for (const Stub& s : list) {
        if ((inwardPins == nullptr || !inwardPins->count(s.pin->getId())) && reachableAmong(board, s, list, matrix)) {
          count++;
        }
      }
      return count;
    };
    int stairsScore = score(stairs);
    int bestScore = score(best);
    if (stairsScore > bestScore) best = stairs;
  }
  return best;
}

std::vector<ExitStubs::Stub> ExitStubs::staircase(BasicBoard& board, const std::vector<RowEntry>& run, int dx, int dy,
                                                  int line, int allowance, const ClearanceMatrix& matrix,
                                                  int margin) {
  std::vector<Stub> result;
  int n = static_cast<int>(run.size());
  if (n < 2) {
    for (const RowEntry& e : run) result.push_back(e.stub);
    return result;
  }
  int layer = run[0].stub.pin->firstLayer();
  int half = 0;
  for (const RowEntry& e : run) half = std::max(half, e.stub.halfWidth);
  int pitch = INT_MAX;
  int between = 0;
  for (int i = 1; i < n; i++) {
    pitch = std::min(pitch, run[static_cast<size_t>(i)].lateral - run[static_cast<size_t>(i - 1)].lateral);
    between = std::max(between, matrix.getValue(traceClass(board, *run[static_cast<size_t>(i - 1)].stub.pin),
                                                 traceClass(board, *run[static_cast<size_t>(i)].stub.pin), layer,
                                                 true));
  }
  int netOf0 = run[0].stub.pin->getNetNumber(0);
  int required = 0;
  slack(board, run[0].centre, point(dx != 0 ? line : run[0].centre->x, dy != 0 ? line : run[0].centre->y), layer,
        half, netOf0, traceClass(board, *run[0].stub.pin), allowance, required);
  int clearTips = half + required + margin;
  int rise = 2 * half + between + TIGHT_SLACK;
  auto build = [&](int i, int baseAt) -> std::optional<Stub> {
    const RowEntry& re = run[static_cast<size_t>(i)];
    const Stub& stub = re.stub;
    IntPointPtr c = re.centre;
    int net = stub.pin->getNetNumber(0);
    int traceClassNo = traceClass(board, *stub.pin);
    int sideNo = (2 * i + 1 < n) ? -1 : (2 * i + 1 > n) ? 1 : 0;
    int level = sideNo < 0 ? i : (sideNo > 0 ? n - 1 - i : n / 2);
    int lx = dx != 0 ? 0 : sideNo;
    int ly = dx != 0 ? sideNo : 0;
    int at = margin + std::max(baseAt + level * rise, level == 0 ? 0 : clearTips);
    IntPointPtr bendAt = dx != 0 ? point(line + dx * at, c->y) : point(c->x, line + dy * at);
    if (sideNo == 0) {
      Stub up{stub.pin, point(bendAt->x + dx * rise, bendAt->y + dy * rise), stub.halfWidth, false, stub.slack,
              nullptr, std::nullopt};
      if (pathSlack(board, up.corners(c), layer, up.halfWidth, net, traceClassNo, allowance) >= 0) return up;
      return std::nullopt;
    }
    int length = half + between + margin;
    int onward = half + matrix.maxValue(traceClassNo, layer) + margin;
    for (int k = 0; k <= 8; k++, length += pitch) {
      IntPointPtr end = point(bendAt->x + lx * length, bendAt->y + ly * length);
      Stub turned{stub.pin, end, stub.halfWidth, false, stub.slack, bendAt, std::nullopt};
      if (pathSlack(board, turned.corners(c), layer, turned.halfWidth, net, traceClassNo, allowance) < 0) {
        return std::nullopt;
      }
      auto past = polylineOf({end, point(end->x + lx * onward, end->y + ly * onward)});
      if (board.checkPolylineTrace(past, layer, turned.halfWidth, {net}, traceClassNo)) return turned;
    }
    return std::nullopt;
  };
  int lowerCount = n / 2;
  int upperFrom = (n + 1) / 2;
  std::vector<int> lowerHalf;
  for (int i = 0; i < lowerCount; i++) lowerHalf.push_back(i);
  std::vector<int> upperHalf;
  for (int i = n - 1; i >= upperFrom; i--) upperHalf.push_back(i);
  for (const std::vector<int>* halfIndices : {&lowerHalf, &upperHalf}) {
    if (halfIndices->empty()) continue;
    int baseAt = !build(halfIndices->front(), 0) ? clearTips : 0;
    for (int i : *halfIndices) {
      std::optional<Stub> stub = build(i, baseAt);
      if (stub) result.push_back(*stub);
    }
  }
  if (n % 2 == 1) {
    std::optional<Stub> middle = build(n / 2, 0);
    if (middle) result.push_back(*middle);
  }
  return result;
}

bool ExitStubs::reachableAmong(BasicBoard& board, const Stub& stub, const std::vector<Stub>& run,
                               const ClearanceMatrix& matrix) {
  int net = stub.pin->getNetNumber(0);
  int layer = stub.pin->firstLayer();
  int traceClassNo = traceClass(board, *stub.pin);
  IntPointPtr from = stub.bend ? stub.bend : centre(*stub.pin);
  int dx = signum(stub.end->x - from->x);
  int dy = signum(stub.end->y - from->y);
  int length = endProbeLength(board, stub.end, layer, stub.halfWidth, net, traceClassNo);
  const int dirs[3][2] = {{dx, dy}, {signum(dx - dy), signum(dx + dy)}, {signum(dx + dy), signum(dy - dx)}};
  for (const auto& d : dirs) {
    IntPointPtr b = point(stub.end->x + d[0] * length, stub.end->y + d[1] * length);
    if (!board.checkPolylineTrace(polylineOf({stub.end, b}), layer, stub.halfWidth, {net}, traceClassNo)) continue;
    bool clear = true;
    for (const Stub& other : run) {
      if (other.pin == stub.pin) continue;
      std::vector<PointPtr> corners = other.corners(centre(*other.pin));
      int required = stub.halfWidth + other.halfWidth +
                     matrix.getValue(traceClass(board, *other.pin), traceClassNo, layer, true);
      for (size_t i = 0; i + 1 < corners.size() && clear; i++) {
        clear = segmentsDistance(stub.end->toFloat(), b->toFloat(), corners[i]->toFloat(), corners[i + 1]->toFloat()) >=
                required;
      }
      if (!clear) break;
    }
    if (clear) return true;
  }
  return false;
}

double ExitStubs::segmentsDistance(const FloatPoint& a, const FloatPoint& b, const FloatPoint& c,
                                   const FloatPoint& d) {
  return cross(a, b, c, d) ? 0.0
                           : std::min(std::min(pointSegment(a, c, d), pointSegment(b, c, d)),
                                      std::min(pointSegment(c, a, b), pointSegment(d, a, b)));
}

std::vector<ExitStubs::Stub> ExitStubs::fanOut(BasicBoard& board, const std::vector<RowEntry>& run, int dx, int dy,
                                               int line, int allowance, const ClearanceMatrix& matrix, int margin,
                                               bool force) {
  std::vector<Stub> straight;
  for (const RowEntry& e : run) straight.push_back(e.stub);
  if (run.size() < 2) return straight;
  int layer = run[0].stub.pin->firstLayer();
  int half = 0;
  for (const RowEntry& e : run) half = std::max(half, e.stub.halfWidth);
  int pitch = INT_MAX;
  int between = 0;
  for (size_t i = 1; i < run.size(); i++) {
    pitch = std::min(pitch, run[i].lateral - run[i - 1].lateral);
    between = std::max(between, matrix.getValue(traceClass(board, *run[i - 1].stub.pin),
                                                 traceClass(board, *run[i].stub.pin), layer, true));
  }
  if (!force && pitch - 2 * half >= between + TIGHT_SLACK) return straight;
  const double root2 = std::sqrt(2.0);
  int spread = 2 * half + between + TIGHT_SLACK;
  int rise = std::max(margin, javaDoubleToInt(std::ceil(spread * root2 - pitch)));
  auto pad = run[0].stub.pin->getTileShape(0)->boundingBox();
  int padHalf = (dx != 0 ? pad->height() : pad->width()) / 2;
  int netOf0 = run[0].stub.pin->getNetNumber(0);
  int required = 0;
  slack(board, run[0].centre, point(dx != 0 ? line : run[0].centre->x, dy != 0 ? line : run[0].centre->y), layer,
        half, netOf0, traceClass(board, *run[0].stub.pin), allowance, required);
  int first = std::max(margin, javaDoubleToInt(std::ceil((half + required) * root2)) - (pitch - padHalf)) + margin;
  int reach = javaDoubleToInt(std::ceil((half + between) / root2)) + margin;
  int n = static_cast<int>(run.size());
  std::vector<Stub> result;
  for (int i = 0; i < n; i++) {
    const RowEntry& re = run[static_cast<size_t>(i)];
    const Stub& stub = re.stub;
    IntPointPtr c = re.centre;
    int net = stub.pin->getNetNumber(0);
    int traceClassNo = traceClass(board, *stub.pin);
    int sideNo = (2 * i + 1 < n) ? -1 : (2 * i + 1 > n) ? 1 : 0;
    int level = sideNo < 0 ? i : (sideNo > 0 ? n - 1 - i : (n - 1) / 2);
    int lx = dx != 0 ? 0 : sideNo;
    int ly = dx != 0 ? sideNo : 0;
    int at = first + level * rise;
    IntPointPtr bendAt = dx != 0 ? point(line + dx * at, c->y) : point(c->x, line + dy * at);
    Stub fan = sideNo == 0
                   ? Stub{stub.pin, point(bendAt->x + dx * reach * 2, bendAt->y + dy * reach * 2), stub.halfWidth,
                          false, stub.slack, nullptr, std::nullopt}
                   : Stub{stub.pin, point(bendAt->x + (dx + lx) * reach, bendAt->y + (dy + ly) * reach),
                          stub.halfWidth, false, stub.slack, bendAt, std::nullopt};
    if (sideNo != 0) {
      int other = -sideNo;
      int otherLevel = other < 0 ? i : n - 1 - i;
      int mx = dx != 0 ? 0 : other;
      int my = dx != 0 ? other : 0;
      int mat = first + otherLevel * rise;
      IntPointPtr mirrorBend = dx != 0 ? point(line + dx * mat, c->y) : point(c->x, line + dy * mat);
      fan.mirror = Mirror{mirrorBend, point(mirrorBend->x + (dx + mx) * reach, mirrorBend->y + (dy + my) * reach)};
    }
    if (pathSlack(board, fan.corners(c), layer, fan.halfWidth, net, traceClassNo, allowance) >= 0) {
      result.push_back(fan);
    }
  }
  return result;
}

int ExitStubs::traceClass(BasicBoard& board, Pin& pin) {
  return board.rules->nets.get(pin.getNetNumber(0))->getNetClass()->getTraceClearanceClass();
}

std::vector<ExitStubs::Stub> ExitStubs::candidates(BasicBoard& board, const settings::RouterSettings* settings,
                                                   Pin& pin, const std::vector<Pin*>& partPins,
                                                   const std::map<int, int>& pinsOfNet, double cx, double cy,
                                                   int allowance) {
  std::vector<Stub> stubs;
  std::optional<Stub> inwardHolder;
  std::optional<Stub> out = outward(board, settings, pin, partPins, pinsOfNet, cx, cy, allowance, inwardHolder);
  if (out) stubs.push_back(*out);
  if (inwardHolder) stubs.push_back(*inwardHolder);
  return stubs;
}

std::optional<ExitStubs::Stub> ExitStubs::outward(BasicBoard& board, const settings::RouterSettings* settings,
                                                  Pin& pin, const std::vector<Pin*>& partPins,
                                                  const std::map<int, int>& pinsOfNet, double cx, double cy,
                                                  int allowance, std::optional<Stub>& inwardHolder) {
  inwardHolder.reset();
  auto netPins = [&](int net) {
    auto it = pinsOfNet.find(net);
    return it != pinsOfNet.end() ? it->second : 0;
  };
  if (pin.netCount() != 1 || pin.firstLayer() != pin.lastLayer() || pin.tileShapeCount() != 1 ||
      netPins(pin.getNetNumber(0)) < 2) {
    return std::nullopt;
  }
  int net = pin.getNetNumber(0);
  int layer = pin.firstLayer();
  if ((settings != nullptr && layer < settings->getLayerCount() && !settings->getLayerActive(layer)) ||
      board.rules->nets.get(net) == nullptr) {
    return std::nullopt;
  }
  rules::NetClass* netClass = board.rules->nets.get(net)->getNetClass();
  if (board.rules->nets.get(net)->isIgnoredByAutorouter() || netClass->isIgnoredByAutorouter ||
      !netClass->isActiveRoutingLayer(layer) || !pin.getTileShape(0)) {
    return std::nullopt;
  }
  auto shape = pin.getTileShape(0);
  auto box = shape->boundingBox();
  int w = box->width();
  int h = box->height();
  IntPointPtr c = centre(pin);
  int classHalf = netClass->getTraceHalfWidth(layer);
  int minHalf = board.rules->getMinAllowedTraceHalfWidth();
  int half = minHalf > 0 ? minHalf : classHalf;
  int traceClassNo = netClass->getTraceClearanceClass();
  if (w == h || std::max(w, h) < 3 * std::min(w, h) / 2) {
    return diagonalOutward(board, pin, *shape, c, half, classHalf, net, layer, traceClassNo, cx, cy, allowance);
  }
  bool alongX = w > h;
  int halfLength = (alongX ? w : h) / 2;
  double offset = alongX ? c->x - cx : c->y - cy;
  if (std::abs(offset) < halfLength) return std::nullopt;
  int outwardSign = offset > 0 ? 1 : -1;
  int ox = alongX ? outwardSign : 0;
  int oy = alongX ? 0 : outwardSign;
  int ix = -ox;
  int iy = -oy;
  Pin* target = nullptr;
  int targetDistance = INT_MAX;
  int64_t reach = javaDoubleToLong(INWARD_REACH_PAD_LENGTHS * 2 * halfLength);
  std::string ownPadNumber = padNumber(pin);
  for (Pin* other : partPins) {
    if (other == &pin || !other->containsNet(net) || other->firstLayer() > layer || other->lastLayer() < layer ||
        Pin::arePiecesOfOnePad(pin, *other) || padNumber(*other) == ownPadNumber) {
      continue;
    }
    for (int i = 0; i < other->tileShapeCount(); i++) {
      if (other->shapeLayer(i) != layer) continue;
      auto otherShape = other->getTileShape(i);
      if (!otherShape) continue;
      auto ob = otherShape->boundingBox();
      bool onLine = alongX ? ob->ll->y <= c->y && c->y <= ob->ur->y : ob->ll->x <= c->x && c->x <= ob->ur->x;
      int distance = alongX ? (ix > 0 ? ob->ll->x - c->x : c->x - ob->ur->x)
                            : (iy > 0 ? ob->ll->y - c->y : c->y - ob->ur->y);
      if (onLine && distance > halfLength && distance <= reach && distance < targetDistance) {
        target = other;
        targetDistance = distance;
      }
    }
  }
  if (target != nullptr) {
    int length = targetDistance + half;
    IntPointPtr end = point(c->x + ix * length, c->y + iy * length);
    int largest = 0;
    double s = slack(board, c, end, layer, half, net, traceClassNo, allowance, largest);
    if (s >= 0 && s < TIGHT_SLACK && !routerPasses(board, c, end, layer, half, net, traceClassNo)) {
      inwardHolder = Stub{&pin, end, widest(board, c, end, layer, half, classHalf, net, traceClassNo, allowance), true,
                          s, nullptr, std::nullopt};
    }
  }
  IntPointPtr tip = point(c->x + ox * halfLength, c->y + oy * halfLength);
  int largest = 0;
  double rowSlack = slack(board, c, tip, layer, half, net, traceClassNo, allowance, largest);
  if (rowSlack < 0 || rowSlack >= TIGHT_SLACK) return std::nullopt;
  int runLength = largest + half + ClearanceMatrix::clearance_safety_margin;
  IntPointPtr stubEnd = point(tip->x + ox * runLength, tip->y + oy * runLength);
  double stubSlack = slack(board, c, stubEnd, layer, half, net, traceClassNo, allowance, largest);
  if (stubSlack < 0 ||
      (routerPasses(board, c, stubEnd, layer, half, net, traceClassNo) && !isTolerancePin(board, pin))) {
    return std::nullopt;
  }
  return Stub{&pin, stubEnd, widest(board, c, stubEnd, layer, half, classHalf, net, traceClassNo, allowance), false,
              stubSlack, nullptr, std::nullopt};
}

std::optional<ExitStubs::Stub> ExitStubs::diagonalOutward(BasicBoard& board, Pin& pin, const TileShape& shape,
                                                          const IntPointPtr& c, int half, int classHalf, int net,
                                                          int layer, int traceClassNo, double cx, double cy,
                                                          int allowance) {
  std::optional<DiagonalResult> diag = diagonal(shape);
  if (!diag) return std::nullopt;
  const double root2 = std::sqrt(2.0);
  double offset = ((c->x - cx) * diag->dx + (c->y - cy) * diag->dy) / root2;
  if (std::abs(offset) < diag->halfLength) return std::nullopt;
  int sign = offset > 0 ? 1 : -1;
  int ox = sign * diag->dx;
  int oy = sign * diag->dy;
  int tipSteps = javaDoubleToInt(std::ceil(diag->halfLength / root2));
  IntPointPtr tip = point(c->x + ox * tipSteps, c->y + oy * tipSteps);
  int largest = 0;
  double rowSlack = slack(board, c, tip, layer, half, net, traceClassNo, allowance, largest);
  if (rowSlack < 0 || rowSlack >= TIGHT_SLACK) return std::nullopt;
  int runLength = largest + half + ClearanceMatrix::clearance_safety_margin;
  int endSteps = tipSteps + javaDoubleToInt(std::ceil(runLength / root2));
  IntPointPtr stubEnd = point(c->x + ox * endSteps, c->y + oy * endSteps);
  double stubSlack = slack(board, c, stubEnd, layer, half, net, traceClassNo, allowance, largest);
  if (stubSlack < 0 ||
      (routerPasses(board, c, stubEnd, layer, half, net, traceClassNo) && !isTolerancePin(board, pin))) {
    return std::nullopt;
  }
  return Stub{&pin, stubEnd, widest(board, c, stubEnd, layer, half, classHalf, net, traceClassNo, allowance), false,
              stubSlack, nullptr, std::nullopt};
}

std::optional<ExitStubs::DiagonalResult> ExitStubs::diagonal(const TileShape& shape) {
  std::vector<FloatPoint> corners = shape.cornerApproxArr();
  if (corners.size() < 2) return std::nullopt;
  const double root2 = std::sqrt(2.0);
  auto extent = [&](int dx, int dy) {
    double mn = DBL_MAX;
    double mx = -DBL_MAX;
    for (const FloatPoint& c : corners) {
      double v = c.x * dx + c.y * dy;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
    }
    return (mx - mn) / root2;
  };
  double rising = extent(1, 1);
  double falling = extent(1, -1);
  double minX = DBL_MAX, maxX = -DBL_MAX, minY = DBL_MAX, maxY = -DBL_MAX;
  for (const FloatPoint& c : corners) {
    if (c.x < minX) minX = c.x;
    if (c.x > maxX) maxX = c.x;
    if (c.y < minY) minY = c.y;
    if (c.y > maxY) maxY = c.y;
  }
  double wide = maxX - minX;
  double high = maxY - minY;
  if (std::abs(wide - high) > 2 || std::max(rising, falling) < 1.5 * std::min(rising, falling)) return std::nullopt;
  return rising > falling ? DiagonalResult{1, 1, rising / 2.0, falling / 2.0}
                          : DiagonalResult{1, -1, falling / 2.0, rising / 2.0};
}

bool ExitStubs::routerPasses(BasicBoard& board, const IntPointPtr& from, const IntPointPtr& to, int layer, int half,
                             int net, int traceClassNo) {
  return board.checkPolylineTrace(polylineOf({from, to}), layer, half, {net}, traceClassNo);
}

bool ExitStubs::isTolerancePin(BasicBoard& board, Pin& pin) {
  return board.tolerancePins && board.tolerancePins->count(pin.getId()) > 0;
}

std::string ExitStubs::padNumber(const Pin& pin) {
  std::optional<std::string> name = pin.name();
  if (!name) return "";
  int at = -1;
  for (size_t i = 0; i < name->size(); i++) {
    char ch = (*name)[i];
    if (ch == '@' || ch == '#') {
      at = static_cast<int>(i);
      break;
    }
  }
  return at > 0 ? name->substr(0, static_cast<size_t>(at)) : *name;
}

int ExitStubs::widest(BasicBoard& board, const IntPointPtr& from, const IntPointPtr& to, int layer, int half,
                      int classHalf, int net, int traceClassNo, int allowance) {
  int holder = 0;
  return classHalf > half && slack(board, from, to, layer, classHalf, net, traceClassNo, allowance, holder) >= 0
             ? classHalf
             : half;
}

ExitStubs::IntPointPtr ExitStubs::centre(Pin& pin) {
  PointPtr c = pin.getCenter();
  if (auto intPoint = std::dynamic_pointer_cast<const IntPoint>(c)) return intPoint;
  return c->toFloat().round();
}

double ExitStubs::slack(BasicBoard& board, const IntPointPtr& from, const IntPointPtr& to, int layer, int half,
                        int net, int traceClassNo, int allowance, int& largest) {
  largest = 0;
  const ClearanceMatrix& matrix = board.rules->clearanceMatrix;
  int search = half + matrix.maxValue(traceClassNo, layer) + 4 * ClearanceMatrix::clearance_safety_margin;
  const IntBox& bounds = *board.getBoundingBox();
  IntBox area(std::max(bounds.ll->x, std::min(from->x, to->x) - search),
              std::max(bounds.ll->y, std::min(from->y, to->y) - search),
              std::min(bounds.ur->x, std::max(from->x, to->x) + search),
              std::min(bounds.ur->y, std::max(from->y, to->y) + search));
  if (!boxContains(bounds, *from) || !boxContains(bounds, *to)) return -1.0;
  double least = POSITIVE_INFINITY;
  FloatPoint a = from->toFloat();
  FloatPoint b = to->toFloat();
  for (auto* entry : board.overlappingObjects(area, layer)) {
    auto* item = fastCast<Item>(entry);
    if (item == nullptr || !item->isTraceObstacle(net)) continue;
    int required = ruleClearance(board, traceClassNo, *item, layer, allowance);
    for (int i = 0; i < item->tileShapeCount(); i++) {
      if (item->shapeLayer(i) != layer || !item->isTraceObstacle(net, i)) continue;
      auto shape = item->getTileShape(i);
      if (!shape || shape->isEmpty()) continue;
      double room = segmentDistance(a, b, *shape) + modelExcess(board, *item, *shape) - half - required;
      least = std::min(least, room);
      if (room < TIGHT_SLACK) largest = std::max(largest, required);
    }
  }
  return least;
}

double ExitStubs::pathSlack(BasicBoard& board, const std::vector<PointPtr>& corners, int layer, int half, int net,
                            int traceClassNo, int allowance) {
  double least = POSITIVE_INFINITY;
  int holder = 0;
  for (size_t i = 0; i + 1 < corners.size(); i++) {
    least = std::min(least, slack(board, corners[i]->toFloat().round(), corners[i + 1]->toFloat().round(), layer, half,
                                  net, traceClassNo, allowance, holder));
  }
  return least;
}

int ExitStubs::ruleClearance(BasicBoard& board, int traceClassNo, Item& item, int layer, int allowance) {
  const ClearanceMatrix& matrix = board.rules->clearanceMatrix;
  int itemClass = item.clearanceClassIndex();
  std::string name = matrix.getName(itemClass);
  if (!name.empty()) {
    std::smatch m;
    if (std::regex_match(name, m, toleranceCopy())) {
      int original = matrix.getNo(m[1].str());
      if (original >= 0) itemClass = original;
    }
  }
  auto it = board.rules->pinClearanceSources.find(itemClass);
  if (it != board.rules->pinClearanceSources.end()) {
    const rules::PinClearanceSource& source = it->second;
    int copper = source.localClearance ? *source.localClearance
                                       : matrix.getValue(source.originalClass, traceClassNo, layer, false);
    bool outer = layer == 0 || layer == matrix.getLayerCount() - 1;
    return std::max(copper - allowance, outer ? source.maskClearance : 0);
  }
  return matrix.getValue(itemClass, traceClassNo, layer, false) - allowance;
}

int ExitStubs::copperAllowance(BasicBoard& board, const settings::RouterSettings* settings) {
  double epsilonUm = settings != nullptr && settings->drcEpsilonUm ? *settings->drcEpsilonUm : 0.0;
  int epsilon = javaDoubleToInt(std::floor(board.communication->physicalToBoard(std::max(0.0, epsilonUm), Unit::UM) + 1e-9));
  return std::max(0, epsilon - 1);
}

int ExitStubs::modelExcess(BasicBoard& board, Item& item, const TileShape& shape) {
  auto* pin = dynamic_cast<Pin*>(&item);
  if (pin == nullptr) return 0;
  core::library::Padstack* padstack = pin->getPadstack();
  if (padstack == nullptr || padstack->name.rfind("RoundRect", 0) != 0) return 0;
  std::smatch m;
  if (!std::regex_search(padstack->name, m, kicadPadSize())) return 0;
  double wUm = std::stod(m[1].str());
  double hUm = std::stod(m[2].str());
  int w = static_cast<int>(javaRound(board.communication->physicalToBoard(wUm, Unit::UM)));
  int h = static_cast<int>(javaRound(board.communication->physicalToBoard(hUm, Unit::UM)));
  auto box = shape.boundingBox();
  int excess = std::max(std::min(box->width() - w, box->height() - h), std::min(box->width() - h, box->height() - w)) / 2;
  int maxExcess = static_cast<int>(javaRound(board.communication->physicalToBoard(2.0, Unit::UM)));
  return excess >= 0 && excess <= maxExcess ? excess : 0;
}

double ExitStubs::segmentDistance(const FloatPoint& a, const FloatPoint& b, const TileShape& shape) {
  std::vector<FloatPoint> corners = shape.cornerApproxArr();
  if (corners.empty()) return POSITIVE_INFINITY;
  if (corners.size() == 1) return pointSegment(corners[0], a, b);
  if (shape.contains(a) || shape.contains(b)) return 0.0;
  double least = POSITIVE_INFINITY;
  for (size_t i = 0; i < corners.size(); i++) {
    const FloatPoint& c = corners[i];
    const FloatPoint& d = corners[(i + 1) % corners.size()];
    if (cross(a, b, c, d)) return 0.0;
    least = std::min(least, std::min(pointSegment(c, a, b), pointSegment(d, a, b)));
    least = std::min(least, std::min(pointSegment(a, c, d), pointSegment(b, c, d)));
  }
  return least;
}

double ExitStubs::pointSegment(const FloatPoint& p, const FloatPoint& a, const FloatPoint& b) {
  double dx = b.x - a.x;
  double dy = b.y - a.y;
  double len = dx * dx + dy * dy;
  double t = len > 0 ? std::max(0.0, std::min(1.0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / len)) : 0.0;
  double x = a.x + t * dx - p.x;
  double y = a.y + t * dy - p.y;
  return std::sqrt(x * x + y * y);
}

bool ExitStubs::cross(const FloatPoint& a, const FloatPoint& b, const FloatPoint& c, const FloatPoint& d) {
  double d1 = side(c, d, a);
  double d2 = side(c, d, b);
  double d3 = side(a, b, c);
  double d4 = side(a, b, d);
  return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

double ExitStubs::side(const FloatPoint& p, const FloatPoint& q, const FloatPoint& r) {
  return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
}

// ---------------------------------------------------------------------------------------------
// release

std::optional<std::string> ExitStubs::release(RoutingBoard& board, const std::vector<int>& itemIds) {
  std::vector<std::shared_ptr<Item>> traces;
  for (int id : itemIds) {
    Item* item = board.getItem(id);
    if (dynamic_cast<PolylineTrace*>(item) != nullptr && item->getFixedState() == PLACED_STATE) {
      traces.push_back(item->shared_from_this());
    }
  }
  if (traces.empty()) return std::nullopt;
  std::set<int> netSet;
  for (const auto& t : traces) {
    for (int i = 0; i < t->netCount(); i++) netSet.insert(t->getNetNumber(i));
  }
  int openBefore = open(board, netSet);
  board.generateSnapshot();
  int snapped = 0;
  for (const auto& t : traces) snapped += snapNearJoints(board, static_cast<Trace&>(*t));
  std::vector<std::pair<std::shared_ptr<Item>, std::vector<PointPtr>>> jointList;
  for (const auto& t : traces) jointList.emplace_back(t, joints(static_cast<Trace&>(*t)));
  std::vector<std::shared_ptr<Item>> released;
  int splits = 0;
  for (auto& [traceItem, points] : jointList) {
    traceItem->setFixedState(FixedState::UNFIXED);
    std::vector<std::shared_ptr<Item>> pieces{traceItem};
    for (const PointPtr& p : points) {
      std::shared_ptr<Item> piece;
      for (const auto& candidate : pieces) {
        auto* pt = static_cast<PolylineTrace*>(candidate.get());
        if (pt->isOnTheBoard() && !p->equals(*pt->firstCorner()) && !p->equals(*pt->lastCorner()) &&
            pt->centreLineContains(*p)) {
          piece = candidate;
          break;
        }
      }
      if (!piece) continue;
      pieces.erase(std::find(pieces.begin(), pieces.end(), piece));
      std::vector<Trace*> halves = static_cast<PolylineTrace*>(piece.get())->split(*p);
      if (!halves.empty()) {
        for (Trace* h : halves) {
          if (dynamic_cast<PolylineTrace*>(h) != nullptr) pieces.push_back(h->shared_from_this());
        }
        splits++;
      } else {
        pieces.push_back(piece);
      }
    }
    for (const auto& piece : pieces) {
      if (piece->isOnTheBoard()) released.push_back(piece);
    }
  }
  int removed = 0;
  for (bool changed = true; changed;) {
    changed = false;
    std::vector<std::shared_ptr<Item>> snapshot = released;
    for (const auto& pieceItem : snapshot) {
      auto* piece = static_cast<PolylineTrace*>(pieceItem.get());
      if (piece->isOnTheBoard() && piece->isTail() && !piece->hasInteriorContacts()) {
        board.removeItem(*piece);
        removed++;
        changed = true;
      }
    }
  }
  int openAfter = open(board, netSet);
  if (openAfter > openBefore) {
    board.undo(nullptr);
    for (int id : itemIds) {
      Item* item = board.getItem(id);
      if (item != nullptr) item->setFixedState(PLACED_STATE);
    }
    return "Exit stubs: releasing them would open " + std::to_string(openAfter - openBefore) +
           " connection(s) of their nets (" + std::to_string(openBefore) + " open before, " +
           std::to_string(open(board, netSet)) + " kept); they stay fixed and are written as protected wiring.";
  }
  board.popSnapshot();
  return "Exit stubs: " + std::to_string(traces.size()) + " released as ordinary copper, " + std::to_string(splits) +
         " split where routes join them" +
         (snapped > 0 ? " (" + std::to_string(snapped) + " route ends moved onto them)" : std::string()) + ", " +
         std::to_string(removed) + " unused pieces removed; " + std::to_string(openAfter) +
         " connection(s) of their nets open.";
}

int ExitStubs::snapNearJoints(RoutingBoard& board, Trace& stubTrace) {
  auto& stub = static_cast<PolylineTrace&>(stubTrace);
  std::vector<PointPtr> line = stub.polyline()->corners();
  int moved = 0;
  board::model::items::ItemSet contactSet;
  for (int i = 0; i < stub.netCount(); i++) {
    for (Item* item : board.getConnectableItems(stub.getNetNumber(i))) contactSet.insert(item);
  }
  std::vector<std::shared_ptr<Item>> contacts;
  for (Item* item : contactSet) contacts.push_back(item->shared_from_this());
  for (const auto& contact : contacts) {
    auto* other = dynamic_cast<PolylineTrace*>(contact.get());
    if (other == nullptr || other == &stub || other->getLayer() != stub.getLayer() || !other->isOnTheBoard() ||
        other->getFixedState() != FixedState::UNFIXED) {
      continue;
    }
    std::vector<PointPtr> corners = other->polyline()->corners();
    for (int end = 0; end < 2; end++) {
      size_t index = end == 0 ? 0 : corners.size() - 1;
      PointPtr p = corners[index];
      auto grid = std::dynamic_pointer_cast<const IntPoint>(p);
      if (grid && stub.centreLineContains(*grid)) continue;
      IntPointPtr at = grid ? grid : p->toFloat().round();
      IntPointPtr onto = stub.centreLineContains(*at) ? at : nearestOnLine(line, at);
      if (!onto) continue;
      corners[index] = onto;
      int layer = other->getLayer();
      int half = other->getHalfWidth();
      int clearanceClass = other->clearanceClassIndex();
      std::vector<int> nets = other->netNumbers;
      board.removeItem(*other);
      board.insertTraceWithoutCleaning(polylineOf(corners), layer, half, nets, clearanceClass, FixedState::UNFIXED);
      moved++;
      break;
    }
  }
  return moved;
}

ExitStubs::IntPointPtr ExitStubs::nearestOnLine(const std::vector<PointPtr>& line, const IntPointPtr& at) {
  IntPointPtr best;
  double bestDistance = 2.0 + 1e-9;
  for (size_t i = 0; i + 1 < line.size(); i++) {
    auto a = std::dynamic_pointer_cast<const IntPoint>(line[i]);
    auto b = std::dynamic_pointer_cast<const IntPoint>(line[i + 1]);
    if (!a || !b) continue;
    int dx = signum(b->x - a->x);
    int dy = signum(b->y - a->y);
    int length = std::max(std::abs(b->x - a->x), std::abs(b->y - a->y));
    if (length == 0 || (dx != 0 && dy != 0 && std::abs(b->x - a->x) != std::abs(b->y - a->y))) continue;
    double t = (static_cast<double>(at->x - a->x) * dx + static_cast<double>(at->y - a->y) * dy) / (dx * dx + dy * dy);
    int64_t rounded = javaRound(t);
    int k = static_cast<int>(std::max<int64_t>(0, std::min<int64_t>(length, rounded)));
    IntPointPtr q = point(a->x + k * dx, a->y + k * dy);
    double distance = std::sqrt(std::pow(q->x - at->x, 2) + std::pow(q->y - at->y, 2));
    if (distance > 0 && distance < bestDistance) {
      best = q;
      bestDistance = distance;
    }
  }
  return best;
}

std::vector<ExitStubs::PointPtr> ExitStubs::joints(Trace& trace) {
  std::vector<PointPtr> points;
  for (Item* contact : trace.getNormalContacts()) {
    std::vector<PointPtr> ends;
    if (auto* other = dynamic_cast<Trace*>(contact)) {
      ends.push_back(other->firstCorner());
      ends.push_back(other->lastCorner());
    } else if (auto* drill = dynamic_cast<board::model::items::DrillItem*>(contact)) {
      ends.push_back(drill->getCenter());
    }
    for (const PointPtr& p : ends) {
      if (!p->equals(*trace.firstCorner()) && !p->equals(*trace.lastCorner()) && trace.centreLineContains(*p) &&
          std::none_of(points.begin(), points.end(), [&](const PointPtr& q) { return q->equals(*p); })) {
        points.push_back(p);
      }
    }
  }
  return points;
}

int ExitStubs::open(RoutingBoard& board, const std::set<int>& nets) {
  int total = 0;
  for (int net : nets) total += drc::NetIncompletes(net, board.getConnectableItems(net), board).count();
  return total;
}

}  // namespace freerouting::autoroute::pipeline
