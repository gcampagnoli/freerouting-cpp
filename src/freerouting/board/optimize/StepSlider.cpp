#include "freerouting/board/optimize/StepSlider.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/datastructures/Stoppable.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <climits>
#include <cstring>
#include <stdexcept>

namespace freerouting::board::optimize {

using geometry::planar::IntPoint;
using geometry::planar::IntPointPtr;
using geometry::planar::PointPtr;
using geometry::planar::Polyline;
using model::items::Item;
using model::trace::PolylineTrace;

namespace {

int javaDoubleHash(double value) {
  // Double.hashCode: doubleToLongBits (NaN canonicalised), then bits ^ (bits >>> 32).
  int64_t bits;
  if (value != value) {
    bits = 0x7ff8000000000000LL;
  } else {
    std::memcpy(&bits, &value, sizeof(bits));
  }
  uint64_t u = static_cast<uint64_t>(bits);
  return static_cast<int>(static_cast<uint32_t>(u ^ (u >> 32)));
}

int violationCount(facade::RoutingBoard& board) {
  return core::scoring::BoardStatistics(board).clearanceViolations.totalCount.value_or(0);
}

}  // namespace

StepSlider::StepSlider(facade::RoutingBoard& board, int pullTightAccuracy, const datastructures::Stoppable* stoppable)
    : board_(board), pullTightAccuracy_(pullTightAccuracy), stoppable_(stoppable), zones_(board.getConductionAreas()) {}

StepSlider::Result StepSlider::run(facade::RoutingBoard& board, int pullTightAccuracy,
                                   const datastructures::Stoppable* stoppable) {
  return StepSlider(board, pullTightAccuracy, stoppable).runImpl();
}

StepSlider::Result StepSlider::runImpl() {
  const Cost start = cost();
  const int incompleteAtStart = board_.routingLedger().incompleteCount();
  const int violationsAllowed = violationCount(board_);
  int tried = 0;
  int accepted = 0;
  int passes = 0;
  while (violationsAllowed == 0 && passes < MAX_PASSES && !isStopRequested()) {
    ++passes;
    int acceptedInThisPass = 0;
    std::vector<int> traceIds;
    for (auto* trace : board_.getTraces()) {
      if (dynamic_cast<PolylineTrace*>(trace) != nullptr) traceIds.push_back(trace->getId());
    }
    std::sort(traceIds.begin(), traceIds.end());
    for (int traceId : traceIds) {
      if (isStopRequested()) break;
      PolylineTrace* trace = traceById(traceId);
      if (trace == nullptr || trace->isShoveFixed() || trace->isUserFixed()) continue;
      std::vector<Move> candidateMoves = moves(*trace);
      if (candidateMoves.empty()) continue;
      int pitchHalf = halfPitch(*trace);
      Cost before = cost();
      std::map<int, int> tracesBefore = traceSignatures();
      int incompleteBefore = board_.routingLedger().incompleteCount();
      double bendWeight = BEND_WEIGHT_IN_HALF_PITCHES * pitchHalf;
      double tolerance = 1e-6 * std::max(1.0, before.length);
      const Move* bestMove = nullptr;
      double bestScore = before.length + bendWeight * before.bends;
      for (const Move& move : candidateMoves) {
        ++tried;
        board_.generateSnapshot();
        if (insert(traceId, move) && !changedTraceEntersZone(tracesBefore)) {
          Cost after = cost();
          bool notWorse = after.vias <= before.vias && after.bends <= before.bends &&
                          after.length <= before.length + tolerance &&
                          board_.routingLedger().incompleteCount() <= incompleteBefore;
          bool better = after.bends < before.bends || after.length < before.length - tolerance;
          double score = after.length + bendWeight * after.bends;
          if (notWorse && better && score < bestScore - tolerance) {
            bestScore = score;
            bestMove = &move;
          }
        }
        board_.undo(nullptr);
        board_.clearTransientAutorouteState();
      }
      if (bestMove == nullptr) continue;
      board_.generateSnapshot();
      if (insert(traceId, *bestMove) && !changedTraceEntersZone(tracesBefore) &&
          board_.routingLedger().incompleteCount() <= incompleteBefore &&
          violationCount(board_) <= violationsAllowed) {
        board_.popSnapshot();
        board_.clearTransientAutorouteState();
        ++accepted;
        ++acceptedInThisPass;
      } else {
        board_.undo(nullptr);
        board_.clearTransientAutorouteState();
      }
    }
    if (acceptedInThisPass == 0) break;
  }
  Cost end = cost();
  return Result{passes,
                tried,
                accepted,
                start.length,
                end.length,
                start.bends,
                end.bends,
                start.vias,
                end.vias,
                incompleteAtStart,
                board_.routingLedger().incompleteCount(),
                violationsAllowed,
                violationCount(board_)};
}

std::vector<StepSlider::Move> StepSlider::moves(PolylineTrace& trace) {
  std::vector<Move> result;
  int cornerCount = trace.cornerCount();
  if (cornerCount < 4) return result;
  std::vector<IntPointPtr> corners(static_cast<size_t>(cornerCount));
  for (int i = 0; i < cornerCount; i++) {
    auto corner = std::dynamic_pointer_cast<const IntPoint>(trace.polyline()->corner(i));
    if (!corner) return result;
    corners[static_cast<size_t>(i)] = corner;
  }
  std::vector<PointPtr> cornerPoints(corners.begin(), corners.end());
  double maxStepLength = 2.0 * MAX_STEP_LENGTH_IN_PITCHES * halfPitch(trace);
  int steps = stepCount(cornerPoints);
  for (int k = 1; k + 2 < cornerCount; k++) {
    if (!isStep(cornerPoints, k) ||
        corners[static_cast<size_t>(k)]->toFloat().distance(corners[static_cast<size_t>(k + 1)]->toFloat()) >
            maxStepLength) {
      continue;
    }
    auto step = corners[static_cast<size_t>(k + 1)]->differenceBy(*corners[static_cast<size_t>(k)]);
    for (int m = 1; m <= MAX_SLIDE_SEGMENTS; m++) {
      if (k + m + 1 < cornerCount) addIfPromising(result, slide(corners, k, m + 1, *step), cornerCount, steps);
      if (k - m >= 0) addIfPromising(result, slide(corners, k, -m, *step), cornerCount, steps);
    }
  }
  return result;
}

void StepSlider::addIfPromising(std::vector<Move>& result, Move moved, int cornerCount, int steps) {
  int size = static_cast<int>(moved.size());
  if (size < 2 || size > cornerCount) return;
  if (size == cornerCount && stepCount(moved) >= steps) return;
  result.push_back(std::move(moved));
}

std::vector<PointPtr> StepSlider::slide(const std::vector<IntPointPtr>& corners, int k, int shift,
                                        const geometry::planar::Vector& step) {
  std::vector<PointPtr> moved;
  moved.reserve(corners.size() + 1);
  int keptBefore = shift > 0 ? k : k + shift;
  int from = shift > 0 ? k + 2 : k + shift;
  int to = shift > 0 ? k + shift : k - 1;
  int keptAfter = shift > 0 ? k + shift : k + 1;
  geometry::planar::VectorPtr negated = step.negate();
  const geometry::planar::Vector& translation = shift > 0 ? *negated : step;
  for (int i = 0; i <= keptBefore; i++) moved.push_back(corners[static_cast<size_t>(i)]);
  for (int i = from; i <= to; i++) moved.push_back(corners[static_cast<size_t>(i)]->translateBy(translation));
  for (int i = keptAfter; i < static_cast<int>(corners.size()); i++) moved.push_back(corners[static_cast<size_t>(i)]);
  return withoutCollinearCorners(moved);
}

StepSlider::Move StepSlider::withoutCollinearCorners(const std::vector<PointPtr>& corners) {
  Move result;
  result.reserve(corners.size());
  for (const PointPtr& corner : corners) {
    if (!result.empty() && result.back()->equals(*corner)) continue;
    while (result.size() >= 2 &&
           corner->sideOf(*result[result.size() - 2], *result.back()) == geometry::planar::Side::COLLINEAR) {
      result.pop_back();
    }
    result.push_back(corner);
  }
  return result;
}

int StepSlider::stepCount(const std::vector<PointPtr>& corners) {
  int count = 0;
  for (int k = 1; k + 2 < static_cast<int>(corners.size()); k++) {
    if (isStep(corners, k)) count++;
  }
  return count;
}

bool StepSlider::isStep(const std::vector<PointPtr>& corners, int k) {
  auto a = std::dynamic_pointer_cast<const IntPoint>(corners[static_cast<size_t>(k - 1)]);
  auto b = std::dynamic_pointer_cast<const IntPoint>(corners[static_cast<size_t>(k)]);
  auto c = std::dynamic_pointer_cast<const IntPoint>(corners[static_cast<size_t>(k + 1)]);
  auto d = std::dynamic_pointer_cast<const IntPoint>(corners[static_cast<size_t>(k + 2)]);
  if (!a || !b || !c || !d) return false;
  int64_t ax = static_cast<int64_t>(b->x) - a->x;
  int64_t ay = static_cast<int64_t>(b->y) - a->y;
  int64_t sx = static_cast<int64_t>(c->x) - b->x;
  int64_t sy = static_cast<int64_t>(c->y) - b->y;
  int64_t bx = static_cast<int64_t>(d->x) - c->x;
  int64_t by = static_cast<int64_t>(d->y) - c->y;
  return ax * by - ay * bx == 0 && ax * bx + ay * by > 0 && ax * sy - ay * sx != 0;
}

bool StepSlider::insert(int traceId, const Move& corners) {
  PolylineTrace* trace = traceById(traceId);
  if (trace == nullptr) return false;
  try {
    auto polyline = std::make_shared<Polyline>(corners);
    if (polyline->cornerCount() < 2) return false;
    int halfWidth = trace->getHalfWidth();
    int layer = trace->getLayer();
    int clearanceClass = trace->clearanceClassIndex();
    std::vector<int> netNumbers = trace->netNumbers;
    std::vector<Item*> toRemove{trace};
    if (!board_.removeItems(toRemove)) return false;
    PointPtr end = board_.insertForcedTracePolyline(polyline, halfWidth, layer, netNumbers, clearanceClass,
                                                    MAX_SHOVE_RECURSION_DEPTH, 0, MAX_SHOVE_RECURSION_DEPTH, INT_MAX,
                                                    pullTightAccuracy_, true, nullptr);
    return end && end->equals(*polyline->lastCorner());
  } catch (const std::exception&) {
    return false;  // Java catches RuntimeException
  }
}

bool StepSlider::isStopRequested() const { return stoppable_ != nullptr && stoppable_->isStopRequested(); }

PolylineTrace* StepSlider::traceById(int id) {
  for (auto* trace : board_.getTraces()) {
    if (trace->getId() == id) {
      if (auto* polylineTrace = dynamic_cast<PolylineTrace*>(trace)) return polylineTrace;
    }
  }
  return nullptr;
}

bool StepSlider::traceEntersZone(PolylineTrace& trace) {
  int layer = trace.getLayer();
  int halfWidth = trace.getHalfWidth();
  int clearanceClass = trace.clearanceClassIndex();
  auto traceBox = trace.boundingBox();
  for (auto* zone : zones_) {
    if (zone->getLayer() != layer) continue;
    int reach = halfWidth + board_.clearanceValue(clearanceClass, zone->clearanceClassIndex(), layer);
    auto zoneBox = zone->boundingBox();
    if (traceBox->ur->x + reach < zoneBox->ll->x || traceBox->ll->x - reach > zoneBox->ur->x ||
        traceBox->ur->y + reach < zoneBox->ll->y || traceBox->ll->y - reach > zoneBox->ur->y) {
      continue;
    }
    auto traceShapes = trace.polyline()->offsetShapes(reach);
    int zoneTileCount = zone->tileShapeCount();
    for (const auto& traceShape : traceShapes) {
      for (int j = 0; j < zoneTileCount; ++j) {
        auto tile = zone->getTileShape(j);
        if (tile && traceShape->intersects(static_cast<const geometry::planar::Shape&>(*tile))) return true;
      }
    }
  }
  return false;
}

std::map<int, int> StepSlider::traceSignatures() {
  std::map<int, int> result;
  if (zones_.empty()) return result;
  for (Item* item : board_.getItems()) {
    if (auto* trace = dynamic_cast<PolylineTrace*>(item)) result[trace->getId()] = signature(*trace);
  }
  return result;
}

int StepSlider::signature(PolylineTrace& trace) {
  uint32_t result = static_cast<uint32_t>(trace.getLayer());
  for (int i = 0; i < trace.cornerCount(); ++i) {
    auto corner = trace.polyline()->corner(i)->toFloat();
    result = 31u * result + static_cast<uint32_t>(javaDoubleHash(corner.x));
    result = 31u * result + static_cast<uint32_t>(javaDoubleHash(corner.y));
  }
  return static_cast<int>(result);
}

bool StepSlider::changedTraceEntersZone(const std::map<int, int>& tracesBefore) {
  if (zones_.empty()) return false;
  for (Item* item : board_.getItems()) {
    auto* trace = dynamic_cast<PolylineTrace*>(item);
    if (trace == nullptr) continue;
    auto it = tracesBefore.find(trace->getId());
    if (it != tracesBefore.end() && it->second == signature(*trace)) continue;
    if (traceEntersZone(*trace)) return true;
  }
  return false;
}

int StepSlider::halfPitch(PolylineTrace& trace) {
  int pitch = 2 * trace.getHalfWidth() + board_.clearanceValue(trace.clearanceClassIndex(),
                                                               rules::BoardRules::defaultClearanceClass(),
                                                               trace.getLayer());
  return std::max(1, pitch / 2);
}

StepSlider::Cost StepSlider::cost() {
  double length = 0;
  int bends = 0;
  int vias = 0;
  for (Item* item : board_.getItems()) {
    if (auto* trace = dynamic_cast<PolylineTrace*>(item)) {
      length += trace->getLength();
      bends += std::max(0, trace->cornerCount() - 2);
    } else if (dynamic_cast<model::items::Via*>(item) != nullptr) {
      ++vias;
    }
  }
  return Cost{length, bends, vias};
}

}  // namespace freerouting::board::optimize
