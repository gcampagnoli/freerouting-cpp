// Port of app.freerouting.board.optimize.TraceTightener

#include "freerouting/board/optimize/TraceTightener.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/TraceTightenerImpl.hpp"
#include "freerouting/board/optimize/ViaMoveHistory.hpp"
#include "freerouting/board/optimize/ViaOptimizer.hpp"
#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/datastructures/Stoppable.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

namespace freerouting::board::optimize {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;
using model::items::Item;
using model::trace::PolylineTrace;
namespace signum = datastructures::signum;

TraceTightener::TraceTightener(facade::RoutingBoard& board, std::vector<int> onlyNetNoArr,
                               datastructures::Stoppable* stoppableThread, int timeLimit,
                               PointPtr keepPoint, int keepPointLayer)
    : onlyNetNoArr(std::move(onlyNetNoArr)),
      board(board),
      stoppableThread_(stoppableThread),
      keepPoint_(std::move(keepPoint)),
      keepPointLayer_(keepPointLayer) {
  if (timeLimit > 0) timeLimit_.emplace(timeLimit);
}

std::unique_ptr<TraceTightener> TraceTightener::getInstance(
    facade::RoutingBoard& board, std::vector<int> onlyNetNoArr, IntOctagonPtr clipShape,
    int minTranslateDist, datastructures::Stoppable* stoppableThread, int timeLimit,
    PointPtr keepPoint, int keepPointLayer) {
  std::unique_ptr<TraceTightener> result;
  model::structure::AngleRestriction angleRestriction = board.rules->getTraceAngleRestriction();
  if (angleRestriction == model::structure::AngleRestriction::NINETY_DEGREE) {
    result = std::make_unique<TraceTightener90>(board, std::move(onlyNetNoArr), stoppableThread,
                                                timeLimit, std::move(keepPoint), keepPointLayer);
  } else if (angleRestriction == model::structure::AngleRestriction::FORTYFIVE_DEGREE) {
    result = std::make_unique<TraceTightener45>(board, std::move(onlyNetNoArr), stoppableThread,
                                                timeLimit, std::move(keepPoint), keepPointLayer);
  } else {
    result = std::make_unique<TraceTightenerAnyAngle>(board, std::move(onlyNetNoArr),
                                                      stoppableThread, timeLimit,
                                                      std::move(keepPoint), keepPointLayer);
  }
  result->currentClipShape = std::move(clipShape);
  result->minTranslateDist = std::max(minTranslateDist, 100);
  return result;
}

double TraceTightener::getMinContactChamferRoom() const {
  return std::max(2.0, 0.25 * (Limits::sqrt2 - 1.0) * currentHalfWidth);
}

bool TraceTightener::checkTraceShape(const TileShapePtr& shape) {
  return board.checkTraceShape(shape, currentLayer, currentNetNumbers, currentClearanceClassIndex,
                               contactPinsPtr());
}

void TraceTightener::joinChangedArea(const FloatPoint& point) {
  if (board.changedArea) board.changedArea->join(point, currentLayer);
}

void TraceTightener::optChangedArea(const CostFactors* traceCosts) {
  if (!board.changedArea) return;
  bool somethingChanged = true;
  ViaMoveHistory viaMoves;
  for (int rounds = 0; somethingChanged && !mustStopAfter(rounds); ++rounds) {
    somethingChanged = false;
    for (int i = 0; i < board.getLayerCount(); i++) {
      IntOctagonPtr changedRegion = board.changedArea->getArea(i);
      if (changedRegion->isEmpty()) continue;
      board.changedArea->setEmpty(i);
      board.joinGraphicsUpdateBox(*changedRegion->boundingBox());
      double changedAreaOffset = 1.5 * (board.rules->clearanceMatrix.maxValue(i) +
                                        2 * board.rules->getMaxTraceHalfWidth());
      changedRegion = changedRegion->enlarge(changedAreaOffset);
      searchtree::ObjectSet items = board.overlappingObjects(*changedRegion, i);
      for (searchtree::SearchTreeObject* currentObject : items) {
        if (isStopRequested()) return;
        if (auto* currentTrace = dynamic_cast<PolylineTrace*>(currentObject)) {
          if (currentTrace->pullTight(*this)) {
            somethingChanged = true;
            if (splitTracesAtKeepPoint()) break;
          } else if (smoothenEndCornersAtTrace(*currentTrace)) {
            somethingChanged = true;
            break;
          }
        } else if (auto* via = dynamic_cast<model::items::Via*>(currentObject);
                   via != nullptr && traceCosts != nullptr) {
          if (ViaOptimizer::optViaLocation(board, *via, traceCosts, minTranslateDist, 10,
                                           viaMoves)) {
            somethingChanged = true;
          }
        }
      }
    }
  }
}

PolylinePtr TraceTightener::pullTight(const PolylinePtr& polyline, int layer, int halfWidth,
                                      const std::vector<int>& netNumbers, int clearanceClassIndex,
                                      const PinSet& contactPinSet) {
  currentLayer = layer;
  const searchtree::ShapeSearchTree& searchTree = board.searchTreeManager->getDefaultTree();
  currentHalfWidth = halfWidth + searchTree.clearanceCompensationValue(clearanceClassIndex, layer);
  currentNetNumbers = netNumbers;
  currentClearanceClassIndex = clearanceClassIndex;
  contactPins = contactPinSet;
  return pullTight(polyline);
}

bool TraceTightener::mustStopAfter(int rounds) { return rounds >= MAX_ROUNDS || isStopRequested(); }

bool TraceTightener::isStopRequested() {
  if (stoppableThread_ != nullptr && stoppableThread_->isStopRequested()) return true;
  if (!timeLimit_) return false;
  bool timeLimitExceeded = timeLimit_->limitExceeded();
  if (timeLimitExceeded) logger::debug("TraceTightener.is_stop_requested: time limit exceeded");
  return timeLimitExceeded;
}

PolylinePtr TraceTightener::repositionLines(const PolylinePtr& polyline) {
  if (polyline->lines.size() < 5) return polyline;
  for (int i = 2; i < static_cast<int>(polyline->lines.size()) - 2; i++) {
    LinePtr newLine = repositionLine(polyline->lines, i);
    if (newLine) {
      std::vector<LinePtr> lines = polyline->lines;
      lines[static_cast<size_t>(i)] = newLine;
      PolylinePtr result = Polyline::make(lines);
      return skipSegmentsOfLength0(result);
    }
  }
  return polyline;
}

LinePtr TraceTightener::repositionLine(const std::vector<LinePtr>& lines, int no) {
  auto L = [&lines](int i) -> const LinePtr& { return lines.at(static_cast<size_t>(i)); };
  if (static_cast<int>(lines.size()) - no < 3) return nullptr;
  if (currentClipShape) {
    for (int i = -1; i < 1; i++) {
      PointPtr currentCorner = L(no + i)->intersection(*L(no + i + 1));
      if (currentClipShape->isOutside(*currentCorner)) return nullptr;
    }
  }
  const LinePtr& translateLine = L(no);
  PointPtr prevCorner = L(no - 2)->intersection(*L(no - 1));
  PointPtr nextCorner = L(no + 1)->intersection(*L(no + 2));
  double prevDist = translateLine->signedDistance(prevCorner->toFloat());
  double nextDist = translateLine->signedDistance(nextCorner->toFloat());
  if (signum::of(prevDist) != signum::of(nextDist)) return nullptr;
  PointPtr nearestPoint;
  double maxTranslateDist;
  if (std::abs(prevDist) < std::abs(nextDist)) {
    nearestPoint = prevCorner;
    maxTranslateDist = prevDist;
  } else {
    nearestPoint = nextCorner;
    maxTranslateDist = nextDist;
  }
  double translateDist = maxTranslateDist;
  double deltaDist = maxTranslateDist;
  Side sideOfNearestPoint = translateLine->sideOf(*nearestPoint);
  int sign = signum::asInt(maxTranslateDist);
  LinePtr newLine;
  std::vector<LinePtr> checkLines(3);
  checkLines[0] = L(no - 1);
  checkLines[2] = L(no + 1);
  bool firstTime = true;
  while (firstTime || std::abs(deltaDist) > minTranslateDist) {
    if (firstTime && dynamic_cast<const IntPoint*>(nearestPoint.get()) != nullptr) {
      checkLines[1] = Line::getInstance(nearestPoint, *translateLine->direction());
    } else {
      checkLines[1] = translateLine->translate(-translateDist);
    }
    if (checkLines[1]->equals(*translateLine)) return nullptr;
    Side newLineSideOfNearestPoint = checkLines[1]->sideOf(*nearestPoint);
    if (newLineSideOfNearestPoint != sideOfNearestPoint &&
        newLineSideOfNearestPoint != Side::COLLINEAR) {
      double shortenValue = sign * 0.5;
      maxTranslateDist -= shortenValue;
      translateDist -= shortenValue;
      deltaDist -= shortenValue;
      continue;
    }
    PolylinePtr tmp = Polyline::make(checkLines);
    bool checkOk = false;
    if (tmp->lines.size() == 3) {
      checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, 0));
    }
    deltaDist /= 2;
    if (checkOk) {
      newLine = checkLines[1];
      if (firstTime) break;
      translateDist += deltaDist;
    } else {
      translateDist -= deltaDist;
    }
    firstTime = false;
  }
  if (newLine && board.changedArea) {
    joinChangedArea(checkLines[0]->intersectionApprox(*newLine));
    joinChangedArea(checkLines[2]->intersectionApprox(*newLine));
    joinChangedArea(L(no - 1)->intersectionApprox(*L(no)));
    joinChangedArea(L(no)->intersectionApprox(*L(no + 1)));
  }
  return newLine;
}

PolylinePtr TraceTightener::skipSegmentsOfLength0(const PolylinePtr& polyline) {
  bool polylineChanged = false;
  PolylinePtr currentPolyline = polyline;
  for (int i = 1; i < static_cast<int>(currentPolyline->lines.size()) - 1; i++) {
    bool trySkip;
    int lineCount = static_cast<int>(currentPolyline->lines.size());
    if (i == 1 || i == lineCount - 2) {
      PointPtr prevCorner = currentPolyline->corner(i - 1);
      PointPtr currentCorner = currentPolyline->corner(i);
      trySkip = currentCorner->equals(*prevCorner);
    } else {
      FloatPoint prevCorner = currentPolyline->cornerApprox(i - 1);
      FloatPoint currentCorner = currentPolyline->cornerApprox(i);
      trySkip = currentCorner.distanceSquare(prevCorner) < c_min_corner_dist_square;
    }
    if (trySkip) {
      std::vector<LinePtr> currentLines;
      currentLines.reserve(static_cast<size_t>(lineCount - 1));
      for (int k = 0; k < lineCount; k++) {
        if (k != i) currentLines.push_back(currentPolyline->lines[static_cast<size_t>(k)]);
      }
      PolylinePtr tmp = Polyline::make(currentLines);
      bool checkOk = tmp->lines.size() == currentLines.size();
      if (checkOk && !currentPolyline->lines[static_cast<size_t>(i)]->direction()->isMultipleOf45Degree()) {
        if (i > 1) checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, i - 2));
        if (checkOk && i < lineCount - 2) {
          checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, i - 1));
        }
      }
      if (checkOk) {
        polylineChanged = true;
        currentPolyline = tmp;
        --i;
      }
    }
  }
  if (!polylineChanged) return polyline;
  return currentPolyline;
}

bool TraceTightener::smoothenEndCornersAtTrace(PolylineTrace& trace) {
  if (!onlyNetNoArr.empty() && !trace.netsEqual(onlyNetNoArr)) return false;
  currentLayer = trace.getLayer();
  currentHalfWidth = trace.getHalfWidth();
  currentNetNumbers = trace.netNumbers;
  currentClearanceClassIndex = trace.clearanceClassIndex();
  return smoothenEndCornersAtTrace1(trace);
}

bool TraceTightener::smoothenEndCornersAtTrace1(PolylineTrace& trace) {
  if (trace.isShoveFixed() || trace.hasInteriorContacts()) return false;
  std::optional<PinSet> savedContactPins = contactPins;
  contactPins.reset();
  bool result = false;
  bool connectionToTraceImproved = true;
  PolylineTrace* currentTrace = &trace;
  for (int rounds = 0; connectionToTraceImproved && !mustStopAfter(rounds); ++rounds) {
    connectionToTraceImproved = false;
    PolylinePtr adjustedPolyline = smoothenEndCornersAtTrace2(currentTrace);
    if (adjustedPolyline) {
      int traceLayer = currentTrace->getLayer();
      int currentClClass = currentTrace->clearanceClassIndex();
      model::structure::FixedState currentFixedState = currentTrace->getFixedState();
      board.removeItem(*currentTrace);
      PolylineTrace* adjInsTrace = board.insertTraceWithoutCleaning(
          adjustedPolyline, traceLayer, currentHalfWidth, currentTrace->netNumbers, currentClClass,
          currentFixedState);
      if (adjInsTrace != nullptr) {
        result = true;
        connectionToTraceImproved = true;
        board.removeItem(*currentTrace);
        currentTrace = adjInsTrace;
        for (int currentNetNumber : currentTrace->netNumbers) {
          board.splitTraces(adjustedPolyline->firstCorner(), traceLayer, currentNetNumber);
          board.splitTraces(adjustedPolyline->lastCorner(), traceLayer, currentNetNumber);
          try {
            board.normalizeTraces(currentNetNumber);
          } catch (const std::exception& e) {
            logger::error("The normalization of net '" + board.rules->nets.get(currentNetNumber)->name +
                              "' failed.",
                          &e);
          }
          if (splitTracesAtKeepPoint()) return true;
        }
      }
    }
  }
  contactPins = std::move(savedContactPins);
  return result;
}

bool TraceTightener::splitTracesAtKeepPoint() {
  if (!keepPoint_) return false;
  actions::ItemSelectionFilter filter{actions::ItemSelectionFilter::SelectableChoices::TRACES};
  model::items::ItemSet pickedItems = board.pickItems(keepPoint_, keepPointLayer_, &filter);
  for (Item* currentItem : pickedItems) {
    auto* trace = dynamic_cast<model::items::Trace*>(currentItem);
    if (!trace->split(*keepPoint_).empty()) return true;
  }
  return false;
}

PolylinePtr TraceTightener::smoothenEndCornersAtTrace2(PolylineTrace* trace) {
  if (trace == nullptr || !trace->isOnTheBoard()) return nullptr;
  PolylinePtr result = smoothenStartCornerAtTrace(*trace);
  if (!result) {
    result = smoothenEndCornerAtTrace(*trace);
    if (result && board.changedArea) {
      board.changedArea->join(result->cornerApprox(result->cornerCount() - 1), currentLayer);
    }
  } else if (board.changedArea) {
    board.changedArea->join(result->cornerApprox(0), currentLayer);
  }
  if (result) {
    contactPins = trace->touchingPinsAtEndCorners();
    result = skipSegmentsOfLength0(result);
  }
  return result;
}

PolylinePtr TraceTightener::avoidAcidTraps(const PolylinePtr& polyline) {
  // Java returns early ("if (true) return polyline;"): the spring-over code after it is dead.
  return polyline;
}

}  // namespace freerouting::board::optimize
