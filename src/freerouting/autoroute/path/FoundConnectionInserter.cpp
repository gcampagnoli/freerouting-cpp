// Port of app.freerouting.autoroute.path.FoundConnectionInserter

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/path/FoundConnectionInserter.hpp"

#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/board/actions/ForcedViaInserter.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <deque>

namespace freerouting::autoroute::path {

using board::actions::ForcedViaInserter;
using board::actions::ItemSelectionFilter;
using board::model::items::ConductionArea;
using board::model::items::DrillItem;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using board::model::trace::PolylineTrace;
using maze::AutorouteControl;
namespace planar = geometry::planar;
using planar::FloatPoint;
using planar::IntPoint;
using planar::IntPointPtr;
using planar::Point;
using planar::PointPtr;
using planar::Polyline;
using planar::PolylinePtr;
using logger = freerouting::logger::FRLogger;

namespace {

std::string formatPoint(const PointPtr& point) {
  if (point == nullptr) {
    return "null";
  }
  if (auto intPoint = planar::as<IntPoint>(point)) {
    return "(" + std::to_string(intPoint->x) + "," + std::to_string(intPoint->y) + ")";
  }
  return point->toString();
}

template <class C>
bool containsAll(const ItemSet& set, const C& items) {
  return std::all_of(items.begin(), items.end(), [&set](Item* item) { return set.count(item) > 0; });
}

}  // namespace

std::unique_ptr<FoundConnectionInserter> FoundConnectionInserter::getInstance(const FoundConnectionLocator& connection,
                                                                              board::facade::RoutingBoard& board,
                                                                              AutorouteControl& ctrl) {
  if (!connection.connectionItems) {
    return nullptr;
  }
  std::vector<PlannedConnection::Segment> segments;
  segments.reserve(connection.connectionItems->size());
  for (const auto& item : *connection.connectionItems) {
    segments.push_back(PlannedConnection::Segment{item.corners, item.layer});
  }
  return insertSegments(board, ctrl, connection.startItem, connection.targetItem, connection.startLayer,
                        connection.targetLayer, segments);
}

std::unique_ptr<FoundConnectionInserter> FoundConnectionInserter::insertSegments(
    board::facade::RoutingBoard& board, AutorouteControl& ctrl, Item* startItem, Item* targetItem, int startLayer,
    int targetLayer, const std::vector<PlannedConnection::Segment>& segments) {
  if (!isContinuousPlan(segments, board.getLayerCount()) || startLayer < 0 || startLayer >= board.getLayerCount() ||
      targetLayer < 0 || targetLayer >= board.getLayerCount()) {
    return nullptr;
  }
  std::unique_ptr<FoundConnectionInserter> newInstance(new FoundConnectionInserter(board, ctrl));
  const PlannedConnection::Segment& lastSegment = segments.back();
  std::optional<TerminalAnchor> startAnchor =
      newInstance->captureTerminal(startItem, lastSegment.corners.back(), startLayer, false);
  std::optional<TerminalAnchor> targetAnchor =
      newInstance->captureTerminal(targetItem, segments.front().corners.front(), targetLayer, ctrl.isFanout);
  if (!startAnchor || !targetAnchor) {
    return nullptr;
  }
  int currentLayer = targetLayer;
  for (const PlannedConnection::Segment& currentNewItem : segments) {
    if (!newInstance->insertVia(currentNewItem.corners[0], currentLayer, currentNewItem.layer)) {
      return nullptr;
    }
    currentLayer = currentNewItem.layer;
    if (!newInstance->insertTrace(currentNewItem)) {
      return nullptr;
    }
  }
  if (!newInstance->insertVia(newInstance->lastCorner_, currentLayer, startLayer)) {
    return nullptr;
  }
  if (auto* toTrace = dynamic_cast<PolylineTrace*>(targetItem)) {
    if (!board.connectToTrace(newInstance->firstCorner_, *toTrace,
                              ctrl.traceHalfWidth[static_cast<size_t>(targetLayer)], ctrl.traceClearanceClassIndex)) {
      return nullptr;
    }
  }
  if (auto* toTrace = dynamic_cast<PolylineTrace*>(startItem)) {
    if (!board.connectToTrace(newInstance->lastCorner_, *toTrace,
                              ctrl.traceHalfWidth[static_cast<size_t>(startLayer)], ctrl.traceClearanceClassIndex)) {
      return nullptr;
    }
  }
  for (const PlannedConnection::Segment& segment : segments) {
    newInstance->removeTraceStubs(segment);
  }
  board.normalizeTraces(ctrl.netNumber);
  if (!newInstance->connectsTerminals(*startAnchor, *targetAnchor)) {
    return nullptr;
  }
  return newInstance;
}

PointPtr FoundConnectionInserter::insertSegment(const PointPtr& fromCorner, const PointPtr& toCorner, int halfWidth,
                                                int layer, const std::vector<int>& netNumbers) {
  return board_.insertForcedTraceSegment(fromCorner, toCorner, halfWidth, layer, netNumbers,
                                         ctrl_.traceClearanceClassIndex, ctrl_.maxShoveTraceRecursionDepth,
                                         ctrl_.maxShoveViaRecursionDepth, ctrl_.maxSpringOverRecursionDepth, INT_MAX,
                                         ctrl_.pullTightAccuracy, true, nullptr);
}

bool FoundConnectionInserter::insertTrace(const PlannedConnection::Segment& trace) {
  if (trace.corners.size() == 1) {
    if (firstCorner_ == nullptr) {
      firstCorner_ = trace.corners[0];
    }
    lastCorner_ = trace.corners[0];
    return true;
  }
  const double savedEdgeToTurnDist = board_.rules->getPinEdgeToTurnDist();
  board_.rules->setPinEdgeToTurnDist(-1);
  Pin* startPin = nullptr;
  Pin* endPin = nullptr;
  if (ctrl_.withNeckdown) {
    ItemSelectionFilter itemFilter{ItemSelectionFilter::SelectableChoices::PINS};
    PointPtr currentEndCorner = trace.corners[0];
    for (int i = 0; i < 2; i++) {
      ItemSet pickedItems = board_.pickItems(currentEndCorner, trace.layer, &itemFilter);
      for (Item* currentItem : pickedItems) {
        auto* currentPin = dynamic_cast<Pin*>(currentItem);
        if (currentPin == nullptr) {
          throw std::runtime_error("FoundConnectionInserter: ClassCastException, Pin expected");
        }
        if (currentPin->containsNet(ctrl_.netNumber) && currentPin->getCenter()->equals(*currentEndCorner)) {
          if (i == 0) {
            startPin = currentPin;
          } else {
            endPin = currentPin;
          }
        }
      }
      currentEndCorner = trace.corners.back();
    }
  }
  const std::vector<int> netNumbers{ctrl_.netNumber};
  const int cornerCount = static_cast<int>(trace.corners.size());
  int fromCornerNo = 0;
  bool result = true;
  for (int i = 1; i < cornerCount; i++) {
    std::vector<PointPtr> currentCornerArr(trace.corners.begin() + fromCornerNo, trace.corners.begin() + i + 1);
    PolylinePtr insertPolyline = Polyline::make(currentCornerArr);
    PointPtr okPoint = board_.insertForcedTracePolyline(
        insertPolyline, ctrl_.traceHalfWidth[static_cast<size_t>(trace.layer)], trace.layer, netNumbers,
        ctrl_.traceClearanceClassIndex, ctrl_.maxShoveTraceRecursionDepth, ctrl_.maxShoveViaRecursionDepth,
        ctrl_.maxSpringOverRecursionDepth, INT_MAX, ctrl_.pullTightAccuracy, true, nullptr);
    const PointPtr polylineFirst = insertPolyline->firstCorner();
    const PointPtr polylineLast = insertPolyline->lastCorner();
    bool neckdownInserted = false;
    bool microNeckdownInserted = false;
    if (okPoint != nullptr && okPoint != polylineLast && ctrl_.withNeckdown && currentCornerArr.size() == 2) {
      neckdownInserted = insertNeckdown(okPoint, currentCornerArr[1], trace.layer, startPin, endPin);
    }
    if (!neckdownInserted && okPoint != polylineLast && ctrl_.withNeckdown && currentCornerArr.size() == 2) {
      microNeckdownInserted =
          insertFanoutMicroNeckdown(okPoint, currentCornerArr[1], trace.layer, netNumbers, startPin, endPin);
    }
    if (okPoint == polylineLast || neckdownInserted || microNeckdownInserted) {
      fromCornerNo = i;
    } else if (okPoint == polylineFirst && i != cornerCount - 1) {
      if (fromCornerNo > 0) {
        if (currentCornerArr.size() < 3) {
          --fromCornerNo;
        }
      }
      if (logger::isTraceEnabled()) {
        logger::trace("FoundConnectionInserter: violation corrected");
      }
    } else {
      logger::debug("FoundConnectionInserter: insert trace failed for net #" + std::to_string(ctrl_.netNumber) +
                    " at corner " + std::to_string(i) + "/" + std::to_string(cornerCount - 1) + " on layer " +
                    std::to_string(trace.layer) + ", trace width: " +
                    std::to_string(ctrl_.traceHalfWidth[static_cast<size_t>(trace.layer)]) +
                    ", from corner: " + std::to_string(fromCornerNo) +
                    ", okPoint: " + (okPoint != nullptr ? okPoint->toString() : std::string("null")) +
                    ", target: " + formatPoint(polylineLast));
      result = false;
      break;
    }
  }
  board_.rules->setPinEdgeToTurnDist(savedEdgeToTurnDist);
  if (firstCorner_ == nullptr) {
    firstCorner_ = trace.corners[0];
  }
  lastCorner_ = trace.corners.back();
  return result;
}

void FoundConnectionInserter::removeTraceStubs(const PlannedConnection::Segment& trace) {
  const std::vector<int> netNumbers{ctrl_.netNumber};
  for (size_t i = 0; i + 1 < trace.corners.size(); i++) {
    Trace* traceStub = board_.getTraceTail(trace.corners[i], trace.layer, netNumbers);
    if (traceStub != nullptr) {
      board_.removeItem(*traceStub);
    }
  }
}

bool FoundConnectionInserter::isContinuousPlan(const std::vector<PlannedConnection::Segment>& segments,
                                               int layerCount) {
  if (segments.empty()) {
    return false;
  }
  IntPointPtr previousEnd;
  for (const PlannedConnection::Segment& segment : segments) {
    if (segment.corners.empty() || segment.layer < 0 || segment.layer >= layerCount) {
      return false;
    }
    for (const IntPointPtr& corner : segment.corners) {
      if (corner == nullptr) {
        return false;
      }
    }
    if (previousEnd != nullptr && !previousEnd->equals(*segment.corners[0])) {
      return false;
    }
    previousEnd = segment.corners.back();
  }
  return true;
}

std::optional<FoundConnectionInserter::TerminalAnchor> FoundConnectionInserter::captureTerminal(
    Item* item, const IntPointPtr& endpoint, int layer, bool fanoutEnd) {
  if (item == nullptr) {
    if (fanoutEnd) {
      return TerminalAnchor{ItemSet{}, endpoint, layer, true};
    }
    return std::nullopt;
  }
  if (!item->isOnTheBoard() || !item->containsNet(ctrl_.netNumber) || !item->isOnLayer(layer)) {
    return std::nullopt;
  }
  PointPtr anchor = endpoint;
  auto* trace = dynamic_cast<PolylineTrace*>(item);
  if (trace != nullptr && !trace->contains(*endpoint)) {
    std::optional<planar::LineSegment> projection = trace->polyline()->projectionLine(endpoint);
    if (!projection) {
      return std::nullopt;
    }
    anchor = projection->endPoint();
  } else if (auto* drill = dynamic_cast<DrillItem*>(item)) {
    anchor = drill->getCenter();
  }
  return TerminalAnchor{terminalComponent(item), anchor, layer, false};
}

ItemSet FoundConnectionInserter::resolveTerminal(const TerminalAnchor& anchor) {
  ItemSet live;
  for (Item* item : anchor.component) {
    if (item->isOnTheBoard() && item->containsNet(ctrl_.netNumber)) {
      live.insert(item);
    }
  }
  if (!live.empty()) {
    return live;
  }
  for (auto* object : board_.overlappingObjects(*planar::TileShape::getInstance(*anchor.point), anchor.layer)) {
    auto* item = fastCast<Item>(object);
    if (item == nullptr || !item->containsNet(ctrl_.netNumber)) {
      continue;
    }
    if (anchor.fanoutEnd) {
      auto* via = dynamic_cast<Via*>(item);
      if (via != nullptr && via->getCenter()->equals(*anchor.point)) {
        live.insert(item);
      }
      continue;
    }
    auto* trace = dynamic_cast<Trace*>(item);
    if (trace != nullptr && trace->contains(*anchor.point)) {
      live.insert(item);
      continue;
    }
    auto* drill = dynamic_cast<DrillItem*>(item);
    if (drill != nullptr && drill->getCenter()->equals(*anchor.point)) {
      live.insert(item);
      continue;
    }
    auto* area = dynamic_cast<ConductionArea*>(item);
    if (area != nullptr && area->getArea()->contains(*anchor.point)) {
      live.insert(item);
    }
  }
  return live;
}

bool FoundConnectionInserter::connectsTerminals(const TerminalAnchor& start, const TerminalAnchor& target) {
  ItemSet starts = resolveTerminal(start);
  ItemSet targets = resolveTerminal(target);
  if (starts.empty() || targets.empty()) {
    return false;
  }
  ItemSet reached = terminalComponent(*starts.begin());
  return containsAll(reached, starts) && containsAll(reached, targets);
}

ItemSet FoundConnectionInserter::terminalComponent(Item* start) {
  ItemSet visited;
  std::deque<Item*> pending;
  pending.push_back(start);
  visited.insert(start);
  while (!pending.empty()) {
    Item* item = pending.front();
    pending.pop_front();
    for (Item* contact : item->getNormalContacts()) {
      if (contact->isOnTheBoard() && contact->containsNet(ctrl_.netNumber) && visited.insert(contact).second) {
        pending.push_back(contact);
      }
    }
  }
  return visited;
}

bool FoundConnectionInserter::insertFanoutMicroNeckdown(const PointPtr& okPoint, const PointPtr& targetPoint,
                                                        int layer, const std::vector<int>& netNumbers, Pin* startPin,
                                                        Pin* endPin) {
  PointPtr fromPoint = okPoint != nullptr ? okPoint : targetPoint;
  if (fromPoint == nullptr || targetPoint == nullptr || fromPoint->equals(*targetPoint)) {
    return false;
  }
  if (!reachesNeckdownZone(*fromPoint, *targetPoint, layer, startPin) &&
      !reachesNeckdownZone(*fromPoint, *targetPoint, layer, endPin)) {
    return false;
  }
  const int baseHalfWidth = ctrl_.traceHalfWidth[static_cast<size_t>(layer)];
  // Java LinkedHashSet<Integer>: insertion order, no duplicates.
  std::vector<int> candidateHalfWidths;
  auto addCandidate = [&candidateHalfWidths](int value) {
    if (std::find(candidateHalfWidths.begin(), candidateHalfWidths.end(), value) == candidateHalfWidths.end()) {
      candidateHalfWidths.push_back(value);
    }
  };
  if (startPin != nullptr && startPin->isOnLayer(layer)) {
    addCandidate(startPin->getTraceNeckdownHalfwidth(layer));
  }
  if (endPin != nullptr && endPin->isOnLayer(layer)) {
    addCandidate(endPin->getTraceNeckdownHalfwidth(layer));
  }
  const int minHalfWidth = AutorouteControl::neckHalfWidth(board_, *ctrl_.settings);
  for (int pctHalfWidth :
       {std::max(1, (baseHalfWidth * 3) / 4), std::max(1, (baseHalfWidth * 3) / 5), std::max(1, baseHalfWidth / 2)}) {
    if (pctHalfWidth >= minHalfWidth) {
      addCandidate(pctHalfWidth);
    }
  }
  for (int candidateHalfWidth : candidateHalfWidths) {
    if (candidateHalfWidth <= 0 || candidateHalfWidth >= baseHalfWidth) {
      continue;
    }
    board_.generateSnapshot();
    PointPtr candidateOkPoint = board_.insertForcedTraceSegment(
        fromPoint, targetPoint, candidateHalfWidth, layer, netNumbers, ctrl_.traceClearanceClassIndex,
        ctrl_.maxShoveTraceRecursionDepth, ctrl_.maxShoveViaRecursionDepth, ctrl_.maxSpringOverRecursionDepth, INT_MAX,
        ctrl_.pullTightAccuracy, true, nullptr);
    if (candidateOkPoint == targetPoint) {
      board_.popSnapshot();
      return true;
    }
    board_.undo(nullptr);
  }
  return false;
}

bool FoundConnectionInserter::reachesNeckdownZone(const Point& a, const Point& b, int layer, Pin* pin) {
  if (pin == nullptr || !pin->isOnLayer(layer)) {
    return false;
  }
  FloatPoint pinCenter = pin->getCenter()->toFloat();
  double zone = pinNeckDownDistance(*pin, layer);
  return pinCenter.distance(a.toFloat()) < zone || pinCenter.distance(b.toFloat()) < zone;
}

double FoundConnectionInserter::pinNeckDownDistance(Pin& pin, int layer) {
  double clearance =
      board_.rules->clearanceMatrix.getValue(ctrl_.traceClearanceClassIndex, pin.clearanceClassIndex(), layer, true);
  return 2 * (0.5 * pin.getMaxWidth(layer) + clearance);
}

bool FoundConnectionInserter::insertNeckdown(const PointPtr& fromCorner, const PointPtr& toCorner, int layer,
                                             Pin* startPin, Pin* endPin) {
  if (startPin != nullptr) {
    PointPtr okPoint = tryNeckDown(toCorner, fromCorner, layer, *startPin, true);
    if (okPoint == fromCorner) {
      return true;
    }
  }
  if (endPin != nullptr) {
    PointPtr okPoint = tryNeckDown(fromCorner, toCorner, layer, *endPin, false);
    return okPoint == toCorner;
  }
  return false;
}

PointPtr FoundConnectionInserter::tryNeckDown(const PointPtr& fromCorner, const PointPtr& toCorner, int layer, Pin& pin,
                                              bool /*atStart*/) {
  if (!pin.isOnLayer(layer)) {
    return nullptr;
  }
  FloatPoint pinCenter = pin.getCenter()->toFloat();
  if (pinCenter.distance(toCorner->toFloat()) >= pinNeckDownDistance(pin, layer)) {
    return nullptr;
  }
  const int neckDownHalfwidth = pin.getTraceNeckdownHalfwidth(layer);
  const int traceHalfWidth = ctrl_.traceHalfWidth[static_cast<size_t>(layer)];
  if (neckDownHalfwidth >= traceHalfWidth) {
    return nullptr;
  }
  const FloatPoint floatFromCorner = fromCorner->toFloat();
  const FloatPoint floatToCorner = toCorner->toFloat();
  constexpr int tolerance = 2;
  const std::vector<int> netNumbers{ctrl_.netNumber};
  double okLength = board_.checkTraceSegment(fromCorner, toCorner, layer, netNumbers, traceHalfWidth,
                                             ctrl_.traceClearanceClassIndex, true);
  if (okLength >= INT_MAX) {
    return fromCorner;
  }
  okLength -= tolerance;
  PointPtr neckDownEndPoint;
  if (okLength <= tolerance) {
    neckDownEndPoint = fromCorner;
  } else {
    FloatPoint floatNeckDownEndPoint = floatFromCorner.changeLength(floatToCorner, okLength);
    neckDownEndPoint = floatNeckDownEndPoint.round();
    bool horizontalFirst = std::abs(floatFromCorner.x - floatNeckDownEndPoint.x) >=
                           std::abs(floatFromCorner.y - floatNeckDownEndPoint.y);
    PointPtr addCorner = FoundConnectionLocator::calculateAdditionalCorner(
                             floatFromCorner, floatNeckDownEndPoint, horizontalFirst,
                             board_.rules->getTraceAngleRestriction())
                             .round();
    PointPtr currentOkPoint = insertSegment(fromCorner, addCorner, traceHalfWidth, layer, netNumbers);
    if (currentOkPoint != addCorner) {
      return fromCorner;
    }
    currentOkPoint = insertSegment(addCorner, neckDownEndPoint, traceHalfWidth, layer, netNumbers);
    if (currentOkPoint != neckDownEndPoint) {
      return fromCorner;
    }
    addCorner = FoundConnectionLocator::calculateAdditionalCorner(floatNeckDownEndPoint, floatToCorner,
                                                                        !horizontalFirst,
                                                                        board_.rules->getTraceAngleRestriction())
                    .round();
    if (!addCorner->equals(*toCorner)) {
      currentOkPoint = insertSegment(neckDownEndPoint, addCorner, traceHalfWidth, layer, netNumbers);
      if (currentOkPoint != addCorner) {
        return fromCorner;
      }
      neckDownEndPoint = addCorner;
    }
  }
  return insertSegment(neckDownEndPoint, toCorner, neckDownHalfwidth, layer, netNumbers);
}

bool FoundConnectionInserter::insertVia(const PointPtr& location, int inputFromLayer, int inputToLayer) {
  if (inputFromLayer == inputToLayer) {
    return true;
  }
  const int fromLayer = std::min(inputFromLayer, inputToLayer);
  const int toLayer = std::max(inputFromLayer, inputToLayer);
  const std::vector<int> netNumbers{ctrl_.netNumber};
  const rules::ViaInfo* viaInfo = nullptr;
  bool foundSuitableSpan = false;
  for (int i = 0; i < ctrl_.viaRule->viaCount(); i++) {
    const rules::ViaInfo& currentViaInfo = *ctrl_.viaRule->getVia(i);
    const core::library::Padstack* currentViaPadstack = currentViaInfo.getPadstack();
    if (currentViaPadstack->fromLayer() > fromLayer || currentViaPadstack->toLayer() < toLayer) {
      continue;
    }
    foundSuitableSpan = true;
    if (ForcedViaInserter::check(currentViaInfo, location, netNumbers, ctrl_.maxShoveTraceRecursionDepth,
                                 ctrl_.maxShoveViaRecursionDepth, board_, &ctrl_.traceHalfWidth,
                                 ctrl_.traceClearanceClassIndex, ctrl_.viaAttachAllowed(currentViaInfo)) &&
        ctrl_.viaHoleAllowed(board_, currentViaInfo, location, netNumbers)) {
      viaInfo = &currentViaInfo;
      break;
    }
  }
  if (viaInfo == nullptr) {
    if (!foundSuitableSpan) {
      logger::debug("FoundConnectionInserter: via mask not found for net #" + std::to_string(ctrl_.netNumber) +
                    " covering layers " + std::to_string(fromLayer) + " to " + std::to_string(toLayer));
    } else {
      logger::debug("FoundConnectionInserter: via placement blocked by clearance/shove limits for net #" +
                    std::to_string(ctrl_.netNumber));
    }
    return false;
  }
  if (!ForcedViaInserter::insert(*viaInfo, location, netNumbers, ctrl_.traceClearanceClassIndex, ctrl_.traceHalfWidth,
                                 ctrl_.maxShoveTraceRecursionDepth, ctrl_.maxShoveViaRecursionDepth, board_,
                                 ctrl_.viaAttachAllowed(*viaInfo))) {
    logger::debug("FoundConnectionInserter: forced via failed for net #" + std::to_string(ctrl_.netNumber));
    return false;
  }
  return true;
}

}  // namespace freerouting::autoroute::path
