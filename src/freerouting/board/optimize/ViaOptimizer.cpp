// Port of app.freerouting.board.optimize.ViaOptimizer

#include "freerouting/board/optimize/ViaOptimizer.hpp"

#include "freerouting/board/actions/DrillItemMover.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/ViaMoveHistory.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <climits>
#include <cmath>

namespace freerouting::board::optimize {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;
using actions::DrillItemMover;
using actions::ItemSelectionFilter;
using autoroute::maze::ExpansionCostFactor;
using facade::RoutingBoard;
using model::items::ConductionArea;
using model::items::Item;
using model::items::Via;
using model::structure::AngleRestriction;
using model::trace::PolylineTrace;

namespace {

bool isWithinTolerance(const PointPtr& p1, const PointPtr& p2, int tolerance) {
  if (!p1 || !p2) return false;
  FloatPoint fp1 = p1->toFloat();
  FloatPoint fp2 = p2->toFloat();
  double dx = std::abs(fp1.x - fp2.x);
  double dy = std::abs(fp1.y - fp2.y);
  return (dx + dy) <= tolerance;
}

void pullTightTracesAt(RoutingBoard& board, const PointPtr& location, int layer, int accuracy) {
  ItemSelectionFilter filter{ItemSelectionFilter::SelectableChoices::TRACES};
  for (Item* currentItem : board.pickItems(location, layer, &filter)) {
    dynamic_cast<PolylineTrace*>(currentItem)->pullTight(true, accuracy, nullptr);
  }
}

/// Tries to move via towards toLocation; the trace on traceLayer is checked. nullptr if no move.
PointPtr repositionVia(RoutingBoard& board, Via& via, const IntPointPtr& toLocation,
                       int traceHalfWidth, int traceLayer, int traceClClass) {
  PointPtr fromLocation = via.getCenter();
  if (fromLocation->equals(*toLocation)) return nullptr;
  double okLength = board.checkTraceSegment(fromLocation, toLocation, traceLayer, via.netNumbers,
                                            traceHalfWidth, traceClClass, false);
  if (okLength <= 0) return nullptr;
  FloatPoint floatFromLocation = fromLocation->toFloat();
  FloatPoint floatToLocation = toLocation->toFloat();
  FloatPoint newFloatToLocation;
  if (okLength >= INT_MAX) {
    newFloatToLocation = floatToLocation;
  } else {
    newFloatToLocation = floatFromLocation.changeLength(floatToLocation, okLength);
  }
  PointPtr newToLocation = newFloatToLocation.round();
  if (newToLocation->equals(*fromLocation)) return nullptr;
  VectorPtr delta = newToLocation->differenceBy(*fromLocation);
  bool checkOk = DrillItemMover::check(via, *delta, 0, 0, nullptr, board, nullptr);
  if (checkOk) return newToLocation;
  const double minLength = 0.3 * traceHalfWidth + 1;
  okLength = std::min(okLength, floatFromLocation.distance(floatToLocation));
  double currentLength = okLength / 2;
  okLength = 0;
  PointPtr result;
  while (currentLength >= minLength) {
    PointPtr checkPoint = floatFromLocation.changeLength(floatToLocation, okLength + currentLength).round();
    delta = checkPoint->differenceBy(*fromLocation);
    if (DrillItemMover::check(via, *delta, 0, 0, nullptr, board, nullptr)) {
      okLength += currentLength;
      result = checkPoint;
    }
    currentLength /= 2;
  }
  return result;
}

/// Checks moving via to toLocation with a trace from there to connectLocation.
bool repositionVia(RoutingBoard& board, Via& via, const IntPointPtr& toLocation,
                   int traceHalfWidth1, int traceLayer1, int traceClClass1,
                   const IntPointPtr& connectLocation, int traceHalfWidth2, int traceLayer2,
                   int traceClClass2) {
  PointPtr fromLocation = via.getCenter();
  if (fromLocation->equals(*toLocation)) {
    logger::trace("OptViaAlgo.reposition_via: fromLocation equal toLocation");
    return false;
  }
  VectorPtr delta = toLocation->differenceBy(*fromLocation);
  if (board.rules->getTraceAngleRestriction() == AngleRestriction::NONE &&
      delta->lengthApprox() <= 1.5) {
    return false;
  }
  const std::vector<int>& netNumbers = via.netNumbers;
  double okLength = board.checkTraceSegment(fromLocation, toLocation, traceLayer1, netNumbers,
                                            traceHalfWidth1, traceClClass1, false);
  if (okLength < INT_MAX) return false;
  okLength = board.checkTraceSegment(toLocation, connectLocation, traceLayer2, netNumbers,
                                     traceHalfWidth2, traceClClass2, false);
  if (okLength < INT_MAX) return false;
  return DrillItemMover::check(via, *delta, 0, 0, nullptr, board, nullptr);
}

PointPtr repositionVia(RoutingBoard& board, Via& via, int firstTraceHalfWidth,
                       int firstTraceClClass, int firstTraceLayer,
                       const ExpansionCostFactor& firstTraceCosts,
                       const PointPtr& firstTraceFromCorner, int secondTraceHalfWidth,
                       int secondTraceClClass, int secondTraceLayer,
                       const ExpansionCostFactor& secondTraceCosts,
                       const PointPtr& secondTraceFromCorner) {
  PointPtr viaLocation = via.getCenter();
  VectorPtr firstDelta = firstTraceFromCorner->differenceBy(*viaLocation);
  VectorPtr secondDelta = secondTraceFromCorner->differenceBy(*viaLocation);
  double scalarProduct = firstDelta->scalarProduct(*secondDelta);
  FloatPoint floatViaLocation = viaLocation->toFloat();
  FloatPoint floatFirstTraceFromCorner = firstTraceFromCorner->toFloat();
  FloatPoint floatSecondTraceFromCorner = secondTraceFromCorner->toFloat();
  double firstTraceFromCornerDistance = floatViaLocation.distance(floatFirstTraceFromCorner);
  double secondTraceFromCornerDistance = floatViaLocation.distance(floatSecondTraceFromCorner);
  IntPointPtr roundedFirstTraceFromCorner = floatFirstTraceFromCorner.round();
  IntPointPtr roundedSecondTraceFromCorner = floatSecondTraceFromCorner.round();
  if (viaLocation->sideOf(*firstTraceFromCorner, *secondTraceFromCorner) == Side::COLLINEAR &&
      scalarProduct > 0) {
    if (secondTraceFromCornerDistance < firstTraceFromCornerDistance) {
      return repositionVia(board, via, roundedSecondTraceFromCorner, firstTraceHalfWidth,
                           firstTraceLayer, firstTraceClClass);
    }
    return repositionVia(board, via, roundedFirstTraceFromCorner, secondTraceHalfWidth,
                         secondTraceLayer, secondTraceClClass);
  }
  PointPtr result;
  double currentWeightedDistance1 = floatViaLocation.weightedDistance(
      floatFirstTraceFromCorner, firstTraceCosts.horizontal, firstTraceCosts.vertical);
  double currentWeightedDistance2 = floatViaLocation.weightedDistance(
      floatFirstTraceFromCorner, secondTraceCosts.horizontal, secondTraceCosts.vertical);
  if (currentWeightedDistance1 > currentWeightedDistance2) {
    result = repositionVia(board, via, roundedFirstTraceFromCorner, secondTraceHalfWidth,
                           secondTraceLayer, secondTraceClClass);
    if (result) return result;
  }
  currentWeightedDistance1 = floatViaLocation.weightedDistance(
      floatSecondTraceFromCorner, secondTraceCosts.horizontal, secondTraceCosts.vertical);
  currentWeightedDistance2 = floatViaLocation.weightedDistance(
      floatSecondTraceFromCorner, firstTraceCosts.horizontal, firstTraceCosts.vertical);
  if (currentWeightedDistance1 > currentWeightedDistance2) {
    result = repositionVia(board, via, roundedSecondTraceFromCorner, firstTraceHalfWidth,
                           firstTraceLayer, firstTraceClClass);
    if (result) return result;
  }
  if (scalarProduct > 0 &&
      board.rules->getTraceAngleRestriction() != AngleRestriction::NINETY_DEGREE) {
    IntPointPtr toPoint1;
    IntPointPtr toPoint2;
    FloatPoint floatToPoint1;
    FloatPoint floatToPoint2;
    if (firstTraceFromCornerDistance < secondTraceFromCornerDistance) {
      toPoint1 = roundedFirstTraceFromCorner;
      floatToPoint1 = floatFirstTraceFromCorner;
      floatToPoint2 =
          floatViaLocation.changeLength(floatSecondTraceFromCorner, firstTraceFromCornerDistance);
      toPoint2 = floatToPoint2.round();
    } else {
      floatToPoint1 =
          floatViaLocation.changeLength(floatFirstTraceFromCorner, secondTraceFromCornerDistance);
      toPoint1 = floatToPoint1.round();
      toPoint2 = roundedSecondTraceFromCorner;
      floatToPoint2 = floatSecondTraceFromCorner;
    }
    currentWeightedDistance1 = floatToPoint1.weightedDistance(
        floatToPoint2, firstTraceCosts.horizontal, firstTraceCosts.vertical);
    currentWeightedDistance2 = floatToPoint1.weightedDistance(
        floatToPoint2, secondTraceCosts.horizontal, secondTraceCosts.vertical);
    if (currentWeightedDistance1 > currentWeightedDistance2) {
      result = repositionVia(board, via, toPoint1, secondTraceHalfWidth, secondTraceLayer,
                             secondTraceClClass);
      if (!result) {
        result = repositionVia(board, via, toPoint2, firstTraceHalfWidth, firstTraceLayer,
                               firstTraceClClass);
      }
    } else {
      result = repositionVia(board, via, toPoint2, firstTraceHalfWidth, firstTraceLayer,
                             firstTraceClClass);
      if (!result) {
        result = repositionVia(board, via, toPoint1, secondTraceHalfWidth, secondTraceLayer,
                               secondTraceClClass);
      }
    }
    if (result) return result;
  }
  if (!firstDelta->isOrthogonal()) {
    FloatPoint floatCheckLocation(floatViaLocation.x, floatFirstTraceFromCorner.y);
    currentWeightedDistance1 = floatViaLocation.weightedDistance(
        floatFirstTraceFromCorner, firstTraceCosts.horizontal, firstTraceCosts.vertical);
    currentWeightedDistance2 = floatViaLocation.weightedDistance(
        floatCheckLocation, secondTraceCosts.horizontal, secondTraceCosts.vertical);
    double currentWeightedDistance3 = floatCheckLocation.weightedDistance(
        floatFirstTraceFromCorner, firstTraceCosts.horizontal, firstTraceCosts.vertical);
    if (currentWeightedDistance1 > currentWeightedDistance2 + currentWeightedDistance3) {
      IntPointPtr checkLocation = floatCheckLocation.round();
      if (repositionVia(board, via, checkLocation, secondTraceHalfWidth, secondTraceLayer,
                        secondTraceClClass, roundedFirstTraceFromCorner, firstTraceHalfWidth,
                        firstTraceLayer, firstTraceClClass)) {
        return checkLocation;
      }
    }
    floatCheckLocation = FloatPoint(floatFirstTraceFromCorner.x, floatViaLocation.y);
    currentWeightedDistance2 = floatViaLocation.weightedDistance(
        floatCheckLocation, secondTraceCosts.horizontal, secondTraceCosts.vertical);
    currentWeightedDistance3 = floatCheckLocation.weightedDistance(
        floatFirstTraceFromCorner, firstTraceCosts.horizontal, firstTraceCosts.vertical);
    if (currentWeightedDistance1 > currentWeightedDistance2 + currentWeightedDistance3) {
      IntPointPtr checkLocation = floatCheckLocation.round();
      if (repositionVia(board, via, checkLocation, secondTraceHalfWidth, secondTraceLayer,
                        secondTraceClClass, roundedFirstTraceFromCorner, firstTraceHalfWidth,
                        firstTraceLayer, firstTraceClClass)) {
        return checkLocation;
      }
    }
  }
  if (!secondDelta->isOrthogonal()) {
    FloatPoint floatCheckLocation(floatViaLocation.x, floatSecondTraceFromCorner.y);
    currentWeightedDistance1 = floatViaLocation.weightedDistance(
        floatSecondTraceFromCorner, secondTraceCosts.horizontal, secondTraceCosts.vertical);
    currentWeightedDistance2 = floatViaLocation.weightedDistance(
        floatCheckLocation, firstTraceCosts.horizontal, firstTraceCosts.vertical);
    double currentWeightedDistance3 = floatCheckLocation.weightedDistance(
        floatSecondTraceFromCorner, secondTraceCosts.horizontal, secondTraceCosts.vertical);
    if (currentWeightedDistance1 > currentWeightedDistance2 + currentWeightedDistance3) {
      IntPointPtr checkLocation = floatCheckLocation.round();
      if (repositionVia(board, via, checkLocation, firstTraceHalfWidth, firstTraceLayer,
                        firstTraceClClass, roundedSecondTraceFromCorner, secondTraceHalfWidth,
                        secondTraceLayer, secondTraceClClass)) {
        return checkLocation;
      }
    }
    floatCheckLocation = FloatPoint(floatSecondTraceFromCorner.x, floatViaLocation.y);
    currentWeightedDistance2 = floatViaLocation.weightedDistance(
        floatCheckLocation, firstTraceCosts.horizontal, firstTraceCosts.vertical);
    currentWeightedDistance3 = floatCheckLocation.weightedDistance(
        floatSecondTraceFromCorner, secondTraceCosts.horizontal, secondTraceCosts.vertical);
    if (currentWeightedDistance1 > currentWeightedDistance2 + currentWeightedDistance3) {
      IntPointPtr checkLocation = floatCheckLocation.round();
      if (repositionVia(board, via, checkLocation, firstTraceHalfWidth, firstTraceLayer,
                        firstTraceClClass, roundedSecondTraceFromCorner, secondTraceHalfWidth,
                        secondTraceLayer, secondTraceClClass)) {
        return checkLocation;
      }
    }
  }
  return nullptr;
}

bool optPlaneOrFanoutVia(RoutingBoard& board, Via& via, int tracePullTightAccuracy,
                         int maxRecursionDepth) {
  if (maxRecursionDepth <= 0) {
    logger::debug("OptViaAlgo.opt_plane_or_fanout_via: probably endless loop");
    return false;
  }
  model::items::ItemSet contactList = via.getNormalContacts();
  if (contactList.empty()) return false;
  ConductionArea* contactPlane = nullptr;
  PolylineTrace* contactTrace = nullptr;
  for (Item* currentContact : contactList) {
    auto* area = dynamic_cast<ConductionArea*>(currentContact);
    auto* trace = dynamic_cast<PolylineTrace*>(currentContact);
    if (area != nullptr && !area->isFractured()) {
      if (contactPlane != nullptr) return false;
      contactPlane = area;
    } else if (trace != nullptr) {
      if (currentContact->isShoveFixed() || contactTrace != nullptr) return false;
      contactTrace = trace;
    } else {
      return false;
    }
  }
  if (contactTrace == nullptr) return false;
  PointPtr viaCenter = via.getCenter();
  int tolerance = static_cast<int>(via.minWidth() / 2) + 1;
  bool atFirstCorner;
  if (isWithinTolerance(contactTrace->firstCorner(), viaCenter, tolerance)) {
    atFirstCorner = true;
  } else if (isWithinTolerance(contactTrace->lastCorner(), viaCenter, tolerance)) {
    atFirstCorner = false;
  } else {
    return false;
  }
  PolylinePtr tracePolyline = contactTrace->polyline();
  PointPtr checkCorner = atFirstCorner ? tracePolyline->corner(1)
                                       : tracePolyline->corner(tracePolyline->cornerCount() - 2);
  IntPointPtr roundedCheckCorner = checkCorner->toFloat().round();
  int traceHalfWidth = contactTrace->getHalfWidth();
  int traceLayer = contactTrace->getLayer();
  int traceClClassNo = contactTrace->clearanceClassIndex();
  PointPtr newViaLocation =
      repositionVia(board, via, roundedCheckCorner, traceHalfWidth, traceLayer, traceClClassNo);
  if (!newViaLocation && tracePolyline->cornerCount() >= 3) {
    PointPtr prevCorner = atFirstCorner ? tracePolyline->corner(2)
                                        : tracePolyline->corner(tracePolyline->cornerCount() - 3);
    FloatPoint floatCheckCorner = checkCorner->toFloat();
    FloatPoint floatViaCenter = viaCenter->toFloat();
    FloatPoint floatPrevCorner = prevCorner->toFloat();
    if (floatCheckCorner.scalarProduct(floatViaCenter, floatPrevCorner) != 0) {
      FloatLine currentLine(floatCheckCorner, floatPrevCorner);
      PointPtr projection = currentLine.perpendicularProjection(floatViaCenter).round();
      VectorPtr diffVector = projection->differenceBy(*viaCenter);
      bool projectionOk = true;
      AngleRestriction angleRestriction = board.rules->getTraceAngleRestriction();
      if (projection->equals(*viaCenter) ||
          (angleRestriction == AngleRestriction::NINETY_DEGREE && !diffVector->isOrthogonal()) ||
          (angleRestriction == AngleRestriction::FORTYFIVE_DEGREE &&
           !diffVector->isMultipleOf45Degree())) {
        projectionOk = false;
      }
      if (projectionOk) {
        if (DrillItemMover::check(via, *diffVector, 0, 0, nullptr, board, nullptr)) {
          double okLength = board.checkTraceSegment(viaCenter, projection, traceLayer,
                                                    via.netNumbers, traceHalfWidth,
                                                    traceClClassNo, false);
          if (okLength >= INT_MAX) newViaLocation = projection;
        }
      }
    }
  }
  if (!newViaLocation || newViaLocation->equals(*viaCenter)) return false;
  if (contactPlane != nullptr) {
    ItemSelectionFilter filter{ItemSelectionFilter::SelectableChoices::CONDUCTION};
    model::items::ItemSet pickedItems =
        board.pickItems(newViaLocation, contactPlane->getLayer(), &filter);
    bool contactOk = false;
    for (Item* currentItem : pickedItems) {
      if (currentItem == contactPlane) {
        contactOk = true;
        break;
      }
    }
    if (!contactOk) return false;
  }
  VectorPtr diffVector = newViaLocation->differenceBy(*viaCenter);
  if (!DrillItemMover::insert(via, *diffVector, 9, 9, nullptr, board)) {
    logger::warn("OptViaAlgo.opt_plane_or_fanout_via: move via failed");
    return false;
  }
  pullTightTracesAt(board, newViaLocation, contactTrace->getLayer(), tracePullTightAccuracy);
  if (newViaLocation->equals(*checkCorner)) {
    optPlaneOrFanoutVia(board, via, tracePullTightAccuracy, maxRecursionDepth - 1);
  }
  return true;
}

}  // namespace

bool ViaOptimizer::optViaLocation(RoutingBoard& board, Via& via, const CostFactors* traceCosts,
                                  int tracePullTightAccuracy, int maxRecursionDepth) {
  ViaMoveHistory history;
  return optViaLocation(board, via, traceCosts, tracePullTightAccuracy, maxRecursionDepth, history);
}

bool ViaOptimizer::optViaLocation(RoutingBoard& board, Via& via, const CostFactors* traceCosts,
                                  int tracePullTightAccuracy, int maxRecursionDepth,
                                  ViaMoveHistory& history) {
  if (via.isShoveFixed()) return false;
  if (maxRecursionDepth <= 0) {
    logger::debug("OptViaAlgo.opt_via_location: probably endless loop");
    return false;
  }
  model::items::ItemSet contacts = via.getNormalContacts();
  bool isPlaneOrFanoutVia = contacts.size() == 1;
  PolylineTrace* firstTrace = nullptr;
  PolylineTrace* secondTrace = nullptr;
  if (!isPlaneOrFanoutVia) {
    if (contacts.size() != 2) return false;
    auto it = contacts.begin();
    for (PolylineTrace** slot : {&firstTrace, &secondTrace}) {
      Item* currentItem = *it++;
      auto* trace = dynamic_cast<PolylineTrace*>(currentItem);
      if (currentItem->isShoveFixed() || trace == nullptr) {
        auto* area = dynamic_cast<ConductionArea*>(currentItem);
        if (area != nullptr && !area->isFractured()) {
          isPlaneOrFanoutVia = true;
        } else {
          return false;
        }
      } else {
        *slot = trace;
      }
    }
  }
  if (isPlaneOrFanoutVia) {
    return optPlaneOrFanoutVia(board, via, tracePullTightAccuracy, maxRecursionDepth);
  }
  PointPtr viaCenter = via.getCenter();
  int firstLayer = firstTrace->getLayer();
  int secondLayer = secondTrace->getLayer();
  PointPtr firstTraceFromCorner;
  PointPtr secondTraceFromCorner;
  int tolerance = static_cast<int>(via.minWidth() / 2) + 1;
  if (isWithinTolerance(firstTrace->firstCorner(), viaCenter, tolerance)) {
    firstTraceFromCorner = firstTrace->polyline()->corner(1);
  } else if (isWithinTolerance(firstTrace->lastCorner(), viaCenter, tolerance)) {
    firstTraceFromCorner = firstTrace->polyline()->corner(firstTrace->polyline()->cornerCount() - 2);
  } else {
    return false;
  }
  if (isWithinTolerance(secondTrace->firstCorner(), viaCenter, tolerance)) {
    secondTraceFromCorner = secondTrace->polyline()->corner(1);
  } else if (isWithinTolerance(secondTrace->lastCorner(), viaCenter, tolerance)) {
    secondTraceFromCorner =
        secondTrace->polyline()->corner(secondTrace->polyline()->cornerCount() - 2);
  } else {
    return false;
  }
  ExpansionCostFactor firstLayerTraceCosts{1, 1};
  ExpansionCostFactor secondLayerTraceCosts{1, 1};
  if (traceCosts != nullptr) {
    firstLayerTraceCosts = traceCosts->at(static_cast<size_t>(firstLayer));
    secondLayerTraceCosts = traceCosts->at(static_cast<size_t>(secondLayer));
  }
  PointPtr newLocation = repositionVia(
      board, via, firstTrace->getHalfWidth(), firstTrace->clearanceClassIndex(),
      firstTrace->getLayer(), firstLayerTraceCosts, firstTraceFromCorner,
      secondTrace->getHalfWidth(), secondTrace->clearanceClassIndex(), secondTrace->getLayer(),
      secondLayerTraceCosts, secondTraceFromCorner);
  if (!newLocation || newLocation->equals(*viaCenter)) return false;
  if (!history.allowsMove(via, *viaCenter, *newLocation, tracePullTightAccuracy)) return false;
  VectorPtr delta = newLocation->differenceBy(*viaCenter);
  if (!DrillItemMover::insert(via, *delta, 9, 9, nullptr, board)) {
    logger::warn("OptViaAlgo.opt_via_location: move via failed");
    return false;
  }
  history.recordMove(via, *viaCenter, *newLocation, tracePullTightAccuracy);
  pullTightTracesAt(board, newLocation, firstTrace->getLayer(), tracePullTightAccuracy);
  pullTightTracesAt(board, newLocation, secondTrace->getLayer(), tracePullTightAccuracy);
  ItemSelectionFilter filter{ItemSelectionFilter::SelectableChoices::VIAS};
  model::items::ItemSet pickedItems = board.pickItems(newLocation, firstTrace->getLayer(), &filter);
  for (Item* currentItem : pickedItems) {
    optViaLocation(board, *dynamic_cast<Via*>(currentItem), traceCosts, tracePullTightAccuracy,
                   maxRecursionDepth - 1, history);
    break;
  }
  return true;
}

}  // namespace freerouting::board::optimize
