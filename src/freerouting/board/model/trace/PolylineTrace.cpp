// Port of app.freerouting.board.model.trace.PolylineTrace together with the package-private
// helpers PolylineTraceGeometry, PolylineTraceNormalization and PolylineTraceSearchTreeAdapter.
//
// Java serialization is not ported. The net-49/net-94 trace logging is kept where it only needs
// plain messages; the structured FRLogger.trace(method, op, ...) call of split() is omitted.
// "board instanceof RoutingBoard" goes through the BasicBoard hooks asRoutingBoard(),
// normalizeClipShape() and joinChangedArea().

#include "freerouting/FastCast.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/optimize/TraceTightener.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>
#include <cfloat>
#include <exception>
#include <numbers>

namespace freerouting::board::model::trace {

using namespace geometry::planar;
using datastructures::Signum;
using items::ConductionArea;
using items::DrillItem;
using items::Item;
using items::ItemSet;
using items::Pin;
using items::pointEquals;
using logger = freerouting::logger::FRLogger;

namespace {

constexpr int MAX_NORMALIZATION_DEPTH = 16;

std::string pointString(const PointPtr& p) { return p ? p->toString() : "null"; }

bool isDebugNet(const std::vector<int>& netNumbers, int net) {
  return !netNumbers.empty() && netNumbers[0] == net;
}

void traceContacts(const ItemSet& contacts) {
  for (Item* c : contacts) {
    std::string msg = "  contact id=" + std::to_string(c->getId()) + ", type=" + c->className() +
                      ", fixed=" + structure::toString(c->getFixedState());
    if (auto* t = dynamic_cast<items::Trace*>(c)) {
      msg += ", first=" + pointString(t->firstCorner()) + ", last=" + pointString(t->lastCorner());
    }
    logger::trace(msg);
  }
}

void notifyObserversChanged(facade::BasicBoard* board, Item& item) {
  if (board->communication && board->communication->observers) {
    board->communication->observers->notifyChanged(item);
  }
}

}  // namespace

PolylineTrace::PolylineTrace(PolylinePtr polyline, int layer, int halfWidth,
                             std::vector<int> netNumbers, int clearanceClassIndex, int id,
                             int groupId, FixedState fixedState, facade::BasicBoard* board)
    : Trace(layer, halfWidth, std::move(netNumbers), clearanceClassIndex, id, groupId, fixedState,
            board),
      lines_(std::move(polyline)) {
  if (lines_->lines.size() < 3) logger::warn("PolylineTrace: polyline.lines.length >= 3 expected");
}

items::ItemPtr PolylineTrace::copy(int id) const {
  std::vector<int> currentNetNumbers;
  for (int i = 0; i < netCount(); i++) currentNetNumbers.push_back(getNetNumber(i));
  return std::make_shared<PolylineTrace>(lines_, getLayer(), getHalfWidth(),
                                         std::move(currentNetNumbers), clearanceClassIndex(), id,
                                         getComponentId(), getFixedState(), board);
}

// --- PolylineTraceGeometry -------------------------------------------------------------------

PointPtr PolylineTrace::firstCorner() const { return lines_->corner(0); }

PointPtr PolylineTrace::lastCorner() const {
  return lines_->corner(static_cast<int>(lines_->lines.size()) - 2);
}

int PolylineTrace::cornerCount() const { return static_cast<int>(lines_->lines.size()) - 1; }

double PolylineTrace::getLength() const { return lines_->lengthApprox(); }

IntBoxPtr PolylineTrace::boundingBox() const { return lines_->boundingBox()->offset(getHalfWidth()); }

int PolylineTrace::tileShapeCount() const {
  return std::max(static_cast<int>(lines_->lines.size()) - 2, 0);
}

bool PolylineTrace::contains(const Point& point) const {
  if (point.isInfinite()) return false;
  PointPtr first = firstCorner();
  PointPtr last = lastCorner();
  if ((first && point.equals(*first)) || (last && point.equals(*last))) return true;
  if (!point.isContainedIn(*boundingBox())) return false;
  return lines_ && lines_->contains(point);
}

bool PolylineTrace::centreLineContains(const Point& point) const {
  if (!lines_) return false;
  const std::vector<LinePtr>& segmentLines = lines_->lines;
  for (size_t i = 1; i + 1 < segmentLines.size(); i++) {
    if (segmentLines[i]->sideOf(point) != Side::COLLINEAR) continue;
    Side fromStart = segmentLines[i - 1]->sideOf(point);
    Side fromEnd = segmentLines[i + 1]->sideOf(point);
    int ii = static_cast<int>(i);
    if ((fromStart == Side::COLLINEAR ||
         fromStart == segmentLines[i - 1]->sideOf(*lines_->corner(ii))) &&
        (fromEnd == Side::COLLINEAR ||
         fromEnd == segmentLines[i + 1]->sideOf(*lines_->corner(ii - 1)))) {
      return true;
    }
  }
  return false;
}

Item::TileShapes PolylineTrace::calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) {
  return searchTree.calculateTreeShapes(*this);
}

void PolylineTrace::translateBy(const Vector& vector) {
  lines_ = lines_->translateBy(vector);
  clearDerivedData();
}

void PolylineTrace::turn90Degree(int factor, const IntPoint& pole) {
  lines_ = lines_->turn90Degree(factor, pole);
  clearDerivedData();
}

void PolylineTrace::rotateApprox(double angleInDegree, const FloatPoint& pole) {
  // Like Java: no clearDerivedData here.
  lines_ = lines_->rotateApprox(angleInDegree * std::numbers::pi / 180.0, pole);
}

void PolylineTrace::changePlacementSide(const IntPoint& pole) {
  lines_ = lines_->mirrorVertical(pole);
  if (board != nullptr) setLayer(board->getLayerCount() - getLayer() - 1);
  clearDerivedData();
}

TileShapePtr PolylineTrace::getTraceConnectionShape(const searchtree::ShapeSearchTree& tree,
                                                    int index) {
  (void)tree;
  if (index < 0 || index >= tileShapeCount()) {
    logger::warn("PolylineTrace.get_trace_connection_shape index out of range");
    return nullptr;
  }
  LineSegment currentLineSegment(*lines_, index + 1);
  return currentLineSegment.toSimplex()->simplify();
}

// --- PolylineTraceSearchTreeAdapter ----------------------------------------------------------

bool PolylineTrace::hasDefaultEntries(PolylineTrace& first, PolylineTrace& second) {
  searchtree::ShapeSearchTree& defaultTree = first.board->searchTreeManager->getDefaultTree();
  return first.getSearchTreeEntries(defaultTree) != nullptr &&
         second.getSearchTreeEntries(defaultTree) != nullptr;
}

void PolylineTrace::replaceGeometry(PolylineTrace& trace, const PolylinePtr& newPolyline) {
  trace.board->searchTreeManager->remove(trace);
  trace.clearSearchTreeEntries();
  trace.setPolyline(newPolyline);
  trace.clearDerivedData();
  trace.board->searchTreeManager->insert(trace);
  trace.board->incrementRevision();
}

// --- combine ---------------------------------------------------------------------------------

bool PolylineTrace::combine() {
  bool somethingChanged = false;
  while (isOnTheBoard() && (combineAtStart(true) || combineAtEnd(true))) {
    somethingChanged = true;
    notifyObserversChanged(board, *this);
    board->additionalUpdateAfterChange(*this);
  }
  return somethingChanged;
}

namespace {

std::vector<LinePtr> orientedLines(const PolylineTrace& trace, bool reverseOrder) {
  const std::vector<LinePtr>& src = trace.polyline()->lines;
  if (!reverseOrder) return src;
  std::vector<LinePtr> result(src.size());
  for (size_t i = 0; i < src.size(); i++) result[i] = src[src.size() - 1 - i]->opposite();
  return result;
}

void removeConductionAreas(ItemSet& contacts) {
  for (auto it = contacts.begin(); it != contacts.end();) {
    if (dynamic_cast<ConductionArea*>(*it) != nullptr) {
      it = contacts.erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace

bool PolylineTrace::combineAtStart(bool ignoreAreas) {
  bool debugNet49 = isDebugNet(netNumbers, 49);
  PointPtr startCorner = firstCorner();
  ItemSet contacts = getNormalContacts(startCorner, false);
  if (ignoreAreas) removeConductionAreas(contacts);
  if (debugNet49) {
    logger::trace("compare_trace_combine_at_start_net49 thisId=" + std::to_string(getId()) +
                  ", thisFixed=" + structure::toString(getFixedState()) + ", start=" +
                  pointString(startCorner) + ", contacts=" + std::to_string(contacts.size()));
    traceContacts(contacts);
  }
  if (contacts.size() != 1) return false;
  PolylineTrace* otherTrace = nullptr;
  bool traceFound = false;
  bool reverseOrder = false;
  for (Item* currentObject : contacts) {
    auto* trace = dynamic_cast<PolylineTrace*>(currentObject);
    if (trace == nullptr) continue;
    otherTrace = trace;
    if (otherTrace->getLayer() == getLayer() && otherTrace->netsEqual(*this) &&
        otherTrace->getHalfWidth() == getHalfWidth() &&
        otherTrace->getFixedState() == getFixedState() && !otherTrace->isDeletionForbidden() &&
        !isDeletionForbidden()) {
      if (pointEquals(startCorner, otherTrace->lastCorner())) {
        traceFound = true;
        break;
      } else if (pointEquals(startCorner, otherTrace->firstCorner())) {
        reverseOrder = true;
        traceFound = true;
        break;
      }
    } else if (debugNet49) {
      logger::trace("  combineAtStart REJECTED: layer=" + std::to_string(otherTrace->getLayer()) +
                    "==" + std::to_string(getLayer()) +
                    ", nets=" + (otherTrace->netsEqual(*this) ? "true" : "false") +
                    ", width=" + std::to_string(otherTrace->getHalfWidth()) + "==" +
                    std::to_string(getHalfWidth()) +
                    ", fixed=" + structure::toString(otherTrace->getFixedState()) + "==" +
                    structure::toString(getFixedState()));
    }
  }
  if (!traceFound) return false;
  board->itemList.saveForUndo(shared_from_this());
  const std::vector<LinePtr> thisLines = lines_->lines;
  std::vector<LinePtr> otherLines = orientedLines(*otherTrace, reverseOrder);
  bool skipLine = otherLines[otherLines.size() - 2]->isEqualOrOpposite(*thisLines[1]);
  size_t newLineCount = thisLines.size() + otherLines.size() - 2;
  if (skipLine) --newLineCount;
  std::vector<LinePtr> newLines(otherLines.begin(), otherLines.end() - 1);
  if (skipLine) newLines.pop_back();
  newLines.insert(newLines.end(), thisLines.begin() + 1, thisLines.end());
  PolylinePtr joinedPolyline = Polyline::make(newLines);
  bool hasTreeEntries = hasDefaultEntries(*this, *otherTrace);
  if (joinedPolyline->lines.size() != newLineCount || !hasTreeEntries) {
    replaceGeometry(*this, joinedPolyline);
  } else {
    int toNo = static_cast<int>(otherLines.size());
    if (skipLine) --toNo;
    board->searchTreeManager->mergeEntriesInFront(*otherTrace, *this, *joinedPolyline,
                                                  static_cast<int>(otherLines.size()) - 3, toNo);
    otherTrace->clearSearchTreeEntries();
    lines_ = joinedPolyline;
  }
  if (lines_->lines.size() < 3) board->removeItem(*this);
  board->removeItem(*otherTrace);
  board->joinChangedArea(startCorner->toFloat(), getLayer());
  return true;
}

bool PolylineTrace::combineAtEnd(bool ignoreAreas) {
  bool debugNet49 = isDebugNet(netNumbers, 49);
  PointPtr endCorner = lastCorner();
  ItemSet contacts = getNormalContacts(endCorner, false);
  if (ignoreAreas) removeConductionAreas(contacts);
  if (debugNet49) {
    logger::trace("compare_trace_combine_at_end_net49 thisId=" + std::to_string(getId()) +
                  ", thisFixed=" + structure::toString(getFixedState()) + ", end=" +
                  pointString(endCorner) + ", contacts=" + std::to_string(contacts.size()));
    traceContacts(contacts);
  }
  if (contacts.size() != 1) return false;
  PolylineTrace* otherTrace = nullptr;
  bool traceFound = false;
  bool reverseOrder = false;
  for (Item* currentObject : contacts) {
    auto* trace = dynamic_cast<PolylineTrace*>(currentObject);
    if (trace == nullptr) continue;
    otherTrace = trace;
    if (otherTrace->getLayer() == getLayer() && otherTrace->netsEqual(*this) &&
        otherTrace->getHalfWidth() == getHalfWidth() &&
        otherTrace->getFixedState() == getFixedState() && !otherTrace->isDeletionForbidden() &&
        !isDeletionForbidden()) {
      if (pointEquals(endCorner, otherTrace->firstCorner())) {
        traceFound = true;
        break;
      } else if (pointEquals(endCorner, otherTrace->lastCorner())) {
        reverseOrder = true;
        traceFound = true;
        break;
      }
    }
  }
  if (!traceFound) return false;
  board->itemList.saveForUndo(shared_from_this());
  const std::vector<LinePtr> thisLines = lines_->lines;
  std::vector<LinePtr> otherLines = orientedLines(*otherTrace, reverseOrder);
  bool skipLine = thisLines[thisLines.size() - 2]->isEqualOrOpposite(*otherLines[1]);
  size_t newLineCount = thisLines.size() + otherLines.size() - 2;
  if (skipLine) --newLineCount;
  std::vector<LinePtr> newLines(thisLines.begin(), thisLines.end() - 1);
  if (skipLine) newLines.pop_back();
  newLines.insert(newLines.end(), otherLines.begin() + 1, otherLines.end());
  PolylinePtr joinedPolyline = Polyline::make(newLines);
  bool hasTreeEntries = hasDefaultEntries(*this, *otherTrace);
  if (joinedPolyline->lines.size() != newLineCount || !hasTreeEntries) {
    replaceGeometry(*this, joinedPolyline);
  } else {
    int toNo = static_cast<int>(thisLines.size());
    if (skipLine) --toNo;
    board->searchTreeManager->mergeEntriesAtEnd(*otherTrace, *this, *joinedPolyline,
                                                static_cast<int>(thisLines.size()) - 3, toNo);
    otherTrace->clearSearchTreeEntries();
    lines_ = joinedPolyline;
  }
  if (lines_->lines.size() < 3) board->removeItem(*this);
  board->removeItem(*otherTrace);
  board->joinChangedArea(endCorner->toFloat(), getLayer());
  return true;
}

// --- split -----------------------------------------------------------------------------------

std::list<PolylineTrace*> PolylineTrace::split(const IntOctagon* clipShape) {
  std::list<PolylineTrace*> result;
  if (!netsNormal()) {
    result.push_back(this);
    return result;
  }
  bool ownTraceSplit = false;
  searchtree::ShapeSearchTree& defaultTree = board->searchTreeManager->getDefaultTree();
  for (int i = 0; i < static_cast<int>(lines_->lines.size()) - 2; i++) {
    if (clipShape != nullptr) {
      LineSegment currentSegment(*lines_, i + 1);
      if (!clipShape->intersects(*currentSegment.boundingBox())) continue;
    }
    TileShapePtr currentShape = getTreeShape(defaultTree, i);
    LineSegment currentLineSegment(*lines_, i + 1);
    std::vector<datastructures::ShapeTree::TreeEntry> overlappingTreeEntries;
    defaultTree.overlappingTreeEntries(currentShape.get(), getLayer(), overlappingTreeEntries);
    // Java iterates a LinkedList; after a split of the found trace it appends a fresh query to
    // the same list and restarts the iteration from its beginning.
    size_t it = 0;
    while (it < overlappingTreeEntries.size()) {
      if (!isOnTheBoard()) return result;
      datastructures::ShapeTree::TreeEntry foundEntry = overlappingTreeEntries[it++];
      auto* foundItem = fastCast<Item>(foundEntry.object);
      if (foundItem == nullptr) continue;
      if (foundItem == this) {
        if (foundEntry.shapeIndexInObject >= i - 1 && foundEntry.shapeIndexInObject <= i + 1) {
          continue;
        }
        if (i < foundEntry.shapeIndexInObject) {
          if (lines_->corner(i + 1)->equals(*lines_->corner(foundEntry.shapeIndexInObject))) {
            continue;
          }
        } else {
          if (lines_->corner(foundEntry.shapeIndexInObject + 1)->equals(*lines_->corner(i))) {
            continue;
          }
        }
      }
      if (!foundItem->sharesNet(*this)) continue;
      if (auto* foundTrace = dynamic_cast<PolylineTrace*>(foundItem)) {
        LineSegment foundLineSegment(*foundTrace->lines_, foundEntry.shapeIndexInObject + 1);
        std::vector<LinePtr> intersectingLines = foundLineSegment.intersection(currentLineSegment);
        std::list<PolylineTrace*> splitPieces;
        bool debugNet49 = isDebugNet(netNumbers, 49);
        if (debugNet49 && !intersectingLines.empty()) {
          logger::trace(
              "compare_trace_split_found_trace net=49, this_id=" + std::to_string(getId()) +
              ", this_seg=" + std::to_string(i) + ", this_first=" + pointString(firstCorner()) +
              ", this_last=" + pointString(lastCorner()) + ", found_id=" +
              std::to_string(foundTrace->getId()) + ", found_seg=" +
              std::to_string(foundEntry.shapeIndexInObject) + ", found_first=" +
              pointString(foundTrace->firstCorner()) + ", found_last=" +
              pointString(foundTrace->lastCorner()) +
              ", intersections=" + std::to_string(intersectingLines.size()));
        }
        bool foundTraceSplit = false;
        if (foundTrace != this) {
          for (const LinePtr& intersectingLine : intersectingLines) {
            int lineIndex = foundEntry.shapeIndexInObject + 1;
            std::vector<PolylineTrace*> currentSplitPieces =
                foundTrace->split(lineIndex, intersectingLine);
            if (!currentSplitPieces.empty()) {
              for (int k = 0; k < 2; k++) {
                if (currentSplitPieces[static_cast<size_t>(k)] != nullptr) {
                  foundTraceSplit = true;
                  splitPieces.push_back(currentSplitPieces[static_cast<size_t>(k)]);
                }
              }
              if (foundTraceSplit) {
                defaultTree.overlappingTreeEntries(currentShape.get(), getLayer(),
                                                   overlappingTreeEntries);
                it = 0;
                break;
              }
            }
          }
          if (!foundTraceSplit) splitPieces.push_back(foundTrace);
        }
        intersectingLines = currentLineSegment.intersection(foundLineSegment);
        for (const LinePtr& intersectingLine : intersectingLines) {
          std::vector<PolylineTrace*> currentSplitPieces = split(i + 1, intersectingLine);
          if (!currentSplitPieces.empty()) {
            ownTraceSplit = true;
            if (currentSplitPieces[0] != nullptr) result.splice(result.end(), currentSplitPieces[0]->split(clipShape));
            if (currentSplitPieces[1] != nullptr) result.splice(result.end(), currentSplitPieces[1]->split(clipShape));
            break;
          }
        }
        if (foundTraceSplit || ownTraceSplit) {
          for (int j = 0; j < 2; j++) {
            const std::list<PolylineTrace*>& pieces = j == 0 ? splitPieces : result;
            for (PolylineTrace* currentPiece : pieces) {
              bool debugThis = isDebugNet(netNumbers, 49);
              PointPtr pieceFirst =
                  debugThis && currentPiece->isOnTheBoard() ? currentPiece->firstCorner() : nullptr;
              PointPtr pieceLast =
                  debugThis && currentPiece->isOnTheBoard() ? currentPiece->lastCorner() : nullptr;
              int pieceId = currentPiece->getId();
              bool removedAsCycle = board->removeIfCycle(*currentPiece);
              if (debugThis && removedAsCycle) {
                logger::trace("compare_trace_split_cycle_removed net=49, pass=" +
                              std::to_string(j) + ", piece_id=" + std::to_string(pieceId) +
                              ", piece_first=" + pointString(pieceFirst) +
                              ", piece_last=" + pointString(pieceLast) +
                              ", this_id=" + std::to_string(getId()));
              }
            }
          }
        }
        if (ownTraceSplit) break;
      } else if (auto* currentDrillItem = dynamic_cast<DrillItem*>(foundItem)) {
        PointPtr splitPoint = currentDrillItem->getCenter();
        if (currentLineSegment.contains(*splitPoint)) {
          DirectionPtr splitLineDirection =
              currentLineSegment.getLine()->direction()->turn45Degree(2);
          auto splitLine = std::make_shared<const Line>(splitPoint, *splitLineDirection);
          split(i + 1, splitLine);
        }
      } else if (!isUserFixed()) {
        auto* foundArea = dynamic_cast<ConductionArea*>(foundItem);
        if (foundArea == nullptr) continue;
        bool ignoreAreas = false;
        if (!netNumbers.empty()) {
          rules::Net* currentNet = board->rules->nets.get(netNumbers[0]);
          if (currentNet != nullptr && currentNet->getNetClass() != nullptr) {
            ignoreAreas = currentNet->getNetClass()->getIgnoreCyclesWithAreas();
          }
        }
        if (!ignoreAreas && getStartContacts().count(foundArea) > 0 &&
            getEndContacts().count(foundArea) > 0 && foundArea->joinsEndsOf(*this)) {
          board->removeItem(*this);
          return result;
        }
      }
    }
    if (ownTraceSplit) break;
  }
  if (!ownTraceSplit) result.push_back(this);
  if (result.size() > 1) {
    for (PolylineTrace* currentItem : result) board->additionalUpdateAfterChange(*currentItem);
  }
  return result;
}

std::vector<items::Trace*> PolylineTrace::split(const Point& point) {
  PointPtr pointPtr = point.self();
  for (int i = 0; i < static_cast<int>(lines_->lines.size()) - 2; i++) {
    LineSegment currentLineSegment(*lines_, i + 1);
    LinePtr splitLine = currentLineSegment.splitLine(pointPtr);
    if (splitLine) {
      std::vector<PolylineTrace*> result = split(i + 1, splitLine);
      if (!result.empty()) return std::vector<items::Trace*>(result.begin(), result.end());
    }
  }
  return {};
}

std::vector<PolylineTrace*> PolylineTrace::split(int lineIndex, const LinePtr& newEndLine) {
  if (!isOnTheBoard()) return {};
  if (isDeletionForbidden()) return {};
  std::vector<PolylinePtr> splitPolylines = lines_->split(lineIndex, newEndLine);
  if (splitPolylines.empty()) return {};
  if (splitPolylines.size() != 2) {
    logger::warn("PolylineTrace.split: array of length 2 expected for splitPolylines");
    return {};
  }
  if (splitInsideDrillPadProhibited(lineIndex, *newEndLine)) return {};
  board->removeItem(*this);
  std::vector<PolylineTrace*> result(2);
  result[0] = board->insertTraceWithoutCleaning(splitPolylines[0], getLayer(), getHalfWidth(),
                                                netNumbers, clearanceClassIndex(), getFixedState());
  result[1] = board->insertTraceWithoutCleaning(splitPolylines[1], getLayer(), getHalfWidth(),
                                                netNumbers, clearanceClassIndex(), getFixedState());
  return result;
}

bool PolylineTrace::splitInsideDrillPadProhibited(int lineIndex, const Line& line) {
  if (board == nullptr) return false;
  PointPtr intersection = lines_->lines[static_cast<size_t>(lineIndex)]->intersection(line);
  ItemSet overlapItems = board->pickItems(intersection, getLayer(), nullptr);
  bool padFound = false;
  for (Item* currentItem : overlapItems) {
    if (!currentItem->sharesNet(*this)) continue;
    if (auto* currentDrillItem = dynamic_cast<Pin*>(currentItem)) {
      if (currentDrillItem->getCenter()->equals(*intersection)) return false;
      padFound = true;
    } else if (auto* currentTrace = dynamic_cast<items::Trace*>(currentItem)) {
      // Java operator precedence: (a && b) || c.
      if ((currentTrace != this && currentTrace->firstCorner()->equals(*intersection)) ||
          currentTrace->lastCorner()->equals(*intersection)) {
        return false;
      }
    }
  }
  return padFound;
}

// --- PolylineTraceNormalization --------------------------------------------------------------

bool PolylineTrace::normalize(const IntOctagon* clipShape) { return normalize(*this, clipShape, 0); }

bool PolylineTrace::normalize(PolylineTrace& trace, const IntOctagon* clipShape,
                              int normalizationDepth) {
  if (normalizationDepth > MAX_NORMALIZATION_DEPTH) {
    logger::debug("PolylineTrace.normalize: max normalization depth (" +
                  std::to_string(MAX_NORMALIZATION_DEPTH) + ") reached for trace #" +
                  std::to_string(trace.getId()) + " on net " +
                  std::to_string(trace.netCount() > 0 ? trace.netNumbers[0] : -1) +
                  " — stopping recursion, trace kept as-is.");
    return false;
  }
  bool debugNet49 = isDebugNet(trace.netNumbers, 49) && normalizationDepth == 0;
  bool observersActivated = false;
  facade::BasicBoard* routingBoard = trace.board;
  if (trace.board != nullptr) {
    observersActivated = !routingBoard->observersActive();
    if (observersActivated) routingBoard->startNotifyObservers();
  }
  std::list<PolylineTrace*> splitPieces = trace.split(clipShape);
  bool result = splitPieces.size() != 1;
  if (debugNet49) {
    logger::trace("compare_trace_normalize_net49 depth=" + std::to_string(normalizationDepth) +
                  ", thisId=" + std::to_string(trace.getId()) +
                  ", thisOnBoard=" + (trace.isOnTheBoard() ? "true" : "false") +
                  ", thisFirst=" + pointString(trace.firstCorner()) +
                  ", thisLast=" + pointString(trace.lastCorner()) +
                  ", splitPieces=" + std::to_string(splitPieces.size()));
    for (PolylineTrace* piece : splitPieces) {
      logger::trace("compare_trace_normalize_net49  piece id=" + std::to_string(piece->getId()) +
                    ", onBoard=" + (piece->isOnTheBoard() ? "true" : "false") +
                    ", first=" + pointString(piece->firstCorner()) +
                    ", last=" + pointString(piece->lastCorner()));
    }
  }
  for (PolylineTrace* currentSplitTrace : splitPieces) {
    if (!currentSplitTrace->isOnTheBoard()) continue;
    bool traceCombined = currentSplitTrace->combine();
    if (debugNet49) {
      bool onBoard = currentSplitTrace->isOnTheBoard();
      logger::trace("compare_trace_normalize_net49  after_combine id=" +
                    std::to_string(currentSplitTrace->getId()) +
                    ", onBoard=" + (onBoard ? "true" : "false") +
                    ", combined=" + (traceCombined ? "true" : "false") + ", first=" +
                    (onBoard ? pointString(currentSplitTrace->firstCorner()) : "N/A") +
                    ", last=" + (onBoard ? pointString(currentSplitTrace->lastCorner()) : "N/A"));
    }
    if (currentSplitTrace->cornerCount() == 2 &&
        currentSplitTrace->firstCorner()->equals(*currentSplitTrace->lastCorner())) {
      if (!currentSplitTrace->isDeletionForbidden()) {
        trace.board->removeItem(*currentSplitTrace);
        result = true;
      } else {
        int netNumber = currentSplitTrace->netCount() > 0 ? currentSplitTrace->netNumbers[0] : -1;
        logger::debug("PolylineTrace.normalize: skipping removal of degenerate user-fixed trace #" +
                      std::to_string(currentSplitTrace->getId()) + " on net " +
                      std::to_string(netNumber) + " (first==last corner)");
      }
    } else if (traceCombined) {
      normalize(*currentSplitTrace, clipShape, normalizationDepth + 1);
      result = true;
    }
  }
  if (observersActivated) routingBoard->endNotifyObservers();
  return result;
}

// --- pull tight ------------------------------------------------------------------------------

bool PolylineTrace::pullTight(optimize::TraceTightener& pullTightAlgo) {
  if (!isOnTheBoard()) return false;
  if (isShoveFixed()) return false;
  if (!netsNormal()) return false;
  if (!pullTightAlgo.onlyNetNoArr.empty() && !netsEqual(pullTightAlgo.onlyNetNoArr)) return false;
  if (!netNumbers.empty() && !board->rules->nets.get(netNumbers[0])->getNetClass()->getPullTight()) {
    return false;
  }
  if (hasInteriorContacts()) {
    std::vector<items::Trace*> pieces = splitAtReturningPieces(interiorJunctions());
    if (isOnTheBoard() || pieces.size() <= 1) return false;
    for (items::Trace* piece : pieces) {
      if (piece->isOnTheBoard() && !piece->hasInteriorContacts()) piece->pullTight(pullTightAlgo);
    }
    return true;
  }
  PolylinePtr newLines = pullTightAlgo.pullTight(lines_, getLayer(), getHalfWidth(), netNumbers,
                                                 clearanceClassIndex(), touchingPinsAtEndCorners());
  if (newLines != lines_) {
    change(newLines);
    return true;
  }
  structure::AngleRestriction angleRestriction = board->rules->getTraceAngleRestriction();
  if (angleRestriction != structure::AngleRestriction::NINETY_DEGREE &&
      board->rules->getPinEdgeToTurnDist() > 0) {
    if (swapConnectionToPin(true) || swapConnectionToPin(false) ||
        correctConnectionToPin(true, angleRestriction) ||
        correctConnectionToPin(false, angleRestriction)) {
      pullTight(pullTightAlgo);
      return true;
    }
  }
  return false;
}

bool PolylineTrace::pullTight(bool ownNetOnly, int pullTightAccuracy,
                              datastructures::Stoppable* stoppableThread) {
  facade::RoutingBoard* routingBoard = board->asRoutingBoard();
  if (routingBoard == nullptr) return false;
  std::vector<int> optNetNoArr = ownNetOnly ? netNumbers : std::vector<int>{};
  std::unique_ptr<optimize::TraceTightener> pullTightAlgo = optimize::TraceTightener::getInstance(
      *routingBoard, optNetNoArr, nullptr, pullTightAccuracy, stoppableThread, -1, nullptr, -1);
  return pullTight(*pullTightAlgo);
}

bool PolylineTrace::smoothenEndCornersFork(bool ownNetOnly, int pullTightAccuracy,
                                           datastructures::Stoppable* stoppableThread) {
  facade::RoutingBoard* routingBoard = board->asRoutingBoard();
  if (routingBoard == nullptr) return false;
  std::vector<int> optNetNoArr = ownNetOnly ? netNumbers : std::vector<int>{};
  std::unique_ptr<optimize::TraceTightener> pullTightAlgo = optimize::TraceTightener::getInstance(
      *routingBoard, optNetNoArr, nullptr, pullTightAccuracy, stoppableThread, -1, nullptr, -1);
  return pullTightAlgo->smoothenEndCornersAtTrace(*this);
}

// --- change ----------------------------------------------------------------------------------

void PolylineTrace::change(const PolylinePtr& newPolyline) {
  if (!isOnTheBoard()) {
    lines_ = newPolyline;
    return;
  }
  board->additionalUpdateAfterChange(*this);
  board->itemList.saveForUndo(shared_from_this());
  const std::vector<LinePtr>& newLines = newPolyline->lines;
  const std::vector<LinePtr>& oldLines = lines_->lines;
  // Java compares the Line objects by reference.
  size_t lastIndex = std::min(newLines.size(), oldLines.size());
  size_t indexOfFirstDifferentLine = lastIndex;
  for (size_t i = 0; i < lastIndex; i++) {
    if (newLines[i] != oldLines[i]) {
      indexOfFirstDifferentLine = i;
      break;
    }
  }
  if (indexOfFirstDifferentLine == lastIndex) return;
  int indexOfLastDifferentLine = -1;
  for (size_t i = 1; i <= lastIndex; i++) {
    if (newLines[newLines.size() - i] != oldLines[oldLines.size() - i]) {
      indexOfLastDifferentLine = static_cast<int>(newLines.size() - i);
      break;
    }
  }
  if (indexOfLastDifferentLine < 0) return;
  int keepAtStartCount = std::max(static_cast<int>(indexOfFirstDifferentLine) - 2, 0);
  int keepAtEndCount =
      std::max(static_cast<int>(newLines.size()) - indexOfLastDifferentLine - 3, 0);
  board->searchTreeManager->changeEntries(*this, newPolyline, keepAtStartCount, keepAtEndCount);
  lines_ = newPolyline;
  board->incrementRevision();
  notifyObserversChanged(board, *this);
  IntOctagonPtr clipShape = board->normalizeClipShape(getLayer());
  try {
    normalize(clipShape.get());
  } catch (const std::exception& e) {
    logger::error("Couldn't change the trace, because its normalization failed.", &e);
  }
}

// --- pin connections -------------------------------------------------------------------------

namespace {

Pin* firstPin(const ItemSet& contacts) {
  for (Item* currentContact : contacts) {
    if (auto* pin = dynamic_cast<Pin*>(currentContact)) return pin;
  }
  return nullptr;
}

}  // namespace

bool PolylineTrace::checkConnectionToPin(bool atStart) {
  if (board == nullptr) return true;
  if (cornerCount() < 2) return true;
  Pin* contactPin = firstPin(atStart ? getStartContacts() : getEndContacts());
  if (contactPin == nullptr) return true;
  std::vector<Pin::TraceExitRestriction> traceExitRestrictions =
      contactPin->getTraceExitRestrictions(getLayer());
  if (traceExitRestrictions.empty()) return true;
  PointPtr endCorner;
  PointPtr prevEndCorner;
  if (atStart) {
    endCorner = firstCorner();
    prevEndCorner = lines_->corner(1);
  } else {
    endCorner = lastCorner();
    prevEndCorner = lines_->corner(lines_->cornerCount() - 2);
  }
  DirectionPtr traceEndDirection = Direction::getInstance(*endCorner, *prevEndCorner);
  if (!traceEndDirection) return true;
  const Pin::TraceExitRestriction* matchingExitRestriction = nullptr;
  for (const Pin::TraceExitRestriction& currentExitRestriction : traceExitRestrictions) {
    if (currentExitRestriction.direction->equals(*traceEndDirection)) {
      matchingExitRestriction = &currentExitRestriction;
      break;
    }
  }
  if (matchingExitRestriction == nullptr) return false;
  const double edgeToTurnDist = board->rules->getPinEdgeToTurnDist();
  if (edgeToTurnDist < 0) return false;
  double endLineLength = endCorner->toFloat().distance(prevEndCorner->toFloat());
  double currentClearance =
      board->clearanceValue(clearanceClassIndex(), contactPin->clearanceClassIndex(), getLayer());
  double addWidth = std::max(edgeToTurnDist, currentClearance + 1);
  double preserveLength = matchingExitRestriction->minLength + getHalfWidth() + addWidth;
  return preserveLength <= endLineLength;
}

bool PolylineTrace::correctConnectionToPin(bool atStart,
                                           structure::AngleRestriction angleRestriction) {
  if (checkConnectionToPin(atStart)) return false;
  PolylinePtr tracePolyline = atStart ? polyline() : polyline()->reverse();
  Pin* contactPin = firstPin(atStart ? getStartContacts() : getEndContacts());
  if (contactPin == nullptr) return false;
  std::vector<Pin::TraceExitRestriction> traceExitRestrictions =
      contactPin->getTraceExitRestrictions(getLayer());
  if (traceExitRestrictions.empty()) return false;
  TileShapePtr pinShape = as<TileShape>(contactPin->getShape(getLayer() - contactPin->firstLayer()));
  if (!pinShape) return false;
  const double edgeToTurnDist = board->rules->getPinEdgeToTurnDist();
  if (edgeToTurnDist < 0) return false;
  double currentClearance =
      board->clearanceValue(clearanceClassIndex(), contactPin->clearanceClassIndex(), getLayer());
  double addWidth = std::max(edgeToTurnDist, currentClearance + 1);
  TileShapePtr offsetPinShape = as<TileShape>(pinShape->offset(getHalfWidth() + addWidth));
  if (angleRestriction == structure::AngleRestriction::NINETY_DEGREE || offsetPinShape->isIntBox()) {
    offsetPinShape = offsetPinShape->boundingBox();
  } else if (angleRestriction == structure::AngleRestriction::FORTYFIVE_DEGREE) {
    offsetPinShape = offsetPinShape->boundingOctagon();
  }
  std::vector<std::array<int, 2>> entries = offsetPinShape->entrancePoints(*tracePolyline);
  if (entries.empty()) return false;
  const std::array<int, 2> latestEntryTuple = entries.back();
  FloatPoint traceEntryLocationApprox =
      tracePolyline->lines[static_cast<size_t>(latestEntryTuple[0])]->intersectionApprox(
          *offsetPinShape->borderLine(latestEntryTuple[1]));
  double minExitCornerDistance = DBL_MAX;
  LinePtr nearestPinExitRay;
  int nearestBorderLineNo = -1;
  DirectionPtr pinExitDirection;
  std::optional<FloatPoint> nearestExitCorner;
  const double tolerance = 1;
  PointPtr pinCenter = contactPin->getCenter();
  for (const Pin::TraceExitRestriction& currentExitRestriction : traceExitRestrictions) {
    int currentIntersectingBorderLineNo =
        offsetPinShape->intersectingBorderLineNo(pinCenter, *currentExitRestriction.direction);
    auto currentPinExitRay = std::make_shared<const Line>(pinCenter, *currentExitRestriction.direction);
    FloatPoint currentExitCorner = currentPinExitRay->intersectionApprox(
        *offsetPinShape->borderLine(currentIntersectingBorderLineNo));
    double currentExitCornerDistance = currentExitCorner.distanceSquare(traceEntryLocationApprox);
    bool newNearestCornerFound = false;
    if (currentExitCornerDistance + tolerance < minExitCornerDistance) {
      newNearestCornerFound = true;
    } else if (currentExitCornerDistance < minExitCornerDistance + tolerance) {
      for (int i = 1; i < tracePolyline->cornerCount(); i++) {
        FloatPoint currentTraceCorner = tracePolyline->cornerApprox(i);
        double currentTraceCornerDistance = currentTraceCorner.distanceSquare(currentExitCorner);
        double oldTraceCornerDistance = currentTraceCorner.distanceSquare(*nearestExitCorner);
        if (currentTraceCornerDistance + tolerance < oldTraceCornerDistance) {
          newNearestCornerFound = true;
          break;
        } else if (currentTraceCornerDistance > oldTraceCornerDistance + tolerance) {
          break;
        }
      }
    }
    if (newNearestCornerFound) {
      minExitCornerDistance = currentExitCornerDistance;
      nearestPinExitRay = currentPinExitRay;
      nearestBorderLineNo = currentIntersectingBorderLineNo;
      pinExitDirection = currentExitRestriction.direction;
      nearestExitCorner = currentExitCorner;
    }
  }
  std::vector<LinePtr> currentLines;
  int cornerCount = offsetPinShape->borderLineCount();
  int clockWiseSideDiff = (nearestBorderLineNo - latestEntryTuple[1] + cornerCount) % cornerCount;
  int counterClockWiseSideDiff =
      (latestEntryTuple[1] - nearestBorderLineNo + cornerCount) % cornerCount;
  int currentBorderLineNo = nearestBorderLineNo;
  if (counterClockWiseSideDiff <= clockWiseSideDiff) {
    currentLines.resize(static_cast<size_t>(counterClockWiseSideDiff + 3));
    for (int i = 0; i <= counterClockWiseSideDiff; i++) {
      currentLines[static_cast<size_t>(i + 1)] = offsetPinShape->borderLine(currentBorderLineNo);
      currentBorderLineNo = (currentBorderLineNo + 1) % cornerCount;
    }
  } else {
    currentLines.resize(static_cast<size_t>(clockWiseSideDiff + 3));
    for (int i = 0; i <= clockWiseSideDiff; i++) {
      currentLines[static_cast<size_t>(i + 1)] = offsetPinShape->borderLine(currentBorderLineNo);
      currentBorderLineNo = (currentBorderLineNo - 1 + cornerCount) % cornerCount;
    }
  }
  currentLines.front() = nearestPinExitRay;
  currentLines.back() = tracePolyline->lines[static_cast<size_t>(latestEntryTuple[0])];
  PolylinePtr borderPolyline = Polyline::make(currentLines);
  if (!board->checkPolylineTrace(borderPolyline, getLayer(), getHalfWidth(), netNumbers,
                                 clearanceClassIndex())) {
    return false;
  }
  std::vector<LinePtr> cutLines;
  cutLines.push_back(currentLines[currentLines.size() - 2]);
  cutLines.insert(cutLines.end(), tracePolyline->lines.begin() + latestEntryTuple[0],
                  tracePolyline->lines.end());
  PolylinePtr cutPolyline = Polyline::make(cutLines);
  PolylinePtr changedPolyline;
  if (cutPolyline->firstCorner()->equals(*cutPolyline->lastCorner())) {
    changedPolyline = borderPolyline;
  } else {
    changedPolyline = borderPolyline->combine(cutPolyline);
  }
  if (!atStart) changedPolyline = changedPolyline->reverse();
  change(changedPolyline);
  std::vector<LinePtr> exitLines{
      std::make_shared<const Line>(pinCenter, *pinExitDirection->turn45Degree(2)),
      nearestPinExitRay, offsetPinShape->borderLine(nearestBorderLineNo)};
  PolylinePtr exitLineSegment = Polyline::make(exitLines);
  board->insertTrace(exitLineSegment, getLayer(), getHalfWidth(), netNumbers, clearanceClassIndex(),
                     FixedState::SHOVE_FIXED);
  return true;
}

bool PolylineTrace::swapConnectionToPin(bool atStart) {
  PolylinePtr tracePolyline = atStart ? polyline() : polyline()->reverse();
  ItemSet contactList = atStart ? getStartContacts() : getEndContacts();
  if (contactList.size() != 1) return false;
  Item* currentContact = *contactList.begin();
  auto* contactTrace = dynamic_cast<PolylineTrace*>(currentContact);
  if (!(currentContact->getFixedState() == FixedState::SHOVE_FIXED && contactTrace != nullptr)) {
    return false;
  }
  PolylinePtr contactPolyline = contactTrace->polyline();
  if (!contactPolyline->lastCorner()->equals(*tracePolyline->firstCorner())) return false;
  const LinePtr& contactLastLine = contactPolyline->lines[contactPolyline->lines.size() - 2];
  const LinePtr& firstLine = tracePolyline->lines[1];
  bool checkSwap =
      contactLastLine->direction()->projection(*firstLine->direction()) == Signum::NEGATIVE;
  if (!checkSwap) {
    double halfWidth = getHalfWidth();
    if (tracePolyline->lines.size() > 3 &&
        tracePolyline->cornerApprox(0).distanceSquare(tracePolyline->cornerApprox(1)) <=
            halfWidth * halfWidth) {
      checkSwap = contactLastLine->direction()->projection(*tracePolyline->lines[2]->direction()) ==
                  Signum::NEGATIVE;
    }
  }
  if (!checkSwap) return false;
  Pin* contactPin = firstPin(contactTrace->getStartContacts());
  if (contactPin == nullptr) return false;
  PolylinePtr combinedPolyline = contactPolyline->combine(tracePolyline);
  DirectionPtr nearestPinExitDirection =
      contactPin->calcNearestExitRestrictionDirection(*combinedPolyline, getHalfWidth(), getLayer());
  if (!nearestPinExitDirection ||
      nearestPinExitDirection->equals(*contactPolyline->lines[1]->direction())) {
    return false;
  }
  contactTrace->setFixedState(getFixedState());
  combine();
  return true;
}

}  // namespace freerouting::board::model::trace
