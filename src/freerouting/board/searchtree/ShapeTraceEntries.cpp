// Port of app.freerouting.board.searchtree.ShapeTraceEntries

#include "freerouting/board/searchtree/ShapeTraceEntries.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::board::searchtree {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;
using model::items::Via;
using model::structure::FixedState;
using model::structure::ShapeEntrySide;

ShapeTraceEntries::ShapeTraceEntries(TileShapePtr shape, int layer, std::vector<int> ownNetNos,
                                     int clearanceClassIndex, const ShapeEntrySide* fromSide,
                                     facade::RoutingBoard& board)
    : shape_(std::move(shape)),
      layer_(layer),
      ownNetNos_(std::move(ownNetNos)),
      clearanceClassIndex_(clearanceClassIndex),
      board_(board) {
  if (fromSide != nullptr) fromSide_ = *fromSide;
}

void ShapeTraceEntries::cutoutTrace(PolylineTrace& trace, const ConvexShape& shape,
                                    int clearanceClassIndex) {
  if (!trace.isOnTheBoard()) {
    logger::warn("ShapeTraceEntries.cutout_trace : trace is deleted");
    return;
  }
  ConvexShapePtr offsetShape;
  facade::BasicBoard* board = trace.board;
  const ShapeSearchTree& searchTree = board->searchTreeManager->getDefaultTree();
  if (searchTree.isClearanceCompensationUsed()) {
    double currentOffset =
        trace.getCompensatedHalfWidth(searchTree) +
        searchTree.additionalClearance(clearanceClassIndex, trace.clearanceClassIndex(),
                                       trace.getLayer()) +
        c_offset_add;
    offsetShape = shape.offset(currentOffset);
  } else {
    double clOffset =
        board->clearanceValue(trace.clearanceClassIndex(), clearanceClassIndex, trace.getLayer()) +
        c_offset_add;
    offsetShape = shape.offset(trace.getHalfWidth());
    offsetShape = offsetShape->offset(clOffset);
  }
  PolylinePtr traceLines = trace.polyline();
  std::vector<PolylinePtr> pieces = offsetShape->cutout(*traceLines);
  if (pieces.size() == 1 && pieces[0] == traceLines) return;
  if (pieces.size() == 2 && offsetShape->isOutside(*pieces[0]->firstCorner()) &&
      offsetShape->isOutside(*pieces[1]->lastCorner())) {
    fastCutoutTrace(trace, pieces[0], pieces[1]);
  } else {
    board->removeItem(trace);
    for (const PolylinePtr& piece : pieces) {
      board->insertTraceWithoutCleaning(piece, trace.getLayer(), trace.getHalfWidth(),
                                        trace.netNumbers, trace.clearanceClassIndex(),
                                        FixedState::UNFIXED);
    }
  }
}

void ShapeTraceEntries::fastCutoutTrace(PolylineTrace& trace, const PolylinePtr& startPiece,
                                        const PolylinePtr& endPiece) {
  facade::BasicBoard* board = trace.board;
  board->additionalUpdateAfterChange(trace);
  board->itemList.saveForUndo(trace.shared_from_this());
  auto startTrace = std::make_shared<PolylineTrace>(startPiece, trace.getLayer(),
                                                    trace.getHalfWidth(), trace.netNumbers,
                                                    trace.clearanceClassIndex(), 0, 0,
                                                    FixedState::UNFIXED, board);
  startTrace->board = board;
  board->itemList.insert(startTrace);
  startTrace->setOnTheBoard(true);
  auto endTrace = std::make_shared<PolylineTrace>(endPiece, trace.getLayer(), trace.getHalfWidth(),
                                                  trace.netNumbers, trace.clearanceClassIndex(),
                                                  0, 0, FixedState::UNFIXED, board);
  endTrace->board = board;
  board->itemList.insert(endTrace);
  endTrace->setOnTheBoard(true);
  board->searchTreeManager->reuseEntriesAfterCutout(trace, *startTrace, *endTrace);
  board->removeItem(trace);
  if (board->communication && board->communication->observers) {
    board->communication->observers->notifyNew(*startTrace);
    board->communication->observers->notifyNew(*endTrace);
  }
}

bool ShapeTraceEntries::netNosEqual(const std::vector<int>& netNos1,
                                    const std::vector<int>& netNos2) {
  if (netNos1.size() != netNos2.size()) return false;
  for (int currentNetNo1 : netNos1) {
    bool netNoFound = false;
    for (int currentNetNo2 : netNos2) {
      if (currentNetNo1 == currentNetNo2) {
        netNoFound = true;
        break;
      }
    }
    if (!netNoFound) return false;
  }
  return true;
}

bool ShapeTraceEntries::storeItems(const model::items::ItemSet& itemList, bool isPadCheck,
                                   bool copperSharingAllowed) {
  return storeItems(itemList, isPadCheck, copperSharingAllowed, false);
}

bool ShapeTraceEntries::storeItems(const model::items::ItemSet& itemList, bool isPadCheck,
                                   bool copperSharingAllowed, bool holeOnly) {
  for (Item* currentItem : itemList) {
    if ((!isPadCheck && dynamic_cast<model::items::ViaObstacleArea*>(currentItem) != nullptr) ||
        dynamic_cast<model::items::ComponentObstacleArea*>(currentItem) != nullptr ||
        (isPadCheck && dynamic_cast<model::items::WireObstacleArea*>(currentItem) != nullptr)) {
      continue;
    }
    bool containsOwnNet = currentItem->sharesNetNo(ownNetNos_);
    if (auto* area = dynamic_cast<model::items::ConductionArea*>(currentItem);
        area != nullptr && (containsOwnNet || !area->getIsObstacle())) {
      continue;
    }
    if (auto* outline = dynamic_cast<model::structure::BoardOutline*>(currentItem);
        outline != nullptr &&
        !(isPadCheck ? outline->blocksNets(ownNetNos_)
                     : outline->blocksTraceAt(*shape_, layer_, ownNetNos_, clearanceClassIndex_))) {
      continue;
    }
    if (currentItem->isShoveFixed() && !containsOwnNet) {
      foundObstacle_ = currentItem;
      return false;
    }
    auto* ownPin = dynamic_cast<model::items::Pin*>(currentItem);
    if (auto* via = dynamic_cast<Via*>(currentItem)) {
      if (!containsOwnNet) shoveViaList.push_back(via);
    } else if (isPadCheck && containsOwnNet && ownPin != nullptr) {
      bool mayOverlap =
          holeOnly || (ownPin->drillAllowed() && (copperSharingAllowed || ownPin->viaMayAttach()));
      if (!mayOverlap && overlapsCopper(*ownPin)) {
        foundObstacle_ = currentItem;
        return false;
      }
    } else if (auto* currentTrace = dynamic_cast<PolylineTrace*>(currentItem)) {
      if (!storeTrace(*currentTrace)) return false;
    } else {
      if (containsOwnNet) {
        if (!copperSharingAllowed) {
          foundObstacle_ = currentItem;
          return false;
        }
        if (isPadCheck && !(ownPin != nullptr && ownPin->drillAllowed())) {
          foundObstacle_ = currentItem;
          return false;
        }
      } else {
        foundObstacle_ = currentItem;
        return false;
      }
    }
  }
  searchFromSide();
  resort();
  return calculateStackLevels();
}

bool ShapeTraceEntries::overlapsCopper(model::items::Pin& pin) {
  for (int i = 0; i < pin.tileShapeCount(); i++) {
    TileShapePtr copper = pin.getTileShape(i);
    if (pin.shapeLayer(i) == layer_ && copper && shape_->intersection(*copper)->dimension() == 2) {
      return true;
    }
  }
  return false;
}

TileShapePtr ShapeTraceEntries::offsetShapeFor(PolylineTrace& trace, int traceLayer) const {
  const ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  if (searchTree.isClearanceCompensationUsed()) {
    double currentOffset =
        trace.getCompensatedHalfWidth(searchTree) +
        searchTree.additionalClearance(clearanceClassIndex_, trace.clearanceClassIndex(),
                                       traceLayer) +
        c_offset_add;
    return as<TileShape>(shape_->offset(currentOffset));
  }
  ConvexShapePtr offsetShape = shape_->offset(trace.getHalfWidth());
  double clOffset =
      board_.clearanceValue(trace.clearanceClassIndex(), clearanceClassIndex_, traceLayer) +
      c_offset_add;
  return as<TileShape>(offsetShape->offset(clOffset));
}

std::shared_ptr<model::trace::PolylineTrace> ShapeTraceEntries::nextSubstituteTracePiece() {
  std::optional<std::array<EntryPoint*, 2>> entries = popPiece();
  if (!entries) return nullptr;
  EntryPoint* e0 = (*entries)[0];
  EntryPoint* e1 = (*entries)[1];
  PolylineTrace* currentTrace = e0->trace;
  TileShapePtr offsetShape = offsetShapeFor(*currentTrace, layer_);
  int edgeCount = shape_->borderLineCount();
  int edgeDiff = e1->edgeIndex - e0->edgeIndex;
  std::vector<LinePtr> pieceLines(static_cast<size_t>(edgeDiff + 3));
  pieceLines.front() = e0->trace->polyline()->lines.at(static_cast<size_t>(e0->traceLineNo));
  pieceLines.back() = e1->trace->polyline()->lines.at(static_cast<size_t>(e1->traceLineNo));
  int currentEdgeNo = e0->edgeIndex % edgeCount;
  for (size_t i = 1; i + 1 < pieceLines.size(); i++) {
    pieceLines[i] = offsetShape->borderLine(currentEdgeNo);
    if (currentEdgeNo == edgeCount - 1) {
      currentEdgeNo = 0;
    } else {
      ++currentEdgeNo;
    }
  }
  PolylinePtr piecePolyline = Polyline::make(pieceLines);
  if (piecePolyline->isEmpty()) return nextSubstituteTracePiece();
  return std::make_shared<PolylineTrace>(piecePolyline, layer_, currentTrace->getHalfWidth(),
                                         currentTrace->netNumbers,
                                         currentTrace->clearanceClassIndex(), 0, 0,
                                         FixedState::UNFIXED, &board_);
}

void ShapeTraceEntries::cutoutTraces(const model::items::ItemSet& itemList) {
  for (Item* currentItem : itemList) {
    auto* trace = dynamic_cast<PolylineTrace*>(currentItem);
    if (trace != nullptr && !currentItem->sharesNetNo(ownNetNos_)) {
      cutoutTrace(*trace, *shape_, clearanceClassIndex_);
    }
  }
}

bool ShapeTraceEntries::storeTrace(PolylineTrace& trace) {
  const ShapeSearchTree& searchTree = board_.searchTreeManager->getDefaultTree();
  TileShapePtr offsetShape = offsetShapeFor(trace, trace.getLayer());
  std::vector<std::array<int, 2>> entries = offsetShape->entrancePoints(*trace.polyline());
  for (const std::array<int, 2>& entryTuple : entries) {
    FloatPoint entryApprox =
        trace.polyline()->lines.at(static_cast<size_t>(entryTuple[0]))->intersectionApprox(
            *offsetShape->borderLine(entryTuple[1]));
    insertEntryPoint(trace, entryTuple[0], entryTuple[1], entryApprox);
  }
  if (!trace.sharesNetNo(ownNetNos_)) {
    if (!trace.netsNormal()) return false;
    PointPtr endCorner = trace.firstCorner();
    for (int i = 0; i < 2; i++) {
      if (offsetShape->contains(*endCorner)) {
        model::items::ItemSet contactList = i == 0 ? trace.getStartContacts() : trace.getEndContacts();
        int contactCount = 0;
        bool storeEndCorner = true;
        for (Item* contactItem : contactList) {
          if (!contactItem->isRoutable()) {
            foundObstacle_ = contactItem;
            return false;
          }
          if (auto* contactTrace = dynamic_cast<model::items::Trace*>(contactItem)) {
            // Java compares the clearance class of the contact with itself (always equal).
            if (contactItem->isShoveFixed() || contactTrace->getHalfWidth() != trace.getHalfWidth() ||
                contactItem->clearanceClassIndex() != contactTrace->clearanceClassIndex()) {
              if (offsetShape->containsInside(*endCorner)) {
                foundObstacle_ = contactItem;
                return false;
              }
            }
          } else if (auto* via = dynamic_cast<Via*>(contactItem)) {
            TileShapePtr viaShape = via->getTileShapeOnLayer(layer_);
            double viaTraceDiff = viaShape->smallestRadius() - trace.getCompensatedHalfWidth(searchTree);
            int viaClearance = searchTree.additionalClearance(contactItem->clearanceClassIndex(),
                                                              clearanceClassIndex_, layer_);
            int traceClearance = searchTree.additionalClearance(trace.clearanceClassIndex(),
                                                                clearanceClassIndex_, layer_);
            if (traceClearance > viaClearance) viaTraceDiff += viaClearance - traceClearance;
            if (viaTraceDiff < 0) {
              foundObstacle_ = contactItem;
              return false;
            }
            if (viaTraceDiff == 0 && !offsetShape->containsInside(*endCorner)) {
              storeEndCorner = false;
            }
          }
          ++contactCount;
        }
        if (contactCount == 1 && storeEndCorner) {
          PointPtr projection = offsetShape->nearestBorderPoint(*endCorner);
          int projectionSide = offsetShape->containsOnBorderLineNo(*projection);
          int traceLineSegmentNo =
              i == 0 ? 0 : static_cast<int>(trace.polyline()->lines.size()) - 1;
          if (projectionSide >= 0) {
            insertEntryPoint(trace, traceLineSegmentNo, projectionSide, projection->toFloat());
          }
        } else if (contactCount != 1 && offsetShape->containsInside(*endCorner)) {
          shapeContainsTraceTails_ = contactCount == 0;
          foundObstacle_ = &trace;
          return false;
        }
      }
      endCorner = trace.lastCorner();
    }
  }
  foundObstacle_ = &trace;
  return true;
}

void ShapeTraceEntries::searchFromSide() {
  if (fromSide_ && fromSide_->no >= 0) return;
  EntryPoint* currentNode = listAnchor_;
  int currentFromsideNo = 0;
  std::optional<FloatPoint> currentEntryApprox;
  while (currentNode != nullptr) {
    if (currentNode->trace->sharesNetNo(ownNetNos_)) {
      currentFromsideNo = currentNode->edgeIndex;
      currentEntryApprox = currentNode->entryApprox;
      break;
    }
    currentNode = currentNode->next;
  }
  fromSide_ = ShapeEntrySide(currentFromsideNo, currentEntryApprox);
}

void ShapeTraceEntries::resort() {
  int edgeCount = shape_->borderLineCount();
  if (fromSide_->no < 0 || fromSide_->no >= edgeCount) {
    logger::warn("ShapeTraceEntries.resort: from side not calculated");
    return;
  }
  FloatPoint compareCorner1 = shape_->cornerApprox(fromSide_->no);
  FloatPoint compareCorner2 =
      fromSide_->no == edgeCount - 1 ? shape_->cornerApprox(0) : shape_->cornerApprox(fromSide_->no + 1);
  double fromPointDist = 0;
  std::optional<FloatPoint> fromPointProjection;
  if (fromSide_->borderIntersection) {
    fromPointProjection = fromSide_->borderIntersection->projectionApprox(*shape_->borderLine(fromSide_->no));
    fromPointDist = fromPointProjection->distanceSquare(compareCorner1);
    if (fromPointDist >= compareCorner1.distanceSquare(compareCorner2)) {
      fromSide_ = ShapeEntrySide(fromSide_->no, std::nullopt);
    }
  }
  EntryPoint* current = listAnchor_;
  EntryPoint* prev = nullptr;
  while (current != nullptr) {
    if (current->edgeIndex > fromSide_->no) break;
    if (current->edgeIndex == fromSide_->no) {
      if (fromSide_->borderIntersection) {
        FloatPoint currentProjection =
            current->entryApprox.projectionApprox(*shape_->borderLine(fromSide_->no));
        if (currentProjection.distanceSquare(compareCorner1) >= fromPointDist &&
            currentProjection.distanceSquare(*fromPointProjection) <=
                currentProjection.distanceSquare(compareCorner1)) {
          break;
        }
      } else {
        if (current->entryApprox.distanceSquare(compareCorner2) <=
            current->entryApprox.distanceSquare(compareCorner1)) {
          break;
        }
      }
    }
    prev = current;
    current = prev->next;
  }
  if (current != nullptr && current != listAnchor_) rotateEntryListAroundAnchor(current, edgeCount);
  if (listAnchor_ == nullptr) return;
  prev = listAnchor_;
  std::vector<int> prevNetNos = prev->trace->netNumbers;
  current = listAnchor_->next;
  std::vector<int> currentNetNumbers;
  EntryPoint* next;
  if (current != nullptr) {
    currentNetNumbers = current->trace->netNumbers;
    next = current->next;
  } else {
    next = nullptr;
  }
  EntryPoint* beforePrev = nullptr;
  while (next != nullptr) {
    std::vector<int> nextNetNos = next->trace->netNumbers;
    if (netNosEqual(prevNetNos, currentNetNumbers) && netNosEqual(currentNetNumbers, nextNetNos)) {
      prev->next = next;
    } else {
      beforePrev = prev;
      prev = current;
      prevNetNos = currentNetNumbers;
    }
    currentNetNumbers = nextNetNos;
    current = next;
    next = current->next;
  }
  if (current != nullptr && netNosEqual(currentNetNumbers, ownNetNos_)) {
    prev->next = nullptr;
    if (netNosEqual(prevNetNos, ownNetNos_)) {
      if (beforePrev != nullptr) {
        beforePrev->next = nullptr;
      } else {
        listAnchor_ = nullptr;
      }
    }
  }
  if (listAnchor_ != nullptr && listAnchor_->trace->netsEqual(ownNetNos_)) {
    listAnchor_ = listAnchor_->next;
    if (listAnchor_ != nullptr && listAnchor_->trace->netsEqual(ownNetNos_)) {
      listAnchor_ = listAnchor_->next;
    }
  }
}

bool ShapeTraceEntries::calculateStackLevels() {
  if (listAnchor_ == nullptr) return true;
  EntryPoint* currentEntry = listAnchor_;
  std::vector<int> currentNetNumbers = currentEntry->trace->netNumbers;
  int currentLevel = netNosEqual(currentNetNumbers, ownNetNos_) ? 0 : 1;
  while (currentEntry != nullptr) {
    if (currentEntry->stackLevel < 0) {
      ++tracePieceCount_;
      currentEntry->stackLevel = currentLevel;
      if (currentLevel > maxStackLevel_) {
        if (maxStackLevel_ > 1) foundObstacle_ = currentEntry->trace;
        maxStackLevel_ = currentLevel;
      }
    }
    EntryPoint* checkEntry = currentEntry->next;
    int indexOfNextForeignSet = 0;
    int indexOfLastOccurrenceOfSet = 0;
    int nextIndex = 0;
    EntryPoint* lastOwnEntry = nullptr;
    EntryPoint* firstForeignEntry = nullptr;
    while (checkEntry != nullptr) {
      ++nextIndex;
      if (netNosEqual(checkEntry->trace->netNumbers, currentNetNumbers)) {
        indexOfLastOccurrenceOfSet = nextIndex;
        lastOwnEntry = checkEntry;
        checkEntry->stackLevel = currentEntry->stackLevel;
      } else if (indexOfNextForeignSet == 0) {
        indexOfNextForeignSet = nextIndex;
        firstForeignEntry = checkEntry;
      }
      checkEntry = checkEntry->next;
    }
    if (nextIndex != 0) {
      EntryPoint* nextEntry;
      if (indexOfNextForeignSet != 0 && indexOfNextForeignSet < indexOfLastOccurrenceOfSet) {
        nextEntry = firstForeignEntry;
        if (nextEntry->stackLevel >= 0) return false;
        ++currentLevel;
      } else if (indexOfLastOccurrenceOfSet != 0) {
        nextEntry = lastOwnEntry;
      } else {
        nextEntry = firstForeignEntry;
        if (nextEntry->stackLevel >= 0) {
          --currentLevel;
          if (nextEntry->stackLevel != currentLevel) return false;
        }
      }
      currentNetNumbers = nextEntry->trace->netNumbers;
      currentEntry->next = nextEntry;
      currentEntry = nextEntry;
    } else {
      currentEntry = nullptr;
    }
  }
  if (currentLevel != 1) {
    logger::warn("ShapeTraceEntries.calculate_stack_levels: currentLevel inconsistent");
    return false;
  }
  return true;
}

std::optional<std::array<ShapeTraceEntries::EntryPoint*, 2>> ShapeTraceEntries::popPiece() {
  if (listAnchor_ == nullptr) {
    if (tracePieceCount_ != 0) logger::warn("ShapeTraceEntries: tracePieceCount is inconsistent");
    return std::nullopt;
  }
  EntryPoint* first = listAnchor_;
  EntryPoint* prevFirst = nullptr;
  while (first != nullptr && first->stackLevel != maxStackLevel_) {
    prevFirst = first;
    first = first->next;
  }
  if (first == nullptr) {
    logger::warn("ShapeTraceEntries: maxStackLevel not found");
    return std::nullopt;
  }
  std::optional<std::array<EntryPoint*, 2>> result = std::array<EntryPoint*, 2>{first, nullptr};
  EntryPoint* last = first;
  EntryPoint* afterLast = first->next;
  while (afterLast != nullptr && afterLast->stackLevel == maxStackLevel_ &&
         afterLast->trace->netsEqual(*first->trace)) {
    last = afterLast;
    afterLast = last->next;
  }
  (*result)[1] = last;
  if (prevFirst != nullptr) {
    prevFirst->next = afterLast;
  } else {
    listAnchor_ = afterLast;
  }
  maxStackLevel_ = 0;
  for (EntryPoint* current = listAnchor_; current != nullptr; current = current->next) {
    if (current->stackLevel > maxStackLevel_) maxStackLevel_ = current->stackLevel;
  }
  --tracePieceCount_;
  if (first->trace->netsEqual(ownNetNos_)) result = popPiece();
  return result;
}

void ShapeTraceEntries::insertEntryPoint(PolylineTrace& trace, int traceLineNo, int edgeIndex,
                                         const FloatPoint& entryApprox) {
  EntryPoint& newEntry = entryStore_.emplace_back(EntryPoint{&trace, traceLineNo, entryApprox, edgeIndex});
  EntryPoint* currentPrev = nullptr;
  EntryPoint* currentNext = listAnchor_;
  while (currentNext != nullptr) {
    if (currentNext->edgeIndex > newEntry.edgeIndex) break;
    if (currentNext->edgeIndex == newEntry.edgeIndex) {
      FloatPoint prevCorner = shape_->cornerApprox(edgeIndex);
      FloatPoint nextCorner = edgeIndex == shape_->borderLineCount() - 1
                                  ? shape_->cornerApprox(0)
                                  : shape_->cornerApprox(newEntry.edgeIndex + 1);
      if (prevCorner.scalarProduct(entryApprox, nextCorner) <=
          prevCorner.scalarProduct(currentNext->entryApprox, nextCorner)) {
        break;
      }
    }
    currentPrev = currentNext;
    currentNext = currentNext->next;
  }
  newEntry.next = currentNext;
  if (currentPrev != nullptr) {
    currentPrev->next = &newEntry;
  } else {
    listAnchor_ = &newEntry;
  }
}

void ShapeTraceEntries::rotateEntryListAroundAnchor(EntryPoint* newAnchor, int edgeCount) {
  EntryPoint* current = newAnchor;
  EntryPoint* prev = nullptr;
  while (current != nullptr) {
    prev = current;
    current = prev->next;
  }
  prev->next = listAnchor_;
  current = listAnchor_;
  while (current != newAnchor) {
    current->edgeIndex += edgeCount;
    prev = current;
    current = prev->next;
  }
  prev->next = nullptr;
  listAnchor_ = newAnchor;
}

}  // namespace freerouting::board::searchtree
