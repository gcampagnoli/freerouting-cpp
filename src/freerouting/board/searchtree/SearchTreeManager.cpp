// Port of app.freerouting.board.searchtree.SearchTreeManager

#include "freerouting/board/searchtree/SearchTreeManager.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

namespace freerouting::board::searchtree {

using geometry::planar::FortyfiveDegreeBoundingDirections;
using model::items::Item;
using model::structure::AngleRestriction;
using model::trace::PolylineTrace;
using logger = freerouting::logger::FRLogger;

SearchTreeManager::SearchTreeManager(facade::BasicBoard* board) : board_(board) {
  compensatedSearchTrees_.push_back(
      std::make_unique<ShapeSearchTree>(FortyfiveDegreeBoundingDirections::INSTANCE(), board, 0));
  defaultTree_ = compensatedSearchTrees_.back().get();
}

void SearchTreeManager::insert(Item& item) {
  board_->noteChange(item);
  for (auto& currentTree : compensatedSearchTrees_) currentTree->insert(item);
  item.setOnTheBoard(true);
}

void SearchTreeManager::remove(Item& item) {
  if (!item.isOnTheBoard()) return;
  board_->noteChange(item);
  for (auto& currentTree : compensatedSearchTrees_) {
    std::vector<datastructures::ShapeTree::LeafPtr>* entries = item.getSearchTreeEntries(*currentTree);
    if (entries != nullptr) currentTree->remove(*entries);
  }
  item.clearSearchTreeEntries();
  item.setOnTheBoard(false);
}

ShapeSearchTree& SearchTreeManager::getUncompensatedTree() {
  std::lock_guard<std::recursive_mutex> lock(uncompensatedMutex_);
  for (auto& tree : compensatedSearchTrees_) {
    if (tree->compensatedClearanceClassNo == 0 && tree->className() == "ShapeSearchTree") {
      return *tree;
    }
  }
  auto tree =
      std::make_unique<ShapeSearchTree>(FortyfiveDegreeBoundingDirections::INSTANCE(), board_, 0);
  insertAllItemsInto(*tree);
  compensatedSearchTrees_.push_back(std::move(tree));
  return *compensatedSearchTrees_.back();
}

bool SearchTreeManager::validateEntries(Item& item) {
  bool result = true;
  for (auto& currentTree : compensatedSearchTrees_) {
    if (!currentTree->validateEntries(item)) result = false;
  }
  return result;
}

void SearchTreeManager::setClearanceCompensationUsed(bool value) {
  if (clearanceCompensationUsed_ == value) return;
  clearanceCompensationUsed_ = value;
  removeAllBoardItems();
  retireIf([](const ShapeSearchTree&) { return true; });
  int compensatedClearanceClassNo = value ? 1 : 0;
  compensatedSearchTrees_.push_back(std::make_unique<ShapeSearchTree>(
      FortyfiveDegreeBoundingDirections::INSTANCE(), board_, compensatedClearanceClassNo));
  defaultTree_ = compensatedSearchTrees_.back().get();
  insertAllBoardItems();
}

void SearchTreeManager::clearanceValueChanged() {
  int defaultNo = defaultTree_->compensatedClearanceClassNo;
  retireIf([defaultNo](const ShapeSearchTree& t) {
    return t.compensatedClearanceClassNo != defaultNo;
  });
  if (clearanceCompensationUsed_) {
    removeAllBoardItems();
    insertAllBoardItems();
  }
}

void SearchTreeManager::clearanceClassRemoved(int no) {
  if (no == defaultTree_->compensatedClearanceClassNo) {
    logger::warn("SearchtreeManager.clearance_class_removed: unable to remove default tree");
    return;
  }
  retireIf([no](const ShapeSearchTree& t) { return t.compensatedClearanceClassNo == no; });
}

ShapeSearchTree& SearchTreeManager::getAutorouteTree(int clearanceClassIndex) {
  for (auto& currentTree : compensatedSearchTrees_) {
    if (currentTree->compensatedClearanceClassNo == clearanceClassIndex) return *currentTree;
  }
  std::unique_ptr<ShapeSearchTree> currentAutorouteTree;
  AngleRestriction restriction = board_->rules->getTraceAngleRestriction();
  if (restriction == AngleRestriction::NINETY_DEGREE) {
    currentAutorouteTree = std::make_unique<ShapeSearchTree90Degree>(board_, clearanceClassIndex);
  } else if (restriction == AngleRestriction::FORTYFIVE_DEGREE) {
    currentAutorouteTree = std::make_unique<ShapeSearchTree45Degree>(board_, clearanceClassIndex);
  } else {
    currentAutorouteTree = std::make_unique<ShapeSearchTree>(
        FortyfiveDegreeBoundingDirections::INSTANCE(), board_, clearanceClassIndex);
  }
  ShapeSearchTree& result = *currentAutorouteTree;
  compensatedSearchTrees_.push_back(std::move(currentAutorouteTree));
  insertAllItemsInto(result);
  return result;
}

void SearchTreeManager::resetCompensatedTrees() {
  ShapeSearchTree* defaultTree = defaultTree_;
  retireIf([defaultTree](const ShapeSearchTree& t) { return &t != defaultTree; });
}

void SearchTreeManager::reinsertTreeItems() {
  board_->noteUnknownChange();
  removeAllBoardItems();
  for (Item* currentItem : board_->getItems()) currentItem->clearDerivedData();
  insertAllBoardItems();
}

void SearchTreeManager::removeAllBoardItems() {
  if (board_ == nullptr) {
    logger::warn("SearchtreeManager.remove_all_board_items: app.freerouting.board is null");
    return;
  }
  for (Item* currentItem : board_->getItems()) remove(*currentItem);
}

void SearchTreeManager::insertAllBoardItems() {
  if (board_ == nullptr) {
    logger::warn("SearchtreeManager.insert_all_board_items: app.freerouting.board is null");
    return;
  }
  for (Item* currentItem : board_->getItems()) {
    currentItem->clearDerivedData();
    insert(*currentItem);
  }
}

void SearchTreeManager::insertAllItemsInto(ShapeSearchTree& tree) {
  for (Item* currentItem : board_->getItems()) tree.insert(*currentItem);
}

void SearchTreeManager::retireIf(const std::function<bool(const ShapeSearchTree&)>& predicate) {
  std::vector<std::unique_ptr<ShapeSearchTree>> kept;
  for (auto& tree : compensatedSearchTrees_) {
    if (predicate(*tree)) {
      retiredTrees_.push_back(std::move(tree));
    } else {
      kept.push_back(std::move(tree));
    }
  }
  compensatedSearchTrees_ = std::move(kept);
}

void SearchTreeManager::mergeEntriesInFront(PolylineTrace& fromTrace, PolylineTrace& toTrace,
                                            const geometry::planar::Polyline& joinedPolyline,
                                            int fromEntryNo, int toEntryNo) {
  board_->noteChange(fromTrace);
  board_->noteChange(toTrace);
  for (auto& currentTree : compensatedSearchTrees_) {
    currentTree->mergeEntriesInFront(fromTrace, toTrace, joinedPolyline, fromEntryNo, toEntryNo);
  }
}

void SearchTreeManager::mergeEntriesAtEnd(PolylineTrace& fromTrace, PolylineTrace& toTrace,
                                          const geometry::planar::Polyline& joinedPolyline,
                                          int fromEntryNo, int toEntryNo) {
  board_->noteChange(fromTrace);
  board_->noteChange(toTrace);
  for (auto& currentTree : compensatedSearchTrees_) {
    currentTree->mergeEntriesAtEnd(fromTrace, toTrace, joinedPolyline, fromEntryNo, toEntryNo);
  }
}

void SearchTreeManager::changeEntries(PolylineTrace& obj,
                                      const geometry::planar::PolylinePtr& newPolyline,
                                      int keepAtStartCount, int keepAtEndCount) {
  board_->noteChange(obj);
  board_->noteChange(*newPolyline->boundingBox()->offset(obj.getHalfWidth() + 1),
                     obj.firstLayer(), obj.lastLayer());
  for (auto& currentTree : compensatedSearchTrees_) {
    currentTree->changeEntries(obj, *newPolyline, keepAtStartCount, keepAtEndCount);
  }
}

void SearchTreeManager::reuseEntriesAfterCutout(PolylineTrace& fromTrace,
                                                PolylineTrace& startPiece,
                                                PolylineTrace& endPiece) {
  board_->noteChange(fromTrace);
  for (auto& currentTree : compensatedSearchTrees_) {
    currentTree->reuseEntriesAfterCutout(fromTrace, startPiece, endPiece);
  }
}

}  // namespace freerouting::board::searchtree
