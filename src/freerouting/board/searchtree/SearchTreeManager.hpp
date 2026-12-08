#pragma once
// Port of app.freerouting.board.searchtree.SearchTreeManager
//
// Lifetime: items key their search tree entries by tree address, so trees dropped from the
// active list are kept alive (retired) for the lifetime of the manager; a new tree can therefore
// never be confused with a dropped one.

#include "freerouting/board/searchtree/ShapeSearchTree.hpp"

#include <memory>
#include <mutex>
#include <vector>

namespace freerouting::board::searchtree {

/// Manages the search trees of a board (the default tree and the clearance compensated trees).
class SearchTreeManager {
 public:
  explicit SearchTreeManager(facade::BasicBoard* board);
  SearchTreeManager(const SearchTreeManager&) = delete;
  SearchTreeManager& operator=(const SearchTreeManager&) = delete;

  void insert(model::items::Item& item);
  void remove(model::items::Item& item);
  ShapeSearchTree& getDefaultTree() const { return *defaultTree_; }
  ShapeSearchTree& getUncompensatedTree();
  bool validateEntries(model::items::Item& item);
  bool isClearanceCompensationUsed() const { return clearanceCompensationUsed_; }
  void setClearanceCompensationUsed(bool value);
  void clearanceValueChanged();
  void clearanceClassRemoved(int no);
  ShapeSearchTree& getAutorouteTree(int clearanceClassIndex);
  void resetCompensatedTrees();
  void reinsertTreeItems();

  void mergeEntriesInFront(model::trace::PolylineTrace& fromTrace,
                           model::trace::PolylineTrace& toTrace,
                           const geometry::planar::Polyline& joinedPolyline, int fromEntryNo,
                           int toEntryNo);
  void mergeEntriesAtEnd(model::trace::PolylineTrace& fromTrace,
                         model::trace::PolylineTrace& toTrace,
                         const geometry::planar::Polyline& joinedPolyline, int fromEntryNo,
                         int toEntryNo);
  void changeEntries(model::trace::PolylineTrace& obj,
                     const geometry::planar::PolylinePtr& newPolyline, int keepAtStartCount,
                     int keepAtEndCount);
  void reuseEntriesAfterCutout(model::trace::PolylineTrace& fromTrace,
                               model::trace::PolylineTrace& startPiece,
                               model::trace::PolylineTrace& endPiece);

 private:
  void removeAllBoardItems();
  void insertAllBoardItems();
  void insertAllItemsInto(ShapeSearchTree& tree);
  void retireIf(const std::function<bool(const ShapeSearchTree&)>& predicate);

  facade::BasicBoard* const board_;
  std::vector<std::unique_ptr<ShapeSearchTree>> compensatedSearchTrees_;
  std::vector<std::unique_ptr<ShapeSearchTree>> retiredTrees_;
  ShapeSearchTree* defaultTree_ = nullptr;
  bool clearanceCompensationUsed_ = false;
  std::recursive_mutex uncompensatedMutex_;
};

}  // namespace freerouting::board::searchtree
