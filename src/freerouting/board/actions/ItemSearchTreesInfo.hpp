#pragma once
// Port of app.freerouting.board.actions.ItemSearchTreesInfo

#include "freerouting/datastructures/ShapeTree.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <optional>
#include <vector>

namespace freerouting::board::actions {

/// The search tree entries and precalculated tree shapes of an item, per search tree.
class ItemSearchTreesInfo {
 public:
  using LeafPtr = datastructures::ShapeTree::LeafPtr;
  using TileShapes = std::vector<geometry::planar::TileShapePtr>;

  /// Tree entries of the item in tree; nullptr if none (Java null).
  const std::vector<LeafPtr>* getTreeEntries(const datastructures::ShapeTree& tree) const {
    for (const auto& info : treeList_) {
      if (info.tree == &tree) return info.entryArr ? &*info.entryArr : nullptr;
    }
    return nullptr;
  }
  /// Mutable variant: Java callers modify the returned array in place.
  std::vector<LeafPtr>* getTreeEntries(const datastructures::ShapeTree& tree) {
    for (auto& info : treeList_) {
      if (info.tree == &tree) return info.entryArr ? &*info.entryArr : nullptr;
    }
    return nullptr;
  }

  void setTreeEntries(std::vector<LeafPtr> treeEntries, const datastructures::ShapeTree& tree) {
    find(tree).entryArr = std::move(treeEntries);
  }

  /// Precalculated tree shapes for tree; nullptr if not calculated (Java null).
  const TileShapes* getPrecalculatedTreeShapes(const datastructures::ShapeTree& tree) const {
    for (const auto& info : treeList_) {
      if (info.tree == &tree) return info.precalculatedTreeShapes ? &*info.precalculatedTreeShapes : nullptr;
    }
    return nullptr;
  }

  void setPrecalculatedTreeShapes(TileShapes tileShapes, const datastructures::ShapeTree& tree) {
    find(tree).precalculatedTreeShapes = std::move(tileShapes);
  }

  void clearPrecalculatedTreeShapes() {
    for (auto& info : treeList_) info.precalculatedTreeShapes.reset();
  }

 private:
  struct SearchTreeInfo {
    const datastructures::ShapeTree* tree;
    std::optional<std::vector<LeafPtr>> entryArr;
    std::optional<TileShapes> precalculatedTreeShapes;
  };

  SearchTreeInfo& find(const datastructures::ShapeTree& tree) {
    for (auto& info : treeList_) {
      if (info.tree == &tree) return info;
    }
    treeList_.push_back(SearchTreeInfo{&tree, std::nullopt, std::nullopt});
    return treeList_.back();
  }

  std::vector<SearchTreeInfo> treeList_;
};

}  // namespace freerouting::board::actions
