#pragma once
// Port of app.freerouting.datastructures.MinAreaTree

#include "freerouting/datastructures/ShapeTree.hpp"

#include <vector>

namespace freerouting::datastructures {

/// Binary search tree for shapes in the plane. Leaves are inserted where the area increase of
/// the bounding shapes is minimal.
class MinAreaTree : public ShapeTree {
 public:
  explicit MinAreaTree(const geometry::planar::ShapeBoundingDirections& directions)
      : ShapeTree(directions) {}

  /// Leaves whose bounding shape intersects shape, sorted by Leaf::compareTo.
  std::vector<Leaf*> overlaps(const geometry::planar::RegularTileShape& shape) const;
  /// Appends the overlapping leaves to result; only the appended part is sorted.
  void overlaps(const geometry::planar::RegularTileShape& shape, std::vector<Leaf*>& result) const;

  void removeLeaf(Leaf* leaf) override;

 protected:
  std::vector<Leaf*> overlapsUnlocked(const geometry::planar::RegularTileShape& shape) const;
  void overlapsUnlocked(const geometry::planar::RegularTileShape& shape,
                        std::vector<Leaf*>& result) const;
  /// layerMask: only leaves whose layerMask shares a bit with it (see TreeNode::layerMask).
  void collectOverlapsUnlocked(const geometry::planar::RegularTileShape& shape,
                               std::vector<Leaf*>& result,
                               uint64_t layerMask = ~uint64_t{0}) const;

  /// Hook called for every node visited by an overlap search.
  virtual void onNodeVisited() const {}

  void insertLeaf(const LeafPtr& leaf) override;

 private:
  void insertUnlocked(const LeafPtr& leaf);
  Leaf* positionLocate(TreeNode* currentNode, const Leaf& leafToInsert);
  void removeLeafUnlocked(Leaf* leaf);
};

}  // namespace freerouting::datastructures
