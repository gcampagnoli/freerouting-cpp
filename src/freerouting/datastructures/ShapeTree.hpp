#pragma once
// Port of app.freerouting.datastructures.ShapeTree

#include "freerouting/datastructures/ComparableObject.hpp"
#include "freerouting/datastructures/ReentrantReadWriteLock.hpp"
#include "freerouting/geometry/planar/OctagonBounds.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace freerouting::geometry::planar {
class ShapeBoundingDirections;
}

namespace freerouting::datastructures {

/// Abstract binary search tree for shapes in the plane. The shapes are stored in the leaves;
/// inner nodes hold a bounding shape of their subtree.
///
/// Ownership: the tree owns its nodes; leaves are additionally shared with the stored objects
/// (setSearchTreeEntries), which hand them back to remove(). Leaves reference their object by
/// a non-owning pointer (the object must remove its entries before it is destroyed).
class ShapeTree {
 public:
  class Leaf;
  using LeafPtr = std::shared_ptr<Leaf>;

  /// Interface for objects storable in a ShapeTree (Java ShapeTree.Storable, which extends
  /// Comparable<Object>).
  class Storable : public virtual ComparableObject {
   public:
    /// Number of shapes of this object to store in tree.
    virtual int treeShapeCount(const ShapeTree& tree) const = 0;
    /// Shape number index of this object in tree.
    virtual geometry::planar::TileShapePtr getTreeShape(const ShapeTree& tree, int index) const = 0;
    /// Stores the entries of this object in tree.
    virtual void setSearchTreeEntries(std::vector<LeafPtr> entries, const ShapeTree& tree) = 0;
  };

  /// Information of a single object stored in a tree.
  struct TreeEntry {
    Storable* object;
    int shapeIndexInObject;
  };

  class InnerNode;

  class TreeNode {
   public:
    virtual ~TreeNode() = default;
    /// Read only: write through setBoundingShape (keeps boundingOctagon in sync).
    geometry::planar::RegularTileShapePtr boundingShape;
    InnerNode* parent = nullptr;
    /// Port only: boundingShape as IntOctagon (nullptr for other shapes) and the node kind, so the
    /// tree search avoids a dynamic_cast and a double dispatch per node.
    const geometry::planar::IntOctagon* boundingOctagon = nullptr;
    /// Port only: copy of the borders of boundingOctagon (valid if boundingOctagon != nullptr), so
    /// the tree searches test intersection on data next to the node without a pointer chase.
    geometry::planar::OctagonBounds octagonBounds;
    /// Port only: bit l set if a leaf of this subtree may lie on layer l (all bits: unknown layer
    /// or layer >= 64). Searches for one layer skip subtrees without its bit; those leaves would
    /// be discarded by the layer test anyway.
    uint64_t layerMask = ~uint64_t{0};
    bool isLeaf = false;
    void setBoundingShape(geometry::planar::RegularTileShapePtr shape);
  };

  class InnerNode final : public TreeNode {
   public:
    InnerNode(geometry::planar::RegularTileShapePtr boundingShape, InnerNode* parent) {
      setBoundingShape(std::move(boundingShape));
      this->parent = parent;
    }
    /// Read only: write through setFirstChild / setSecondChild (keep the child bounds in sync).
    std::shared_ptr<TreeNode> firstChild;
    std::shared_ptr<TreeNode> secondChild;
    /// Port only: copies of the children's octagonBounds (valid if the flag is set, i.e. the child
    /// bounds are an IntOctagon). The tree searches test a child on these copies, in the memory of
    /// the parent they just read, and load a child node only when it has to be visited.
    geometry::planar::OctagonBounds firstChildBounds;
    geometry::planar::OctagonBounds secondChildBounds;
    bool firstChildHasBounds = false;
    bool secondChildHasBounds = false;

    void setFirstChild(std::shared_ptr<TreeNode> child) {
      firstChild = std::move(child);
      copyChildBounds(firstChild.get(), firstChildBounds, firstChildHasBounds);
    }
    void setSecondChild(std::shared_ptr<TreeNode> child) {
      secondChild = std::move(child);
      copyChildBounds(secondChild.get(), secondChildBounds, secondChildHasBounds);
    }
    /// Called by child->setBoundingShape.
    void childBoundsChanged(const TreeNode* child) {
      if (child == firstChild.get()) copyChildBounds(child, firstChildBounds, firstChildHasBounds);
      if (child == secondChild.get()) copyChildBounds(child, secondChildBounds, secondChildHasBounds);
    }

   private:
    static void copyChildBounds(const TreeNode* child, geometry::planar::OctagonBounds& bounds,
                                bool& hasBounds) {
      hasBounds = child != nullptr && child->boundingOctagon != nullptr;
      if (hasBounds) bounds = child->octagonBounds;
    }
  };

  class Leaf final : public TreeNode, public std::enable_shared_from_this<Leaf> {
   public:
    Leaf(Storable* object, int index, InnerNode* parent,
         geometry::planar::RegularTileShapePtr boundingShape)
        : object(object), shapeIndexInObject(index) {
      isLeaf = true;
      setBoundingShape(std::move(boundingShape));
      this->parent = parent;
    }
    /// Actual object stored (non-owning).
    Storable* object;
    /// Index of the shape in the object.
    int shapeIndexInObject;

    /// Java Comparable<Leaf>.compareTo.
    int compareTo(const Leaf& other) const {
      int result = this->object->compareTo(*other.object);
      if (result == 0) result = shapeIndexInObject - other.shapeIndexInObject;
      return result;
    }
    /// Number of nodes between this leaf and the root (including the root).
    int distanceToRoot() const;
  };

  virtual ~ShapeTree() = default;
  ShapeTree(const ShapeTree&) = delete;
  ShapeTree& operator=(const ShapeTree&) = delete;

  /// Inserts all shapes of obj into the tree.
  void insert(Storable& obj);

  /// Removes leaf from the tree.
  virtual void removeLeaf(Leaf* leaf) = 0;

  /// All leaves in tree order (left-to-right).
  std::vector<Leaf*> toArray() const;

  /// Removes the given entries from the tree.
  void remove(const std::vector<LeafPtr>& entries);

  int size() const;

  /// Port only: the layerMask bit of layer (all bits for a negative layer or layer >= 64).
  static uint64_t layerBit(int layer) {
    return layer >= 0 && layer < 64 ? uint64_t{1} << layer : ~uint64_t{0};
  }

  /// Logs depth statistics of the tree.
  void statistics(const std::string& message) const;

  const geometry::planar::ShapeBoundingDirections& boundingDirections() const {
    return boundingDirections_;
  }

 protected:
  explicit ShapeTree(const geometry::planar::ShapeBoundingDirections& directions)
      : boundingDirections_(directions) {}

  ReentrantReadWriteLock& treeLock() const { return treeLock_; }

  /// Inserts shape number index of object; nullptr if the object has no such shape.
  LeafPtr insert(Storable& object, int index);
  /// Port only: layer of shape number index of object, -1 if unknown (layerMask of its leaf).
  virtual int storedShapeLayer(const Storable& object, int index) const { return -1; }
  /// Inserts leaf into the tree (subclass strategy).
  virtual void insertLeaf(const LeafPtr& leaf) = 0;

  std::vector<Leaf*> toArrayUnlocked() const;

  /// The fixed directions for calculating the tree shapes.
  const geometry::planar::ShapeBoundingDirections& boundingDirections_;
  /// Root node, nullptr if the tree is empty.
  std::shared_ptr<TreeNode> root;
  /// Number of entries stored in the tree.
  int leafCount = 0;

 private:
  mutable ReentrantReadWriteLock treeLock_;
};

}  // namespace freerouting::datastructures
