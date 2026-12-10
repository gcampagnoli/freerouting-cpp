// Port of app.freerouting.datastructures.MinAreaTree
#include "freerouting/FastCast.hpp"
#include "freerouting/datastructures/MinAreaTree.hpp"

#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/RegularTileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>

namespace freerouting::datastructures {

using geometry::planar::RegularTileShape;
using geometry::planar::RegularTileShapePtr;
using geometry::planar::Shape;
using logger::FRLogger;

namespace {

// Java keeps per-thread scratch stacks (ArrayStack) for the overlap search; a nested search on
// the same thread uses the next stack. Same LIFO order here with std::vector.
class ThreadScratchStacks {
 public:
  std::vector<ShapeTree::TreeNode*>& acquire() {
    if (activeDepth_ == stacks_.size()) stacks_.emplace_back().reserve(1024);
    auto& stack = stacks_[activeDepth_++];
    stack.clear();
    return stack;
  }
  void release(std::vector<ShapeTree::TreeNode*>& stack) {
    stack.clear();
    if (activeDepth_ > 0) --activeDepth_;
  }

 private:
  std::vector<std::vector<ShapeTree::TreeNode*>> stacks_;
  size_t activeDepth_ = 0;
};

ThreadScratchStacks& scratchStacks() {
  thread_local ThreadScratchStacks stacks;
  return stacks;
}

bool leafLess(const ShapeTree::Leaf* a, const ShapeTree::Leaf* b) { return a->compareTo(*b) < 0; }

}  // namespace

std::vector<ShapeTree::Leaf*> MinAreaTree::overlaps(const RegularTileShape& shape) const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  return overlapsUnlocked(shape);
}

void MinAreaTree::overlaps(const RegularTileShape& shape, std::vector<Leaf*>& result) const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  overlapsUnlocked(shape, result);
}

std::vector<ShapeTree::Leaf*> MinAreaTree::overlapsUnlocked(const RegularTileShape& shape) const {
  std::vector<Leaf*> foundOverlaps;
  overlapsUnlocked(shape, foundOverlaps);
  return foundOverlaps;
}

void MinAreaTree::overlapsUnlocked(const RegularTileShape& shape,
                                   std::vector<Leaf*>& result) const {
  size_t first = result.size();
  collectOverlapsUnlocked(shape, result);
  // Java Collections.sort / List.sort: stable merge sort.
  std::stable_sort(result.begin() + static_cast<std::ptrdiff_t>(first), result.end(), leafLess);
}

void MinAreaTree::collectOverlapsUnlocked(const RegularTileShape& shape,
                                          std::vector<Leaf*>& result, uint64_t layerMask) const {
  if (!this->root) return;
  ThreadScratchStacks& pool = scratchStacks();
  std::vector<TreeNode*>& stack = pool.acquire();
  struct Release {
    ThreadScratchStacks& pool;
    std::vector<TreeNode*>& stack;
    ~Release() { pool.release(stack); }
  } release{pool, stack};
  stack.push_back(this->root.get());
  const auto* octagon = fastCast<const geometry::planar::IntOctagon>(&shape);
  const geometry::planar::OctagonBounds octagonBounds =
      octagon != nullptr ? octagon->bounds() : geometry::planar::OctagonBounds{};
  while (!stack.empty()) {
    TreeNode* currentNode = stack.back();
    stack.pop_back();
    if (currentNode == nullptr) break;  // Java: pop() returning null ends the loop
    onNodeVisited();
    if ((currentNode->layerMask & layerMask) == 0) continue;
    // IntOctagon.intersects(IntOctagon) is symmetric, so the direct call gives the same result as
    // the double dispatch of boundingShape->intersects(shape).
    // Port only: a child whose bounds (copied in its parent) miss the shape is not pushed, so its
    // node is never loaded; Java pushes it and discards it when popped. Same leaves in the same
    // order. Null children are still pushed: popping one ends the search, as in Java.
    bool intersects = octagon != nullptr && currentNode->boundingOctagon != nullptr
                          ? currentNode->octagonBounds.intersects(octagonBounds)
                          : currentNode->boundingShape->intersects(static_cast<const Shape&>(shape));
    if (intersects) {
      if (currentNode->isLeaf) {
        result.push_back(static_cast<Leaf*>(currentNode));
      } else {
        auto inner = static_cast<InnerNode*>(currentNode);
        TreeNode* first = inner->firstChild.get();
        if (first == nullptr || octagon == nullptr || !inner->firstChildHasBounds ||
            inner->firstChildBounds.intersects(octagonBounds)) {
          stack.push_back(first);
        }
        TreeNode* second = inner->secondChild.get();
        if (second == nullptr || octagon == nullptr || !inner->secondChildHasBounds ||
            inner->secondChildBounds.intersects(octagonBounds)) {
          stack.push_back(second);
        }
      }
    }
  }
}

void MinAreaTree::insertLeaf(const LeafPtr& leaf) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  insertUnlocked(leaf);
}

void MinAreaTree::insertUnlocked(const LeafPtr& leaf) {
  ++this->leafCount;
  if (!root) {
    root = leaf;
    return;
  }
  Leaf* leafToReplace = positionLocate(root.get(), *leaf);
  LeafPtr leafToReplacePtr = leafToReplace->shared_from_this();
  RegularTileShapePtr newBounds = leaf->boundingShape->unionWith(*leafToReplace->boundingShape);
  InnerNode* currentParent = leafToReplace->parent;
  auto newNode = std::make_shared<InnerNode>(newBounds, currentParent);
  if (currentParent != nullptr) {
    if (leafToReplace == currentParent->firstChild.get()) {
      currentParent->setFirstChild(newNode);
    } else {
      currentParent->setSecondChild(newNode);
    }
  }
  leafToReplace->parent = newNode.get();
  leaf->parent = newNode.get();
  newNode->setFirstChild(leafToReplacePtr);
  newNode->setSecondChild(leaf);
  if (root.get() == leafToReplace) root = newNode;
  newNode->layerMask = leafToReplace->layerMask | leaf->layerMask;
  for (InnerNode* ancestor = newNode->parent; ancestor != nullptr; ancestor = ancestor->parent) {
    if ((ancestor->layerMask & leaf->layerMask) == leaf->layerMask) break;  // ancestors contain it too
    ancestor->layerMask |= leaf->layerMask;
  }
}

namespace {

using geometry::planar::IntOctagon;

/// The (not normalized) octagon IntOctagon::unionWith returns, as a value.
IntOctagon octagonUnion(const IntOctagon& a, const IntOctagon& b) {
  return IntOctagon(std::min(a.leftX, b.leftX), std::min(a.bottomY, b.bottomY), std::max(a.rightX, b.rightX),
                    std::max(a.topY, b.topY), std::min(a.upperLeftDiagonalX, b.upperLeftDiagonalX),
                    std::max(a.lowerRightDiagonalX, b.lowerRightDiagonalX),
                    std::min(a.lowerLeftDiagonalX, b.lowerLeftDiagonalX),
                    std::max(a.upperRightDiagonalX, b.upperRightDiagonalX));
}

bool sameOctagon(const IntOctagon& a, const IntOctagon& b) {
  return a.leftX == b.leftX && a.bottomY == b.bottomY && a.rightX == b.rightX && a.topY == b.topY &&
         a.upperLeftDiagonalX == b.upperLeftDiagonalX && a.lowerRightDiagonalX == b.lowerRightDiagonalX &&
         a.lowerLeftDiagonalX == b.lowerLeftDiagonalX && a.upperRightDiagonalX == b.upperRightDiagonalX;
}

}  // namespace

ShapeTree::Leaf* MinAreaTree::positionLocate(TreeNode* currentNode, const Leaf& leafToInsert) {
  TreeNode* node = currentNode;
  const IntOctagon* leafOctagon = leafToInsert.boundingOctagon;
  while (!node->isLeaf) {
    auto currentInnerNode = static_cast<InnerNode*>(node);
    const IntOctagon* nodeOctagon = currentInnerNode->boundingOctagon;
    const IntOctagon* firstOctagon = currentInnerNode->firstChild->boundingOctagon;
    const IntOctagon* secondOctagon = currentInnerNode->secondChild->boundingOctagon;
    if (leafOctagon != nullptr && nodeOctagon != nullptr && firstOctagon != nullptr && secondOctagon != nullptr) {
      // Port only: same unions and areas as the generic branch, computed on stack octagons; the
      // node bounds are only replaced when the union differs from them.
      IntOctagon nodeUnion = octagonUnion(*leafOctagon, *nodeOctagon);
      if (!sameOctagon(nodeUnion, *nodeOctagon)) {
        currentInnerNode->setBoundingShape(IntOctagon::make(
            nodeUnion.leftX, nodeUnion.bottomY, nodeUnion.rightX, nodeUnion.topY, nodeUnion.upperLeftDiagonalX,
            nodeUnion.lowerRightDiagonalX, nodeUnion.lowerLeftDiagonalX, nodeUnion.upperRightDiagonalX));
      }
      double firstAreaIncrease = octagonUnion(*leafOctagon, *firstOctagon).area() - firstOctagon->area();
      double secondAreaIncrease = octagonUnion(*leafOctagon, *secondOctagon).area() - secondOctagon->area();
      node = firstAreaIncrease <= secondAreaIncrease ? currentInnerNode->firstChild.get()
                                                     : currentInnerNode->secondChild.get();
      continue;
    }
    currentInnerNode->setBoundingShape(leafToInsert.boundingShape->unionWith(*currentInnerNode->boundingShape));
    const RegularTileShape& firstChildShape = *currentInnerNode->firstChild->boundingShape;
    RegularTileShapePtr unionWithFirstChildShape =
        leafToInsert.boundingShape->unionWith(firstChildShape);
    double firstAreaIncrease = unionWithFirstChildShape->area() - firstChildShape.area();
    const RegularTileShape& secondChildShape = *currentInnerNode->secondChild->boundingShape;
    RegularTileShapePtr unionWithSecondChildShape =
        leafToInsert.boundingShape->unionWith(secondChildShape);
    double secondAreaIncrease = unionWithSecondChildShape->area() - secondChildShape.area();
    if (firstAreaIncrease <= secondAreaIncrease) {
      node = currentInnerNode->firstChild.get();
    } else {
      node = currentInnerNode->secondChild.get();
    }
  }
  return static_cast<Leaf*>(node);
}

void MinAreaTree::removeLeaf(Leaf* leaf) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock());
  removeLeafUnlocked(leaf);
}

void MinAreaTree::removeLeafUnlocked(Leaf* leaf) {
  if (leaf == nullptr) return;
  if (leaf->parent == nullptr && root.get() != leaf) return;
  InnerNode* parent = leaf->parent;
  leaf->parent = nullptr;
  --this->leafCount;
  if (parent == nullptr) {
    root = nullptr;
    return;
  }
  // Keep the parent alive until it is fully unlinked.
  std::shared_ptr<TreeNode> parentHold =
      parent->parent == nullptr
          ? root
          : (parent->parent->firstChild.get() == parent ? parent->parent->firstChild
                                                        : parent->parent->secondChild);
  std::shared_ptr<TreeNode> otherLeaf;
  if (parent->secondChild.get() == leaf) {
    otherLeaf = parent->firstChild;
  } else if (parent->firstChild.get() == leaf) {
    otherLeaf = parent->secondChild;
  } else {
    FRLogger::warn("MinAreaTree.remove_leaf: parent inconsistent");
  }
  InnerNode* grandParent = parent->parent;
  otherLeaf->parent = grandParent;  // Java would throw NullPointerException if inconsistent
  if (grandParent == nullptr) {
    root = otherLeaf;
  } else if (grandParent->secondChild.get() == parent) {
    grandParent->setSecondChild(otherLeaf);
  } else if (grandParent->firstChild.get() == parent) {
    grandParent->setFirstChild(otherLeaf);
  } else {
    FRLogger::warn("MinAreaTree.remove_leaf: grandParent inconsistent");
  }
  parent->parent = nullptr;
  parent->setFirstChild(nullptr);
  parent->setSecondChild(nullptr);
  parent->setBoundingShape(nullptr);
  parentHold.reset();
  for (InnerNode* ancestor = grandParent; ancestor != nullptr; ancestor = ancestor->parent) {
    uint64_t mask = ancestor->firstChild->layerMask | ancestor->secondChild->layerMask;
    if (mask == ancestor->layerMask) break;
    ancestor->layerMask = mask;
  }
  InnerNode* nodeToRecalculate = grandParent;
  while (nodeToRecalculate != nullptr) {
    RegularTileShapePtr newBounds = nodeToRecalculate->secondChild->boundingShape->unionWith(
        *nodeToRecalculate->firstChild->boundingShape);
    if (newBounds->contains(*nodeToRecalculate->boundingShape)) break;
    nodeToRecalculate->setBoundingShape(newBounds);
    nodeToRecalculate = nodeToRecalculate->parent;
  }
}

}  // namespace freerouting::datastructures
