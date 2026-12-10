// Port of app.freerouting.datastructures.ShapeTree
#include "freerouting/FastCast.hpp"
#include "freerouting/datastructures/ShapeTree.hpp"

#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/RegularTileShape.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::datastructures {

void ShapeTree::TreeNode::setBoundingShape(geometry::planar::RegularTileShapePtr shape) {
  boundingOctagon = fastCast<const geometry::planar::IntOctagon>(shape.get());
  if (boundingOctagon != nullptr) octagonBounds = boundingOctagon->bounds();
  boundingShape = std::move(shape);
  if (parent != nullptr) parent->childBoundsChanged(this);
}


using logger::FRLogger;

int ShapeTree::Leaf::distanceToRoot() const {
  int result = 1;
  InnerNode* currentParent = this->parent;
  while (currentParent->parent != nullptr) {
    currentParent = currentParent->parent;
    ++result;
  }
  return result;
}

void ShapeTree::insert(Storable& obj) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock_);
  int shapeCount = obj.treeShapeCount(*this);
  if (shapeCount <= 0) return;
  std::vector<LeafPtr> leafArr(static_cast<size_t>(shapeCount));
  for (int i = 0; i < shapeCount; i++) leafArr[static_cast<size_t>(i)] = insert(obj, i);
  obj.setSearchTreeEntries(std::move(leafArr), *this);
}

ShapeTree::LeafPtr ShapeTree::insert(Storable& object, int index) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock_);
  geometry::planar::TileShapePtr objectShape = object.getTreeShape(*this, index);
  if (!objectShape) return nullptr;
  geometry::planar::RegularTileShapePtr boundingShape =
      objectShape->boundingShape(boundingDirections_);
  if (!boundingShape) {
    FRLogger::warn("ShapeTree.insert: bounding shape of TreeObject is null");
    return nullptr;
  }
  auto newLeaf = std::make_shared<Leaf>(&object, index, nullptr, boundingShape);
  newLeaf->layerMask = layerBit(storedShapeLayer(object, index));
  this->insertLeaf(newLeaf);
  return newLeaf;
}

std::vector<ShapeTree::Leaf*> ShapeTree::toArray() const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock_);
  return toArrayUnlocked();
}

std::vector<ShapeTree::Leaf*> ShapeTree::toArrayUnlocked() const {
  std::vector<Leaf*> result;
  if (this->leafCount == 0) return result;
  result.reserve(static_cast<size_t>(this->leafCount));
  const TreeNode* currentNode = this->root.get();
  for (;;) {
    while (currentNode != nullptr && !currentNode->isLeaf) {
      auto inner = static_cast<const InnerNode*>(currentNode);
      currentNode = inner->firstChild.get();
    }
    result.push_back(const_cast<Leaf*>(static_cast<const Leaf*>(currentNode)));
    const InnerNode* currentParent = currentNode->parent;
    while (currentParent != nullptr && currentParent->secondChild.get() == currentNode) {
      currentNode = currentParent;
      currentParent = currentNode->parent;
    }
    if (currentParent == nullptr) break;
    currentNode = currentParent->secondChild.get();
  }
  return result;
}

void ShapeTree::remove(const std::vector<LeafPtr>& entries) {
  ReentrantReadWriteLock::WriteGuard lock(treeLock_);
  for (const auto& e : entries) removeLeaf(e.get());
}

int ShapeTree::size() const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock_);
  return leafCount;
}

void ShapeTree::statistics(const std::string& message) const {
  ReentrantReadWriteLock::ReadGuard lock(treeLock_);
  std::vector<Leaf*> leafArr = this->toArrayUnlocked();
  double cumulativeDepth = 0;
  int maximumDepth = 0;
  for (Leaf* leaf : leafArr) {
    if (leaf != nullptr) {
      int distanceToRoot = leaf->distanceToRoot();
      cumulativeDepth += distanceToRoot;
      maximumDepth = std::max(maximumDepth, distanceToRoot);
    }
  }
  double averageDepth = cumulativeDepth / static_cast<double>(leafArr.size());
  FRLogger::info("MinAreaTree: Entry count: " + std::to_string(leafArr.size()) +
                 " log: " + std::to_string(javaRound(std::log(static_cast<double>(leafArr.size())))) +
                 " Average depth: " + std::to_string(javaRound(averageDepth)) + " " +
                 " Maximum depth: " + std::to_string(maximumDepth) + " " + message);
}

}  // namespace freerouting::datastructures
