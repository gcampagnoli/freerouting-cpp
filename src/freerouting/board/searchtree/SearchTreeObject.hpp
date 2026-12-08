#pragma once
// Port of app.freerouting.board.searchtree.SearchTreeObject

#include "freerouting/datastructures/ShapeTree.hpp"

namespace freerouting::board::searchtree {

/// Common interface of the objects stored in a ShapeSearchTree (board items and autoroute rooms).
class SearchTreeObject : public virtual datastructures::ShapeTree::Storable {
 public:
  /// True if this object is an obstacle to objects containing netNumber.
  virtual bool isObstacle(int netNumber) const = 0;
  /// True if this object is an obstacle to traces containing netNumber.
  virtual bool isTraceObstacle(int netNumber) const = 0;
  /// Per-shape variant (default: the per-object answer).
  virtual bool isTraceObstacle(int netNumber, int /*shapeIndex*/) const {
    return isTraceObstacle(netNumber);
  }
  /// The layer of the tree shape with index.
  virtual int shapeLayer(int index) const = 0;
  /// Unique id of the object.
  virtual int getId() const = 0;

  SearchTreeObject* asSearchTreeObject() override { return this; }
  const SearchTreeObject* asSearchTreeObject() const override { return this; }
};

}  // namespace freerouting::board::searchtree
