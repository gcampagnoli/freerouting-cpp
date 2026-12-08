#pragma once
// Port of app.freerouting.autoroute.expansion.FreeSpaceExpansionRoom,
// IncompleteFreeSpaceExpansionRoom and CompleteFreeSpaceExpansionRoom

#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/board/searchtree/SearchTreeObject.hpp"
#include "freerouting/datastructures/ShapeTree.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::searchtree {
class ShapeSearchTree;
}
namespace freerouting::autoroute::maze {
class AutorouteEngine;
}

namespace freerouting::autoroute::expansion {

/// Expansion area of the free space of the board.
class FreeSpaceExpansionRoom : public virtual ExpansionRoom {
 public:
  FreeSpaceExpansionRoom* asFreeSpaceExpansionRoom() override { return this; }
  const FreeSpaceExpansionRoom* asFreeSpaceExpansionRoom() const override { return this; }
  void addDoor(ExpansionDoorPtr door) override { doors_.push_back(std::move(door)); }
  std::vector<ExpansionDoorPtr>& getDoors() override { return doors_; }
  void clearDoors() override { doors_.clear(); }
  void resetDoors() override;
  bool removeDoor(const ExpandableObject* door) override;
  geometry::planar::TileShapePtr getShape() const override { return shape_; }
  /// Port only: getShape without the shared_ptr copy (hot loops of the shape tree).
  const geometry::planar::TileShapePtr& shapeRef() const { return shape_; }
  void setShape(geometry::planar::TileShapePtr shape) { shape_ = std::move(shape); }
  int getLayer() const override { return layer_; }
  bool doorExists(const ExpansionRoom* other) const override;

 protected:
  /// shape may be nullptr (the whole board).
  FreeSpaceExpansionRoom(geometry::planar::TileShapePtr shape, int layer)
      : layer_(layer), shape_(std::move(shape)) {}

 private:
  const int layer_;
  geometry::planar::TileShapePtr shape_;
  std::vector<ExpansionDoorPtr> doors_;
};

/// A free space expansion room whose shape is not yet completely calculated.
class IncompleteFreeSpaceExpansionRoom final : public FreeSpaceExpansionRoom {
 public:
  IncompleteFreeSpaceExpansionRoom* asIncompleteFreeSpaceExpansionRoom() override { return this; }
  const IncompleteFreeSpaceExpansionRoom* asIncompleteFreeSpaceExpansionRoom() const override { return this; }
  /// shape may be nullptr (not yet restrained).
  IncompleteFreeSpaceExpansionRoom(geometry::planar::TileShapePtr shape, int layer,
                                   geometry::planar::TileShapePtr containedShape)
      : FreeSpaceExpansionRoom(std::move(shape), layer), containedShape_(std::move(containedShape)) {}

  const geometry::planar::TileShapePtr& getContainedShape() const { return containedShape_; }
  void setContainedShape(geometry::planar::TileShapePtr shape) { containedShape_ = std::move(shape); }
  /// Always empty.
  const std::vector<TargetItemExpansionDoorPtr>& getTargetDoors() const;
  int getId() const override;

 private:
  geometry::planar::TileShapePtr containedShape_;
};

using IncompleteFreeSpaceExpansionRoomPtr = std::shared_ptr<IncompleteFreeSpaceExpansionRoom>;

/// A free space expansion room whose shape is completely calculated, stored in the autoroute
/// search tree. Ordered by descending id (Java compareTo).
class CompleteFreeSpaceExpansionRoom final : public FreeSpaceExpansionRoom,
                                             public CompleteExpansionRoom,
                                             public board::searchtree::SearchTreeObject {
 public:
  CompleteFreeSpaceExpansionRoom(geometry::planar::TileShapePtr shape, int layer, int id)
      : FreeSpaceExpansionRoom(std::move(shape), layer), id_(id) {}

  CompleteFreeSpaceExpansionRoom* asCompleteFreeSpaceExpansionRoom() override { return this; }
  const CompleteFreeSpaceExpansionRoom* asCompleteFreeSpaceExpansionRoom() const override { return this; }

  // --- ShapeTree::Storable / SearchTreeObject -------------------------------------------
  void setSearchTreeEntries(std::vector<datastructures::ShapeTree::LeafPtr> entries,
                            const datastructures::ShapeTree& tree) override;
  int compareTo(const datastructures::ComparableObject& other) const override;
  void removeFromTree(datastructures::ShapeTree& shapeTree);
  /// True while this room is stored in a search tree.
  bool isInTree() const { return !treeEntries_.empty(); }
  int treeShapeCount(const datastructures::ShapeTree& shapeTree) const override;
  geometry::planar::TileShapePtr getTreeShape(const datastructures::ShapeTree& shapeTree,
                                              int index) const override;
  int shapeLayer(int index) const override;
  bool isObstacle(int netNumber) const override;
  bool isTraceObstacle(int netNumber) const override;
  using board::searchtree::SearchTreeObject::isTraceObstacle;
  int getId() const override { return id_; }

  // --- expansion room -------------------------------------------------------------------
  void setNetDependent() { roomIsNetDependent_ = true; }
  bool isNetDependent() const { return roomIsNetDependent_; }
  const std::vector<TargetItemExpansionDoorPtr>& getTargetDoors() const override {
    return targetDoors_;
  }
  void addTargetDoor(TargetItemExpansionDoorPtr door) { targetDoors_.push_back(std::move(door)); }
  bool removeDoor(const ExpandableObject* door) override;
  board::searchtree::SearchTreeObject* getObject() override { return this; }
  /// Creates a target door if ownNetObject is a connectable item of netNumber overlapping this room.
  void calculateTargetDoors(const datastructures::ShapeTree::TreeEntry& ownNetObject,
                            int netNumber, board::searchtree::ShapeSearchTree& autorouteSearchTree);
  void emitDiagnostic(const AutorouteDiagnostic::Sink& sink, double intensity) override;
  /// Checks that this room does not overlap trace obstacles.
  bool validate(maze::AutorouteEngine& autorouteEngine);
  void clearDoors() override;
  void resetDoors() override;

 private:
  const int id_;
  std::vector<datastructures::ShapeTree::LeafPtr> treeEntries_;
  std::vector<TargetItemExpansionDoorPtr> targetDoors_;
  bool roomIsNetDependent_ = false;
};

using CompleteFreeSpaceExpansionRoomPtr = std::shared_ptr<CompleteFreeSpaceExpansionRoom>;

}  // namespace freerouting::autoroute::expansion
