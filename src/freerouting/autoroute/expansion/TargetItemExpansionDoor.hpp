#pragma once
// Port of app.freerouting.autoroute.expansion.TargetItemExpansionDoor

#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/autoroute/maze/MazeSearchElement.hpp"

namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::board::searchtree {
class ShapeSearchTree;
}

namespace freerouting::autoroute::expansion {

/// An expansion door leading to a start or destination item of the autoroute algorithm.
class TargetItemExpansionDoor final : public ExpandableObject {
 public:
  TargetItemExpansionDoor* asTargetItemExpansionDoor() override { return this; }
  const TargetItemExpansionDoor* asTargetItemExpansionDoor() const override { return this; }
  /// room may be nullptr. Registers the door in the ExpansionArena.
  static TargetItemExpansionDoorPtr create(board::model::items::Item* item, int treeEntryNo,
                                           std::shared_ptr<CompleteExpansionRoom> room,
                                           board::searchtree::ShapeSearchTree& searchTree);

  TargetItemExpansionDoor(board::model::items::Item* item, int treeEntryNo,
                          std::shared_ptr<CompleteExpansionRoom> room,
                          board::searchtree::ShapeSearchTree& searchTree);

  board::model::items::Item* const item;
  const int treeEntryNo;
  const std::shared_ptr<CompleteExpansionRoom> room;

  geometry::planar::TileShapePtr getShape() const override { return shape_; }
  int getDimension() const override { return 2; }
  bool isDestinationDoor() const;
  bool isStartDoor() const;
  CompleteExpansionRoom* otherRoom(const CompleteExpansionRoom* /*room*/) const override {
    return nullptr;
  }
  maze::MazeSearchElement& getMazeSearchElement(int /*index*/) override { return mazeSearchInfo_; }
  int mazeSearchElementCount() const override { return 1; }
  void reset() override { mazeSearchInfo_.reset(); }
  int getId() const override;
  void forEachReference(const std::function<void(ExpansionRoom*)>& onRoom,
                        const std::function<void(ExpandableObject*)>& onObject) override;

 private:
  geometry::planar::TileShapePtr shape_;
  maze::MazeSearchElement mazeSearchInfo_;
};

}  // namespace freerouting::autoroute::expansion
