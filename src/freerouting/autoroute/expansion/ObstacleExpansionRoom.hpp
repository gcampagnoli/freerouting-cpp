#pragma once
// Port of app.freerouting.autoroute.expansion.ObstacleExpansionRoom

#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::board::searchtree {
class ShapeSearchTree;
}

namespace freerouting::autoroute::expansion {

/// Expansion room for an item of the board (the tree shape with index indexInItem).
class ObstacleExpansionRoom final : public CompleteExpansionRoom {
 public:
  ObstacleExpansionRoom* asObstacleExpansionRoom() override { return this; }
  const ObstacleExpansionRoom* asObstacleExpansionRoom() const override { return this; }
  ObstacleExpansionRoom(board::model::items::Item* item, int indexInItem,
                        board::searchtree::ShapeSearchTree& shapeTree);

  int getIndexInItem() const { return indexInItem_; }
  int getLayer() const override;
  geometry::planar::TileShapePtr getShape() const override { return shape_; }
  int getId() const override;
  bool doorExists(const ExpansionRoom* other) const override;
  void addDoor(ExpansionDoorPtr door) override { doors_.push_back(std::move(door)); }
  /// Creates a door to other, if the items of both rooms overlap and share a net.
  bool createOverlapDoor(ObstacleExpansionRoom& other);
  std::vector<ExpansionDoorPtr>& getDoors() override { return doors_; }
  void clearDoors() override { doors_.clear(); }
  void resetDoors() override;
  /// Always empty.
  const std::vector<TargetItemExpansionDoorPtr>& getTargetDoors() const override;
  board::model::items::Item* getItem() const { return item_; }
  board::searchtree::SearchTreeObject* getObject() override;
  bool removeDoor(const ExpandableObject* door) override;
  bool allDoorsCalculated() const { return doorsCalculated_; }
  void setDoorsCalculated(bool value) { doorsCalculated_ = value; }
  void emitDiagnostic(const AutorouteDiagnostic::Sink& sink, double intensity) override;

 private:
  static bool meetOnPin(board::model::items::Item* first, board::model::items::Item* second);

  board::model::items::Item* const item_;
  const int indexInItem_;
  const geometry::planar::TileShapePtr shape_;
  std::vector<ExpansionDoorPtr> doors_;
  bool doorsCalculated_ = false;
};

using ObstacleExpansionRoomPtr = std::shared_ptr<ObstacleExpansionRoom>;

}  // namespace freerouting::autoroute::expansion
