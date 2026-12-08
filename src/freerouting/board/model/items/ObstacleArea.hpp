#pragma once
// Port of app.freerouting.board.model.items.ObstacleArea and its subclasses
// ComponentObstacleArea, ViaObstacleArea and WireObstacleArea.

#include "freerouting/board/model/items/Item.hpp"

#include <string>

namespace freerouting::board::model::items {

/// An item on the board with a relative and an absolute shape, for example a keepout.
class ObstacleArea : public Item {
 public:
  ObstacleArea(geometry::planar::AreaPtr area, int layer, geometry::planar::VectorPtr translation,
               double rotationInDegree, bool sideChanged, std::vector<int> netNumbers,
               int clearanceClassIndex, int id, int componentId, std::string name,
               FixedState fixedState, facade::BasicBoard* board);

  /// Name of the area (empty string when Java has null).
  const std::string name;

  std::string className() const override { return "obstaclearea"; }
  ItemPtr copy(int id) const override;
  /// The absolute area on the board; nullptr if the relative area is missing.
  geometry::planar::AreaPtr getArea();
  const geometry::planar::AreaPtr& getRelativeArea() const { return relativeArea_; }
  bool isOnLayer(int layer) const override { return layer_ == layer; }
  int firstLayer() const override { return layer_; }
  int lastLayer() const override { return layer_; }
  int getLayer() const { return layer_; }
  geometry::planar::IntBoxPtr boundingBox() const override;
  bool isObstacle(const Item& other) const override;
  int tileShapeCount() const override;
  geometry::planar::TileShapePtr getTileShape(int no) override;
  void translateBy(const geometry::planar::Vector& vector) override;
  void turn90Degree(int factor, const geometry::planar::IntPoint& pole) override;
  void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
  int shapeLayer(int index) const override {
    (void)index;
    return layer_;
  }
  const geometry::planar::VectorPtr& getTranslation() const { return translation_; }
  double getRotationInDegree() const { return rotationInDegree_; }
  bool getSideChanged() const { return sideChanged_; }
  /// Convex pieces of the absolute area; nullopt if the area is missing (Java null).
  std::optional<std::vector<geometry::planar::TileShapePtr>> splitToConvex();
  void clearDerivedData() override;

 protected:
  TileShapes calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) override;

 private:
  const geometry::planar::AreaPtr relativeArea_;
  int layer_;
  geometry::planar::AreaPtr precalculatedAbsoluteArea_;
  geometry::planar::VectorPtr translation_;
  double rotationInDegree_;
  bool sideChanged_;
};

/// Keepout of a component (only an obstacle to keepouts of other components).
class ComponentObstacleArea : public ObstacleArea {
 public:
  ComponentObstacleArea(geometry::planar::AreaPtr area, int layer,
                        geometry::planar::VectorPtr translation, double rotationInDegree,
                        bool sideChanged, int clearanceClassIndex, int id, int componentId,
                        std::string name, FixedState fixedState, facade::BasicBoard* board);
  std::string className() const override { return "componentobstaclearea"; }
  ItemPtr copy(int id) const override;
  bool isObstacle(const Item& other) const override;
  bool isTraceObstacle(int netNumber) const override {
    (void)netNumber;
    return false;
  }
  using Item::isTraceObstacle;
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
  bool isFront() const;
};

/// Keepout for vias only.
class ViaObstacleArea : public ObstacleArea {
 public:
  ViaObstacleArea(geometry::planar::AreaPtr area, int layer, geometry::planar::VectorPtr translation,
                  double rotationInDegree, bool sideChanged, std::vector<int> netNumbers,
                  int clearanceClassIndex, int id, int groupId, std::string name,
                  FixedState fixedState, facade::BasicBoard* board);
  std::string className() const override { return "viaobstaclearea"; }
  ItemPtr copy(int id) const override;
  bool isObstacle(const Item& other) const override;
  bool isTraceObstacle(int netNumber) const override {
    (void)netNumber;
    return false;
  }
  using Item::isTraceObstacle;
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
};

/// Keepout for traces only.
class WireObstacleArea : public ObstacleArea {
 public:
  WireObstacleArea(geometry::planar::AreaPtr area, int layer,
                   geometry::planar::VectorPtr translation, double rotationInDegree,
                   bool sideChanged, std::vector<int> netNumbers, int clearanceClassIndex, int id,
                   int groupId, std::string name, FixedState fixedState,
                   facade::BasicBoard* board);
  std::string className() const override { return "wireobstaclearea"; }
  ItemPtr copy(int id) const override;
  bool isObstacle(const Item& other) const override;
  bool isTraceObstacle(int netNumber) const override { return !containsNet(netNumber); }
  using Item::isTraceObstacle;
  bool isDrillable(int netNumber) const override {
    (void)netNumber;
    return true;
  }
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
};

}  // namespace freerouting::board::model::items
