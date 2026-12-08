#pragma once
// Port of app.freerouting.board.model.items.ComponentOutline

#include "freerouting/board/model/items/Item.hpp"

namespace freerouting::board::model::items {

/// The outline of a component (courtyard / fabrication drawing); not an obstacle.
class ComponentOutline : public Item {
 public:
  ComponentOutline(geometry::planar::AreaPtr area, bool isFront,
                   geometry::planar::VectorPtr translation, double rotationInDegree, int id,
                   int componentId, bool isCourtyard, bool isFabrication, bool isClosed,
                   FixedState fixedState, facade::BasicBoard* board);

  std::string className() const override { return "componentoutline"; }
  ItemPtr copy(int id) const override;
  bool isFront() const { return isFront_; }
  bool isCourtyard() const { return isCourtyard_; }
  bool isFabrication() const { return isFabrication_; }
  bool isClosed() const { return isClosed_; }
  bool isSelectedByFilter(const actions::ItemSelectionFilter&) const override { return false; }
  int getLayer() const;
  int firstLayer() const override { return getLayer(); }
  int lastLayer() const override { return getLayer(); }
  bool isOnLayer(int layer) const override { return getLayer() == layer; }
  bool isObstacle(const Item&) const override { return false; }
  int shapeLayer(int) const override { return getLayer(); }
  int tileShapeCount() const override { return 0; }
  geometry::planar::IntBoxPtr boundingBox() const override;
  void translateBy(const geometry::planar::Vector& vector) override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) override;
  void turn90Degree(int factor, const geometry::planar::IntPoint& pole) override;
  geometry::planar::AreaPtr getArea();
  void clearDerivedData() override;

 protected:
  TileShapes calculateTreeShapes(searchtree::ShapeSearchTree&) override { return {}; }

 private:
  const geometry::planar::AreaPtr relativeArea_;
  geometry::planar::AreaPtr precalculatedAbsoluteArea_;
  geometry::planar::VectorPtr translation_;
  double rotationInDegree_;
  bool isFront_;
  const bool isCourtyard_;
  const bool isFabrication_;
  const bool isClosed_;
};

}  // namespace freerouting::board::model::items
