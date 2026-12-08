#pragma once
// Port of app.freerouting.board.model.items.DrillItem

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/searchtree/ExactCopper.hpp"

namespace freerouting::core::library {
class Padstack;
}

namespace freerouting::board::model::items {

/// Common superclass of Pins and Vias (items with a padstack at a center point).
class DrillItem : public Item {
 public:
  /// Cached exact copper of a tree shape (Java transient exactCopperCache entry).
  struct ExactCopperEntry {
    geometry::planar::TileShapePtr treeShape;
    searchtree::ExactCopperPtr copper;
  };

  void translateBy(const geometry::planar::Vector& vector) override;
  void turn90Degree(int factor, const geometry::planar::IntPoint& pole) override;
  void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  void moveBy(const geometry::planar::Vector& vector) override;

  int shapeLayer(int index) const override;
  bool isOnLayer(int layer) const override;
  int firstLayer() const override;
  int lastLayer() const override;

  /// Shape of this item on padstack layer index; nullptr if none.
  virtual geometry::planar::ShapePtr getShape(int index) = 0;
  geometry::planar::IntBoxPtr boundingBox() const override;
  int tileShapeCount() const override;
  double smallestRadius();

  virtual geometry::planar::PointPtr getCenter();
  virtual core::library::Padstack* getPadstack() const = 0;

  geometry::planar::TileShapePtr getTreeShapeOnLayer(const searchtree::ShapeSearchTree& tree,
                                                     int layer);
  geometry::planar::TileShapePtr getTileShapeOnLayer(int layer);
  geometry::planar::ShapePtr getShapeOnLayer(int layer);
  bool containsCopper(const geometry::planar::PointPtr& point, int layer);

  bool isConnectableType() const override { return true; }
  ItemSet getNormalContacts() override;
  geometry::planar::PointPtr normalContactPoint(Item& other) override;
  geometry::planar::PointPtr normalContactPointWith(DrillItem& other) override;
  geometry::planar::PointPtr normalContactPointWith(Trace& trace) override;
  std::vector<geometry::planar::PointPtr> getRatsnestCorners() override;
  geometry::planar::TileShapePtr getTraceConnectionShape(const searchtree::ShapeSearchTree& tree,
                                                         int index) override;
  virtual bool isPlacedOnFront() const { return true; }
  double minWidth();
  void clearDerivedData() override;

  /// Java transient exactCopperCache (empty = null).
  std::vector<std::optional<ExactCopperEntry>> exactCopperCache;

 protected:
  DrillItem(const geometry::planar::PointPtr& center, std::vector<int> netNumbers,
            int clearanceClassIndex, int id, int groupId, FixedState fixedState,
            facade::BasicBoard* board);

  TileShapes calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) override;
  void setCenter(const geometry::planar::PointPtr& center);
  /// The stored center (Java super.getCenter()).
  const geometry::planar::PointPtr& storedCenter() const { return center_; }

 private:
  geometry::planar::PointPtr center_;
  double precalculatedMinWidth_ = -1;
  mutable int precalculatedFirstLayer_ = -1;
  mutable int precalculatedLastLayer_ = -1;
};

}  // namespace freerouting::board::model::items
