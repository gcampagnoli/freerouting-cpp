#pragma once
// Port of app.freerouting.board.model.items.Trace

#include "freerouting/board/model/items/Item.hpp"

#include <list>

namespace freerouting::board::optimize {
class TraceTightener;
}

namespace freerouting::board::model::trace {
class PolylineTrace;
}

namespace freerouting::board::model::items {

/// Class describing functionality required for traces in the plane.
class Trace : public Item {
 public:
  virtual geometry::planar::PointPtr firstCorner() const = 0;
  virtual geometry::planar::PointPtr lastCorner() const = 0;
  int firstLayer() const override { return layer_; }
  int lastLayer() const override { return layer_; }
  int getLayer() const { return layer_; }
  void setLayer(int layer) { layer_ = layer; }
  int getHalfWidth() const { return halfWidth_; }
  virtual double getLength() const = 0;
  int getCompensatedHalfWidth(const searchtree::ShapeSearchTree& searchTree) const;
  bool isObstacle(const Item& other) const override;
  ItemSet getStartContacts() { return getNormalContacts(firstCorner(), false); }
  ItemSet getEndContacts() { return getNormalContacts(lastCorner(), false); }
  virtual bool contains(const geometry::planar::Point& point) const = 0;
  virtual bool centreLineContains(const geometry::planar::Point& point) const {
    return contains(point);
  }
  bool isPreservedRoute() const override;
  bool isConnectionPoint(const geometry::planar::PointPtr& point) const;
  std::vector<geometry::planar::PointPtr> interiorJunctions();
  void splitAt(const std::vector<geometry::planar::PointPtr>& points) {
    splitAtReturningPieces(points);
  }
  std::vector<Trace*> splitAtReturningPieces(const std::vector<geometry::planar::PointPtr>& points);

  bool isConnectableType() const override { return true; }
  geometry::planar::PointPtr normalContactPoint(Item& other) override;
  geometry::planar::PointPtr normalContactPointWith(DrillItem& drillItem) override;
  geometry::planar::PointPtr normalContactPointWith(Trace& other) override;
  ItemSet getNormalContacts() override;
  ItemSet getNormalContacts(const geometry::planar::PointPtr& point, bool ignoreNet);
  bool isRoutable() const override { return !isUserFixed() && netCount() > 0; }
  bool isTail() override;
  bool hasInteriorContacts();
  bool isDrillable(int netNumber) const override {
    return !isPlaneEscapeObstacle() && containsNet(netNumber);
  }
  bool isOverlap() override;
  bool isShoveFixed() const override;
  geometry::planar::PointPtr nearestEndPoint(const geometry::planar::Point& fromPoint) const;
  bool isCycle();
  int shapeLayer(int index) const override {
    (void)index;
    return layer_;
  }
  std::vector<geometry::planar::PointPtr> getRatsnestCorners() override;
  virtual bool checkConnectionToPin(bool atStart) = 0;
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
  std::set<Pin*, datastructures::ComparableLess> touchingPinsAtEndCorners();
  bool validate() override;

  /// Combines this trace with connected traces; true if something changed.
  virtual bool combine() = 0;
  /// Splits the trace at intersections inside clipShape (nullptr: everywhere).
  virtual std::list<trace::PolylineTrace*> split(const geometry::planar::IntOctagon* clipShape) = 0;
  /// Splits at point; empty if no split happened (Java null).
  virtual std::vector<Trace*> split(const geometry::planar::Point& point) = 0;
  virtual bool pullTight(optimize::TraceTightener& pullTightAlgo) = 0;

 protected:
  Trace(int layer, int halfWidth, std::vector<int> netNumbers, int clearanceClassIndex, int id,
        int groupId, FixedState fixedState, facade::BasicBoard* board);

 private:
  bool hasContactAt(bool first);
  bool isInteriorPoint(const geometry::planar::PointPtr& point) const;

  const int halfWidth_;
  int layer_;
};

}  // namespace freerouting::board::model::items
