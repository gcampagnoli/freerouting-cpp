#pragma once
// Port of app.freerouting.board.model.items.ConductionArea

#include "freerouting/autoroute/plane/FastPlaneConnectivityGrid.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/PadPlaneConnection.hpp"
#include "freerouting/geometry/planar/PlanarArea.hpp"

#include <list>

namespace freerouting::board::model::items {

/// A conductive area (copper plane or zone) on the board.
class ConductionArea : public ObstacleArea {
 public:
  using Grid = autoroute::plane::FastPlaneConnectivityGrid;

  ConductionArea(geometry::planar::AreaPtr area, int layer, geometry::planar::VectorPtr translation,
                 double rotationInDegree, bool sideChanged, std::vector<int> netNumbers,
                 int clearanceClassIndex, int id, int groupId, std::string name, bool isObstacle,
                 FixedState fixedState, facade::BasicBoard* board);

  std::string className() const override { return "conductionarea"; }

  void setFillRules(int clearance, int minWidth);
  int getFillClearance() const { return fillClearance_; }
  int getFillMinWidth() const { return fillMinWidth_; }
  void setPadConnectionRules(std::optional<PadPlaneConnection::Mode> padConnection, int thermalGap,
                             int thermalSpokeWidth);
  void setFillEdgeClearance(int edgeClearance);
  int getFillEdgeClearance() const { return fillEdgeClearance_; }
  void setFillCornerSmoothing(bool fillets, int distance);
  bool hasCornerFillets() const { return cornerFillets_; }
  int getCornerSmoothing() const { return cornerSmoothing_; }
  geometry::planar::AreaPtr getFillOutline();
  /// Java null when no pad connection mode was set.
  std::optional<PadPlaneConnection::Mode> getPadConnection() const { return padConnection_; }
  int getThermalGap() const { return thermalGap_; }
  int getThermalSpokeWidth() const { return thermalSpokeWidth_; }
  double fillKeepout(double clearance) const;
  bool getIsFilled() const { return isFilled_; }
  void setIsFilled(bool value);

  void clearDerivedData() override;
  void warmDetailedFillCache();
  const geometry::planar::PlanarArea& getDetailedFillArea();
  const geometry::planar::PlanarArea& getDetailedFillArea(double maxClearanceLookupBoard,
                                                          int layerIndex);
  ItemPtr copy(int id) const override;
  bool isDeadCopper();

  bool isConnectableType() const override { return true; }
  ItemSet getNormalContacts() override;
  /// True if the copper of drillItem overlaps this area.
  bool overlapsCopperOf(DrillItem& drillItem);

  static bool coversAllPlanesOfNet(const ItemSet& connectedSet, const ItemSet& unconnectedSet,
                                   int netNo);
  bool isFloatingFragment(int netNo);
  bool hasPinOnAnyIsland() { return hasPinOnAnyIsland(0); }
  bool hasPinOnAnyIsland(int netNo);
  bool hasUnreachedPinIsland(const ItemSet& connectedSet);
  bool reachesPinOfNet(int netNo);
  void collectPinsOnFracturedIslands(std::list<Pin*>& out);
  bool isFractured();
  Grid::PlaneFractureResultPtr getFractureResult();

  void getConnectedSetRecu(ItemSet& result, int netNumber, bool stopAtPlane) override;
  bool isCycleRecu(ItemSet& visitedItems, Item* searchItem, Item* comeFromItem,
                   bool ignoreAreas) override;
  bool touchesEndOf(Trace& trace, bool first);
  bool joinsEndsOf(Trace& trace);
  /// Java ConductionArea.addLaterReachedIslands (package private).
  static void addLaterReachedIslands(ItemSet& result, int netNumber, bool stopAtPlane);

  geometry::planar::TileShapePtr getTraceConnectionShape(const searchtree::ShapeSearchTree& tree,
                                                         int index) override;
  std::vector<geometry::planar::PointPtr> getRatsnestCorners() override;
  bool isObstacle(const Item& other) const override;
  bool getIsObstacle() const { return isObstacle_; }
  void setIsObstacle(bool value);
  bool isTraceObstacle(int netNumber) const override {
    return isObstacle_ && !containsNet(netNumber);
  }
  using Item::isTraceObstacle;
  bool isDrillable(int netNumber) const override { return !isObstacle_ || containsNet(netNumber); }
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;

 private:
  void ensureDetailedFillCache(double maxClearanceLookupBoard, int layerIndex);
  std::optional<std::vector<geometry::planar::PointPtr>> contactPoints(
      searchtree::SearchTreeObject* object);
  bool isPinCandidate(searchtree::SearchTreeObject* object) const;
  bool isContactInTile(searchtree::SearchTreeObject* object, const geometry::planar::TileShape& tile);
  bool overlapsTile(DrillItem& drillItem, const geometry::planar::TileShape& tile);

  bool isObstacle_;
  bool isFilled_ = true;
  int fillClearance_ = 0;
  int fillMinWidth_ = 0;
  std::optional<PadPlaneConnection::Mode> padConnection_;
  int thermalGap_ = 0;
  int thermalSpokeWidth_ = 0;
  int fillEdgeClearance_ = 0;
  bool cornerFillets_ = false;
  int cornerSmoothing_ = 0;
  geometry::planar::AreaPtr smoothedArea_;

  int cachedBoardRevision_ = -1;
  std::optional<geometry::planar::PlanarArea> cachedBoardFillArea_;
  int cachedFractureRevision_ = -1;
  long long cachedNetAssignmentStamp_ = -1;
  Grid::PlaneFractureResultPtr cachedFractureResult_;
  std::shared_ptr<Grid::FractureMemo> fractureMemo_;
};

}  // namespace freerouting::board::model::items
