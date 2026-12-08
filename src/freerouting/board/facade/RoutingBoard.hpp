#pragma once
// Port of app.freerouting.board.facade.RoutingBoard (with RoutingBoardOperations and
// RoutingBoardSearchFacade folded in).
//
// Not ported yet: getStatistics. Java's undo/redo overrides only delegate to the same logic as
// BasicBoard, so they are not overridden.
//
// Java nullable int[] / Collection parameters are passed as references (empty for none) or
// nullable pointers where null and empty differ.

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/RoutingFailureLog.hpp"
#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/state/ChangedArea.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace freerouting::datastructures {
class Stoppable;
class TimeLimit;
}  // namespace freerouting::datastructures
namespace freerouting::rules {
class BoardRules;
class ViaInfo;
class ViaRule;
using ViaRulePtr = std::shared_ptr<ViaRule>;
}  // namespace freerouting::rules
namespace freerouting::settings {
class RouterSettings;
}
namespace freerouting::autoroute::maze {
class AutorouteEngine;
}
namespace freerouting::board::model::items {
class DrillItem;
}
namespace freerouting::board::optimize {
class ShoveCheckCache;
}

namespace freerouting::board::facade {

/// A board with the routing functionality (shoving, pull tight, forced vias).
class RoutingBoard : public BasicBoard {
 public:
  using CostFactors = std::vector<autoroute::maze::ExpansionCostFactor>;

  RoutingBoard(geometry::planar::IntBoxPtr boundingBox,
               model::structure::LayerStructurePtr layerStructure,
               const std::vector<geometry::planar::PolylineShapePtr>& outlineShapes,
               int outlineClClassNo, std::unique_ptr<rules::BoardRules> rules,
               std::unique_ptr<state::Communication> communication);
  ~RoutingBoard() override;

  /// Java deepCopy (serialization round trip, see BasicBoard(const BasicBoard&, CopyTag)): the
  /// copy keeps the clearance baseline and the ledger counts; failureLog, changedArea and the
  /// autoroute engine start fresh (Java transient fields).
  std::shared_ptr<RoutingBoard> deepCopy();
  /// The copy of Java BasicBoard.deserialize (BoardHistory.restoreBoard): like deepCopy, but
  /// without the clearance baseline and the ledger seed.
  std::shared_ptr<RoutingBoard> deserializedCopy();

  /// The area changed by the current routing action; null if none is marked.
  std::unique_ptr<state::ChangedArea> changedArea;
  /// Java transient failureLog (a fresh log after deserialization, i.e. in board copies).
  std::shared_ptr<autoroute::RoutingFailureLog> failureLog = std::make_shared<autoroute::RoutingFailureLog>();

  // --- BasicBoard hooks -------------------------------------------------------------------
  RoutingBoard* asRoutingBoard() override { return this; }
  geometry::planar::IntOctagonPtr normalizeClipShape(int layer) const override;
  void joinChangedArea(const geometry::planar::FloatPoint& point, int layer) override;

  // --- changed area / pull tight ------------------------------------------------------------
  template <class Collection>
  bool removeItemsAndPullTight(const Collection& itemList, int tidyWidth, int pullTightAccuracy) {
    std::vector<Item*> items(itemList.begin(), itemList.end());
    return removeItemsAndPullTightImpl(items, tidyWidth, pullTightAccuracy);
  }
  void startMarkingChangedArea();
  void markAllChangedArea();
  /// Pulls tight the traces in the changed area. clipShape == IntOctagon::EMPTY() skips the
  /// optimization (Java compares by reference); nullptr means no clipping.
  void optChangedArea(const std::vector<int>& onlyNetNoArr,
                      const geometry::planar::IntOctagonPtr& clipShape, int accuracy,
                      const CostFactors* traceCosts, datastructures::Stoppable* stoppableThread,
                      int timeLimit = 0, const geometry::planar::PointPtr& keepPoint = nullptr,
                      int keepPointLayer = 0);

  // --- checks (RoutingBoardSearchFacade) ----------------------------------------------------
  /// Length of the segment from fromPoint towards toPoint that is free of obstacles.
  double checkTraceSegment(const geometry::planar::PointPtr& fromPoint,
                           const geometry::planar::PointPtr& toPoint, int layer,
                           const std::vector<int>& netNumbers, int traceHalfWidth, int clClassNo,
                           bool onlyNotShovableObstacles);
  double checkTraceSegment(const geometry::planar::LineSegment& lineSegment, int layer,
                           const std::vector<int>& netNumbers, int traceHalfWidth, int clClassNo,
                           bool onlyNotShovableObstacles);
  /// ignoreItems (nullable) is extended by item, as in Java.
  bool checkMoveItem(Item& item, const geometry::planar::Vector& vector,
                     std::vector<Item*>* ignoreItems);
  bool checkChangeNet(Item& item, int newNetNo);
  /// nullptr if none found.
  Item* pickNearestRoutingItem(const geometry::planar::PointPtr& location, int layer,
                               Item* fromItem);

  // --- forced routing -----------------------------------------------------------------------
  bool moveDrillItem(model::items::DrillItem& drillItem, const geometry::planar::Vector& vector,
                     int maxRecursionDepth, int maxViaRecursionDepth, int tidyWidth,
                     int pullTightAccuracy, int pullTightTimeLimit);
  bool forcedVia(const rules::ViaInfo& viaInfo, const geometry::planar::PointPtr& location,
                 const std::vector<int>& netNumbers, int traceClearanceClassIndex,
                 const std::vector<int>& tracePenHalfwidthArr, int maxRecursionDepth,
                 int maxViaRecursionDepth, int tidyWidth, int pullTightAccuracy,
                 int pullTightTimeLimit);
  /// The end point of the inserted part; nullptr if the shove failed after a partial insert.
  geometry::planar::PointPtr insertForcedTraceSegment(
      const geometry::planar::PointPtr& fromCorner, const geometry::planar::PointPtr& toCorner,
      int halfWidth, int layer, const std::vector<int>& netNumbers, int clearanceClassIndex,
      int maxRecursionDepth, int maxViaRecursionDepth, int maxSpringOverRecursionDepth,
      int tidyWidth, int pullTightAccuracy, bool withCheck,
      const datastructures::TimeLimit* timeLimit);
  bool checkForcedTracePolyline(const geometry::planar::PolylinePtr& polyline, int halfWidth,
                                int layer, const std::vector<int>& netNumbers,
                                int clearanceClassIndex, int maxRecursionDepth,
                                int maxViaRecursionDepth, int maxSpringOverRecursionDepth);
  geometry::planar::PointPtr insertForcedTracePolyline(
      const geometry::planar::PolylinePtr& polyline, int halfWidth, int layer,
      const std::vector<int>& netNumbers, int clearanceClassIndex, int maxRecursionDepth,
      int maxViaRecursionDepth, int maxSpringOverRecursionDepth, int tidyWidth,
      int pullTightAccuracy, bool withCheck, const datastructures::TimeLimit* timeLimit);

  // --- maintenance --------------------------------------------------------------------------
  ItemSet planeEscapeObstacles(Pin& pin, int netNo, const ItemSet& connectedSet,
                               const ItemSet& destinations);
  bool connectToTrace(const geometry::planar::IntPointPtr& fromPoint, Trace& toTrace,
                      int penHalfWidth, int clearanceClassIndex);
  template <class Collection>
  bool containsTraceTails(const Collection& items, const std::vector<int>& exceptNetNoArr) {
    for (Item* currentObject : items) {
      if (containsTraceTail(*currentObject, exceptNetNoArr)) return true;
    }
    return false;
  }
  bool removeTraceTails(int netNumber, Item::StopConnectionOption stopConnectionOption);
  void clearAllItemTemporaryAutorouteData();
  void changePlaneAsObstacle(bool value);
  [[deprecated]] void changeConductionIsObstacle(bool value) { changePlaneAsObstacle(value); }
  bool reduceNetsOfRouteItems();
  /// tiePadsOut (nullable) receives the number of pads assigned to more than one net.
  int connectNetlessPadsToTheirFootprintsNet(int* tiePadsOut = nullptr);
  int connectNetlessPads(bool kicadBoard, bool fixKicadFootprints, int* tiePadsOut);
  int clusterNetTies();

  // --- autoroute ------------------------------------------------------------------------------
  /// Creates a new autoroute engine unless the database is retained for the same clearance class.
  autoroute::maze::AutorouteEngine* initAutoroute(int netNumber, int traceClearanceClassIndex,
                                                  const datastructures::Stoppable* stoppableThread,
                                                  const datastructures::TimeLimit* timeLimit,
                                                  bool retainAutorouteDatabase);
  void finishAutoroute();
  void clearTransientAutorouteState();
  /// Autoroutes the connections of item to the other items of its net.
  autoroute::AutorouteAttemptResult autoroute(Item& item, settings::RouterSettings& routerSettings, int viaCosts,
                                              datastructures::Stoppable* stoppableThread,
                                              const datastructures::TimeLimit* timeLimit);
  /// Routes a fanout trace and via from an SMD pin; ripupCosts < 0 disables rip-up.
  autoroute::AutorouteAttemptResult fanout(model::items::Pin& pin, settings::RouterSettings& routerSettings,
                                           int ripupCosts, datastructures::Stoppable* stoppableThread,
                                           const datastructures::TimeLimit* timeLimit);
  /// The net via rule extended by the board default vias (boardRule may be nullptr).
  static rules::ViaRulePtr fanoutFallbackViaRule(const rules::ViaRule& netRule, const rules::ViaRule* boardRule,
                                                 std::optional<int> netViaClearance, const rules::BoardRules& rules);
  /// Maintains the autoroute database after item changed.
  void additionalUpdateAfterChange(Item& item) override;
  bool isMaintainingAutorouteDatabase() const { return autorouteEngine_ != nullptr; }
  void setMaintainingAutorouteDatabase(bool value);

  // --- shove failure diagnostics / shove check cache -------------------------------------------
  Item* getShoveFailingObstacle() const { return shoveFailingObstacle_; }
  void setShoveFailingObstacle(Item* item) {
    shoveFailingObstacle_ = item;
    shoveFailingObstacleWrites_++;
  }
  int getShoveFailingLayer() const { return shoveFailingLayer_; }
  void setShoveFailingLayer(int layer) {
    shoveFailingLayer_ = layer;
    shoveFailingLayerWrites_++;
  }
  int64_t getShoveFailingObstacleWrites() const { return shoveFailingObstacleWrites_; }
  int64_t getShoveFailingLayerWrites() const { return shoveFailingLayerWrites_; }
  std::vector<Item*>& getShoveCacheObstacles() { return shoveCacheObstacles_; }
  /// The shove check cache of the calling thread.
  optimize::ShoveCheckCache* getShoveChecks();
  /// Unique per board instance (replaces Java's WeakReference identity in ShoveCheckCache).
  uint64_t instanceSerial() const { return instanceSerial_; }

 private:
  bool removeItemsAndPullTightImpl(const std::vector<Item*>& itemList, int tidyWidth,
                                   int pullTightAccuracy);
  static bool containsTraceTail(Item& item, const std::vector<int>& exceptNetNoArr);
  void clearShoveFailingObstacle();
  bool isPlaneOnPowerLayer(const Item& item) const;

  static constexpr int PULL_TIGHT_TIME_LIMIT = 2000;

  Item* shoveFailingObstacle_ = nullptr;
  int shoveFailingLayer_ = -1;
  int64_t shoveFailingObstacleWrites_ = 0;
  int64_t shoveFailingLayerWrites_ = 0;
  std::vector<Item*> shoveCacheObstacles_;
  RoutingBoard(const RoutingBoard& source, CopyTag tag);
  const uint64_t instanceSerial_;
  std::unique_ptr<autoroute::maze::AutorouteEngine> autorouteEngine_;
};

}  // namespace freerouting::board::facade
