#pragma once
// Port of app.freerouting.board.facade.BasicBoard (with BoardItemRepository,
// BoardConnectivityQueries and BoardSnapshotManager folded in as private helpers).
//
// Ownership: the board owns its rules, library, layer structure and communication. Items are
// owned by std::shared_ptr in itemList (and its undo history); removed items are additionally
// parked in a graveyard so raw Item* held by algorithms never dangle (see PORTING.md).
//
// Not ported: Java serialization (serialize / deserialize / clone / readObject). getHash is a
// deterministic hash of the traces and vias instead of an MD5 of the serialized objects.

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/datastructures/UndoableObjects.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <array>
#include <climits>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace freerouting::drc {
class NetRoutingLedger;
class ClearanceBaseline;
}  // namespace freerouting::drc
namespace freerouting::board::model::items {
class Pin;
class Via;
class Trace;
class ObstacleArea;
class ViaObstacleArea;
class WireObstacleArea;
class ComponentObstacleArea;
class ComponentOutline;
class ConductionArea;
}  // namespace freerouting::board::model::items
namespace freerouting::board::model::trace {
class PolylineTrace;
}
namespace freerouting::board::model::structure {
class BoardOutline;
}

namespace freerouting::board::facade {

class RoutingBoard;

/// Provides basic functionality of a board with geometric items.
class BasicBoard {
 public:
  using Item = model::items::Item;
  using ItemSet = model::items::ItemSet;
  using FixedState = model::structure::FixedState;
  using Pin = model::items::Pin;
  using Via = model::items::Via;
  using Trace = model::items::Trace;
  using PolylineTrace = model::trace::PolylineTrace;
  using ConductionArea = model::items::ConductionArea;
  using BoardOutline = model::structure::BoardOutline;
  using ObjectSet = searchtree::ObjectSet;

  enum class DominantSide { FRONT, BACK, NONE };

  BasicBoard(geometry::planar::IntBoxPtr boundingBox,
             model::structure::LayerStructurePtr layerStructure,
             const std::vector<geometry::planar::PolylineShapePtr>& outlineShapes,
             int outlineClClassNo, std::unique_ptr<rules::BoardRules> rules,
             std::unique_ptr<state::Communication> communication);
  virtual ~BasicBoard();
  BasicBoard(const BasicBoard&) = delete;
  BasicBoard& operator=(const BasicBoard&) = delete;

  datastructures::UndoableObjects itemList;
  model::structure::Components components;
  const std::unique_ptr<rules::BoardRules> rules;
  /// Shared by board copies (Java copies it; the library is not changed after loading).
  const std::shared_ptr<core::library::BoardLibrary> library;
  const model::structure::LayerStructurePtr layerStructure;
  const std::unique_ptr<state::Communication> communication;
  geometry::planar::IntBoxPtr boundingBox;
  std::unique_ptr<searchtree::SearchTreeManager> searchTreeManager;

  int preExistingClearanceViolationsCount = 0;
  int unfixableClearanceViolationsCount = 0;
  std::optional<std::set<int>> ruleBlockedPins;
  std::optional<std::set<int>> tolerancePins;
  std::shared_ptr<drc::ClearanceBaseline> clearanceBaseline;
  std::shared_future<void> postLoadFuture;

  // --- caches, revisions ----------------------------------------------------------------
  /// Normal contacts of item, cached per content version.
  const ItemSet& cachedNormalContacts(Item& item);
  drc::NetRoutingLedger& routingLedger();
  int getRevision() const { return revision_; }
  void incrementRevision();
  void incrementRevision(Item& item);
  void noteChange(Item& item);
  void noteChange(const geometry::planar::IntBox& box, int firstLayer, int lastLayer);
  void noteUnknownChange();
  bool changedSince(int sinceRevision, int layer, const geometry::planar::IntBox& box);
  int64_t getNetAssignmentChangeCount() const { return netAssignmentChangeCount_; }
  void noteNetAssignmentChanged();
  /// Deterministic hash of the traces and vias (Java: MD5 of the serialized objects).
  std::string getHash();
  int diffTraces(BasicBoard& compareTo);

  // --- insertion ------------------------------------------------------------------------
  PolylineTrace* insertTraceWithoutCleaning(const geometry::planar::PolylinePtr& polyline,
                                            int layer, int halfWidth,
                                            const std::vector<int>& netNumbers, int clearanceClass,
                                            FixedState fixedState);
  void insertTrace(const geometry::planar::PolylinePtr& polyline, int layer, int halfWidth,
                   const std::vector<int>& netNumbers, int clearanceClass, FixedState fixedState);
  void insertTrace(const std::vector<geometry::planar::PointPtr>& points, int layer, int halfWidth,
                   const std::vector<int>& netNumbers, int clearanceClassIndex,
                   FixedState fixedState);
  Via* insertVia(core::library::Padstack* padstack, const geometry::planar::PointPtr& center,
                 const std::vector<int>& netNumbers, int clearanceClassIndex,
                 FixedState fixedState, bool attachAllowed);
  Via* insertEscapeVia(core::library::Padstack* padstack, const geometry::planar::PointPtr& center,
                       const std::vector<int>& netNumbers, int clearanceClassIndex,
                       FixedState fixedState, int smdLayer);
  Pin* insertPin(int componentId, int pinIndex, const std::vector<int>& netNumbers,
                 int clearanceClassIndex, FixedState fixedState);
  model::items::ObstacleArea* insertObstacle(const geometry::planar::AreaPtr& area, int layer,
                                             int clearanceClassIndex, FixedState fixedState);
  model::items::ObstacleArea* insertObstacle(const geometry::planar::AreaPtr& area, int layer,
                                             const std::vector<int>& netNumbers,
                                             int clearanceClassIndex, int componentId,
                                             const std::string& name, FixedState fixedState);
  model::items::ObstacleArea* insertObstacle(const geometry::planar::AreaPtr& area, int layer,
                                             const geometry::planar::VectorPtr& translation,
                                             double rotationInDegree, bool sideChanged,
                                             int clearanceClassIndex, int componentId,
                                             const std::string& name, FixedState fixedState);
  model::items::ViaObstacleArea* insertViaObstacle(const geometry::planar::AreaPtr& area,
                                                   int layer, int clearanceClassIndex,
                                                   FixedState fixedState);
  model::items::ViaObstacleArea* insertViaObstacle(const geometry::planar::AreaPtr& area,
                                                   int layer,
                                                   const geometry::planar::VectorPtr& translation,
                                                   double rotationInDegree, bool sideChanged,
                                                   int clearanceClassIndex, int componentId,
                                                   const std::string& name,
                                                   FixedState fixedState);
  model::items::WireObstacleArea* insertWireObstacle(const geometry::planar::AreaPtr& area,
                                                     int layer, int clearanceClassIndex,
                                                     FixedState fixedState);
  model::items::WireObstacleArea* insertWireObstacle(
      const geometry::planar::AreaPtr& area, int layer,
      const geometry::planar::VectorPtr& translation, double rotationInDegree, bool sideChanged,
      int clearanceClassIndex, int componentId, const std::string& name, FixedState fixedState);
  model::items::ComponentObstacleArea* insertComponentObstacle(
      const geometry::planar::AreaPtr& area, int layer, int clearanceClassIndex,
      FixedState fixedState);
  model::items::ComponentObstacleArea* insertComponentObstacle(
      const geometry::planar::AreaPtr& area, int layer,
      const geometry::planar::VectorPtr& translation, double rotationInDegree, bool sideChanged,
      int clearanceClassIndex, int componentId, const std::string& name, FixedState fixedState);
  model::items::ComponentOutline* insertComponentOutline(
      const geometry::planar::AreaPtr& area, bool isFront,
      const geometry::planar::VectorPtr& translation, double rotationInDegree, int componentId,
      bool isCourtyard, bool isFabrication, bool isClosed, FixedState fixedState);
  ConductionArea* insertConductionArea(const geometry::planar::AreaPtr& area, int layer,
                                       const std::vector<int>& netNumbers,
                                       int clearanceClassIndex, bool isObstacle,
                                       FixedState fixedState);
  BoardOutline* insertOutline(const std::vector<geometry::planar::PolylineShapePtr>& outlineShapes,
                              int clearanceClassIndex);
  /// Inserts item (owned by a shared_ptr) into the board.
  void insertItem(const model::items::ItemPtr& item);
  void expandBoundingBoxToIncludeAllItems();

  // --- removal --------------------------------------------------------------------------
  void removeItem(Item& item);
  void detachItemForMove(Item& item);
  /// False if some items could not be removed because they are fixed.
  template <class Collection>
  bool removeItems(const Collection& items) {
    bool result = true;
    for (Item* currentItem : items) {
      if (currentItem->isDeletionForbidden() || currentItem->isUserFixed()) {
        result = false;
      } else {
        removeItem(*currentItem);
      }
    }
    return result;
  }
  bool removeIfCycle(Trace& trace);
  void deleteAllTracksAndVias();
  void unfillConductionAreas();

  // --- queries --------------------------------------------------------------------------
  BoardOutline* getOutline();
  void invalidateEdgePinNetCache();
  /// nullptr if no item with id exists.
  Item* getItem(int id);
  /// All items in item list order.
  std::vector<Item*> getItems() const;
  std::vector<Item*> getConnectableItems(int netNumber);
  int connectableItemCount(int netNumber);
  std::vector<Item*> getComponentItems(int componentId) const;
  std::vector<Pin*> getComponentPins(int componentId) const;
  /// nullptr if not found.
  Pin* getPin(int componentId, int pinIndex) const;
  std::vector<ConductionArea*> getConductionAreas() const;
  ItemSet powerLayerPlanes(const std::vector<Item*>& items) const;
  std::vector<Pin*> getPins() const;
  int getPinCount() const;
  std::vector<Pin*> getSmdPins() const;
  std::vector<Via*> getVias() const;
  int getViaCount() const;
  std::vector<Trace*> getTraces() const;
  double cumulativeTraceLength() const;
  std::vector<ItemSet> getConnectedSets(int netNumber);
  int getNon45DegreeTraceCount() const;

  // --- trace maintenance ----------------------------------------------------------------
  bool combineTraces(int netNumber);
  bool normalizeTraces(int netNumber);
  bool normalizeAllTraces();
  bool splitTraces(const geometry::planar::PointPtr& location, int layer, int netNumber);
  /// Trace tail at location; nullptr if none.
  Trace* getTraceTail(const geometry::planar::PointPtr& location, int layer,
                      const std::vector<int>& netNumbers);
  /// Java makeConductive: replaces area by a conduction area of netNumber.
  Item* makeConductive(model::items::ObstacleArea& area, int netNumber);

  // --- geometric queries ----------------------------------------------------------------
  ObjectSet overlappingObjects(const geometry::planar::ConvexShape& shape, int layer);
  ItemSet overlappingItemsWithClearance(const geometry::planar::ConvexShape& shape, int layer,
                                        const std::vector<int>& ignoreNetNos, int clearanceClass);
  ItemSet overlappingItems(const geometry::planar::Area& area, int layer);
  bool checkShape(const geometry::planar::Area& shape, int layer,
                  const std::vector<int>& netNumbers, int clearanceClassIndex);
  bool checkTraceShape(const geometry::planar::TileShapePtr& shape, int layer,
                       const std::vector<int>& netNumbers, int clearanceClassIndex,
                       const std::set<Pin*, datastructures::ComparableLess>* contactPins);
  bool checkPolylineTrace(const geometry::planar::PolylinePtr& polyline, int layer,
                          int penHalfWidth, const std::vector<int>& netNumbers,
                          int clearanceClassIndex);
  int getLayerCount() const { return layerStructure->count(); }
  ItemSet pickItems(const geometry::planar::PointPtr& location, int layer,
                    const actions::ItemSelectionFilter* filter);
  bool contains(const geometry::planar::Point& point) const;
  int clearanceValue(int class1, int class2, int layer) const;
  int getMaxTraceHalfWidth() const { return maxTraceHalfWidth_; }
  int getMinTraceHalfWidth() const { return minTraceHalfWidth_; }
  const geometry::planar::IntBoxPtr& getBoundingBox() const { return boundingBox; }
  geometry::planar::IntBoxPtr getBoundingBox(const std::vector<Item*>& items) const;

  // --- graphics update box / observers --------------------------------------------------
  void resetGraphicsUpdateBox();
  const geometry::planar::IntBoxPtr& getGraphicsUpdateBox() const { return updateBox_; }
  void joinGraphicsUpdateBox(const geometry::planar::IntBox& box);
  void startNotifyObservers();
  void endNotifyObservers();
  bool observersActive() const;

  // --- undo -----------------------------------------------------------------------------
  virtual void additionalUpdateAfterChange(Item& item) { (void)item; }
  bool undo(std::set<int>* changedNets);
  bool redo(std::set<int>* changedNets);
  void generateSnapshot();
  bool popSnapshot();

  /// Java takes the AutorouteControl; only its layerActive array is used.
  void areThereItemsOnInactiveLayer(const std::vector<bool>& layerActive);
  void awaitPostLoad();

  /// Releases removed items that are no longer referenced by the undo history. Only call at
  /// points where no algorithm holds raw pointers to removed items.
  void clearGraveyard();

  // --- RoutingBoard hooks (replace Java "board instanceof RoutingBoard") ----------------------
  /// This board as RoutingBoard; nullptr for a plain BasicBoard.
  virtual RoutingBoard* asRoutingBoard() { return nullptr; }
  /// Clip shape for trace normalization (RoutingBoard: its changed area); nullptr if none.
  virtual geometry::planar::IntOctagonPtr normalizeClipShape(int layer) const {
    (void)layer;
    return nullptr;
  }
  /// RoutingBoard.joinChangedArea; no-op for a plain BasicBoard.
  virtual void joinChangedArea(const geometry::planar::FloatPoint& point, int layer) {
    (void)point;
    (void)layer;
  }

 protected:
  struct CopyTag {};
  /// Java deserialization of a serialized board (RoutingBoard::deepCopy): rules, components and
  /// communication are copied, the items cloned with their ids and inserted into new search
  /// trees in id order (Java readObject), the library shared. Transient state starts fresh.
  BasicBoard(const BasicBoard& source, CopyTag);

 private:
  static constexpr int MAX_NORMALIZE_ITERATIONS = 2000;
  static constexpr int CHANGE_JOURNAL_SIZE = 1024;

  void journalChange(const geometry::planar::IntBoxPtr& box, int firstLayer, int lastLayer);
  void applyUndoRedoSideEffects(const datastructures::UndoableObjects::ObjectList& cancelledObjects,
                                const datastructures::UndoableObjects::ObjectList& restoredObjects,
                                std::set<int>* changedNets);
  void removeItemFromRepository(Item& item, bool forMove);
  void bury(Item& item);
  std::string netNameForLog(int netNumber) const;
  static void keepJunctionVias(ItemSet& connectionItems);
  const std::map<int, std::vector<Item*>>& getConnectableIndex();

  std::unique_ptr<drc::NetRoutingLedger> routingLedger_;
  std::unordered_map<const Item*, ItemSet> normalContactCache_;
  int64_t normalContactCacheVersion_ = -1;
  std::set<int> normalizeSuppressedNetNos_;
  int revision_ = 0;
  std::vector<int> changeRevisions_;
  std::vector<geometry::planar::IntBoxPtr> changeBoxes_;
  std::vector<int> changeFirstLayers_;
  std::vector<int> changeLastLayers_;
  geometry::planar::IntBoxPtr pendingBox_;
  int pendingFirstLayer_ = INT_MAX;
  int pendingLastLayer_ = INT_MIN;
  bool pendingUnknown_ = false;
  bool journalEnabled_ = false;
  int64_t netAssignmentChangeCount_ = 0;
  geometry::planar::IntBoxPtr updateBox_;
  int maxTraceHalfWidth_ = 1000;
  int minTraceHalfWidth_ = 10000;

  // BoardItemRepository caches
  BoardOutline* outline_ = nullptr;
  int64_t outlineStamp_ = -1;
  std::unordered_map<int, Item*> idMap_;
  int64_t idMapStamp_ = -1;
  // BoardConnectivityQueries cache
  std::map<int, std::vector<Item*>> connectableItemsByNet_;
  int64_t connectableItemsStamp_ = -1;

  /// Removed items kept alive for raw pointer holders.
  std::vector<model::items::ItemPtr> graveyard_;
};

}  // namespace freerouting::board::facade
