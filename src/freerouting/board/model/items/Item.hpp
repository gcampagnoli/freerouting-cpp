#pragma once
// Port of app.freerouting.board.model.items.Item
//
// Lifetime: items are owned by std::shared_ptr (the board's UndoableObjects and the undo history
// hold them). Every other reference is a raw Item*; removed items are parked in the board's
// graveyard so raw pointers held by algorithms stay valid (see PORTING.md).
//
// Collections: Java TreeSet<Item> (natural order = descending id) is ItemSet.
//
// Constness: the search tree interfaces are const, but Java computes and caches tree shapes on
// demand. Items are never const objects, so the const entry points cast constness away.
//
// GUI-only methods (printInfo, getHoverInfo, the ObjectOutputStream write) are not ported.

#include "freerouting/board/actions/ItemSearchTreesInfo.hpp"
#include "freerouting/board/model/items/BoardItemType.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/searchtree/SearchTreeObject.hpp"
#include "freerouting/datastructures/ComparableObject.hpp"
#include "freerouting/datastructures/UndoableObjects.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::autoroute {
class ItemAutorouteInfo;
}
namespace freerouting::drc {
class ClearanceViolation;
}
namespace freerouting::rules {
class Net;
}
namespace freerouting::board::actions {
class ItemSelectionFilter;
}
namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::searchtree {
class ShapeSearchTree;
}

namespace freerouting::board::model::items {

class Item;
class DrillItem;
class Trace;
class Pin;

/// Java TreeSet<Item>: ordered by Item.compareTo (descending id).
using ItemSet = std::set<Item*, datastructures::ComparableLess>;
using ItemPtr = std::shared_ptr<Item>;

/// Java Point equality helper: false if b is null (a must not be null, as in Java).
inline bool pointEquals(const geometry::planar::PointPtr& a, const geometry::planar::PointPtr& b);

/// Basic class of the items on a board.
class Item : public searchtree::SearchTreeObject,
             public datastructures::UndoableObjects::Storable,
             public std::enable_shared_from_this<Item> {
 public:
  using FixedState = structure::FixedState;
  using TileShapes = std::vector<geometry::planar::TileShapePtr>;
  using LeafPtr = datastructures::ShapeTree::LeafPtr;

  enum class StopConnectionOption { NONE, FANOUT_VIA, VIA };

  Item(std::vector<int> netNumbers, int clearanceClassIndex, int id, int componentId,
       FixedState fixedState, facade::BasicBoard* board);
  ~Item() override;

  Item(const Item&) = delete;
  Item& operator=(const Item&) = delete;

  Item* asItem() override { return this; }
  const Item* asItem() const override { return this; }

  /// The board this item is on (Java transient field).
  facade::BasicBoard* board;
  /// The smallest clearance found by clearanceViolations (-1 if none).
  double smallestClearance = -1.0;
  /// The nets this item belongs to.
  std::vector<int> netNumbers;

  // --- identity -------------------------------------------------------------------------
  int compareTo(const datastructures::ComparableObject& other) const override;
  int getId() const override { return id_; }
  BoardItemType getBoardItemType() const;
  /// Simple class name, lower case (Java getClass().getSimpleName()).
  virtual std::string className() const = 0;
  virtual std::string toString() const;

  // --- nets -----------------------------------------------------------------------------
  bool containsNet(int netNumber) const;
  bool isObstacle(int netNumber) const override { return !containsNet(netNumber); }
  /// True if this item is an obstacle to other.
  virtual bool isObstacle(const Item& other) const = 0;
  bool isTraceObstacle(int netNumber) const override {
    return planeEscapeObstacle_ || !containsNet(netNumber);
  }
  using searchtree::SearchTreeObject::isTraceObstacle;
  bool isPlaneEscapeObstacle() const { return planeEscapeObstacle_; }
  void setPlaneEscapeObstacle(bool value) { planeEscapeObstacle_ = value; }
  bool sharesNet(const Item& other) const { return sharesNetNo(other.netNumbers); }
  bool sharesNetNo(const std::vector<int>& netNumbers) const;
  int netCount() const { return static_cast<int>(netNumbers.size()); }
  int getNetNumber(int no) const { return netNumbers[static_cast<size_t>(no)]; }
  bool removeFromNet(int netNumber);
  void assignNetNo(int netNumber);
  void assignNetNumbers(const std::vector<int>& netNumbers);
  bool netsNormal() const;
  bool netsEqual(const Item& other) const { return netsEqual(other.netNumbers); }
  bool netsEqual(const std::vector<int>& netNumbers) const;
  bool hasIgnoredNets() const;
  std::vector<rules::Net*> getAllNets() const;
  std::string getAllNetNames() const;

  // --- shapes and search trees ----------------------------------------------------------
  /// Number of tile shapes of this item.
  virtual int tileShapeCount() const = 0;
  /// Tile shape number index (in the default search tree); nullptr if none.
  virtual geometry::planar::TileShapePtr getTileShape(int index);
  int treeShapeCount(const datastructures::ShapeTree& tree) const override;
  geometry::planar::TileShapePtr getTreeShape(const datastructures::ShapeTree& tree,
                                              int index) const override;
  geometry::planar::TileShapePtr getTreeShape(const datastructures::ShapeTree& tree, int index);
  int shapeLayer(int index) const override = 0;
  void setSearchTreeEntries(std::vector<LeafPtr> entries,
                            const datastructures::ShapeTree& tree) override;
  /// The entries in tree; nullptr if the item is not in tree (Java null).
  std::vector<LeafPtr>* getSearchTreeEntries(const datastructures::ShapeTree& tree);
  void setPrecalculatedTreeShapes(TileShapes shapes, const searchtree::ShapeSearchTree& tree);
  void clearSearchTreeEntries() { searchTreesInfo_.reset(); }
  /// Port only (board deep copy): the precalculated shapes for tree, without calculating them;
  /// nullptr if none.
  const TileShapes* peekPrecalculatedTreeShapes(const datastructures::ShapeTree& tree) const {
    return searchTreesInfo_ ? searchTreesInfo_->getPrecalculatedTreeShapes(tree) : nullptr;
  }
  /// Port only (board deep copy): adopts the tree shapes of the copied item.
  void seedPrecalculatedTreeShapes(TileShapes shapes, const datastructures::ShapeTree& tree) {
    if (!searchTreesInfo_) searchTreesInfo_.emplace();
    searchTreesInfo_->setPrecalculatedTreeShapes(std::move(shapes), tree);
  }

  virtual bool isOnLayer(int layer) const = 0;
  virtual int firstLayer() const = 0;
  virtual int lastLayer() const = 0;
  bool sharesLayer(const Item& other) const;
  int firstCommonLayer(const Item& other) const;
  int lastCommonLayer(const Item& other) const;
  virtual geometry::planar::IntBoxPtr boundingBox() const = 0;

  // --- board membership -----------------------------------------------------------------
  bool isOnTheBoard() const { return onTheBoard_; }
  void setOnTheBoard(bool value) { onTheBoard_ = value; }
  /// Copy of this item with a new id (id <= 0: generate a new one).
  virtual ItemPtr copy(int id) const = 0;
  /// Java clone(): copy with the same id, used for undo.
  std::shared_ptr<datastructures::UndoableObjects::Storable> clone() const override;

  // --- transformations ------------------------------------------------------------------
  virtual void translateBy(const geometry::planar::Vector& vector) = 0;
  virtual void turn90Degree(int factor, const geometry::planar::IntPoint& pole) = 0;
  virtual void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) = 0;
  virtual void changePlacementSide(const geometry::planar::IntPoint& pole) = 0;
  /// Translates the item on the board (with undo, search tree update and notification).
  virtual void moveBy(const geometry::planar::Vector& vector);

  // --- component ------------------------------------------------------------------------
  int getComponentId() const { return componentId; }
  /// Name of the component of this item; nullopt if none.
  std::optional<std::string> componentName() const;
  virtual void assignComponentId(int id);

  // --- clearance ------------------------------------------------------------------------
  int clearanceViolationCount();
  virtual std::vector<drc::ClearanceViolation> clearanceViolations();
  int clearanceClassIndex() const { return clearanceClassIndex_; }
  void setClearanceClassIndex(int index);
  void changeClearanceClassIndex(int index);

  // --- connectivity ---------------------------------------------------------------------
  /// True if this item implements Java's Connectable interface.
  virtual bool isConnectableType() const { return false; }
  /// Connectable.getTraceConnectionShape; nullptr for non-connectable items.
  virtual geometry::planar::TileShapePtr getTraceConnectionShape(
      const searchtree::ShapeSearchTree& tree, int index) {
    (void)tree;
    (void)index;
    return nullptr;
  }
  ItemSet getAllContacts();
  ItemSet getAllContacts(int layer);
  bool isConnected() { return !getAllContacts().empty(); }
  bool isConnectedOnLayer(int layer) { return !getAllContacts(layer).empty(); }
  /// Contacts of this item with other items of the same net at the end points / centers.
  virtual ItemSet getNormalContacts();
  /// Point where this item and other touch normally; nullptr if none.
  virtual geometry::planar::PointPtr normalContactPoint(Item& other);
  /// Double dispatch helpers of normalContactPoint.
  virtual geometry::planar::PointPtr normalContactPointWith(Trace& other);
  virtual geometry::planar::PointPtr normalContactPointWith(DrillItem& other);
  ItemSet getConnectedSet(int netNumber) { return getConnectedSet(netNumber, false); }
  ItemSet getConnectedSet(int netNumber, bool stopAtPlane);
  virtual bool isOverlap() { return false; }
  ItemSet getUnconnectedSet(int netNumber);
  ItemSet getConnectionItems() { return getConnectionItems(StopConnectionOption::NONE); }
  ItemSet getConnectionItems(StopConnectionOption stopOption);
  virtual bool isTail() { return false; }
  virtual std::vector<geometry::planar::PointPtr> getRatsnestCorners() { return {}; }
  bool isFanoutVia(const ItemSet* ignoreItems);
  bool isConnectable() const { return isConnectableType() && netCount() > 0; }

  // --- fixed state ----------------------------------------------------------------------
  virtual bool validate();
  bool isUserFixed() const;
  bool isDeletionForbidden() const;
  virtual bool isShoveFixed() const;
  FixedState getFixedState() const { return fixedState_; }
  void setFixedState(FixedState fixedState);
  virtual bool isDrillable(int netNumber) const {
    (void)netNumber;
    return false;
  }
  void unfix() { unfix(false); }
  void unfixByUser() { unfix(true); }
  virtual bool isPreservedRoute() const { return structure::isPreservedRoute(fixedState_); }
  virtual bool isRoutable() const { return false; }

  // --- selection ------------------------------------------------------------------------
  virtual bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const = 0;

  // --- derived data ---------------------------------------------------------------------
  autoroute::ItemAutorouteInfo& getAutorouteInfo();
  autoroute::ItemAutorouteInfo* getAutorouteInfoPur() const { return autorouteInfo_.get(); }
  virtual void clearAutorouteInfo() { autorouteInfo_.reset(); }
  virtual void clearDerivedData();

  /// Java Item.getConnectedSetRecu / isCycleRecu (package private).
  virtual void getConnectedSetRecu(ItemSet& result, int netNumber, bool stopAtPlane);
  virtual bool isCycleRecu(ItemSet& visitedItems, Item* searchItem, Item* comeFromItem, bool ignoreAreas);

 protected:
  /// Calculates the tree shapes of this item for searchTree (visitor dispatch).
  virtual TileShapes calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) = 0;
  bool isSelectedByFixedFilter(const actions::ItemSelectionFilter& filter) const;

  int componentId;

 private:
  static constexpr double PROTECT_FANOUT_LENGTH = 400;

  const TileShapes* getPrecalculatedTreeShapes(const datastructures::ShapeTree& tree);
  std::vector<Item*> normalContactsForWalk();
  void unfix(bool includeInputFixed);
  void noteIfPreservedChanged(std::optional<FixedState> oldState);
  static bool overlapsBeyond(const geometry::planar::TileShape& shape1,
                             const geometry::planar::TileShape& shape2, double depth);
  double calculateClearanceBetweenTwoShapes(const geometry::planar::TileShape& rawShape1,
                                            const geometry::planar::TileShape& rawShape2,
                                            double minimumClearance, int clComp1,
                                            int clComp2) const;

  const int id_;
  int clearanceClassIndex_;
  std::optional<actions::ItemSearchTreesInfo> searchTreesInfo_;
  FixedState fixedState_;
  bool onTheBoard_ = false;
  std::shared_ptr<autoroute::ItemAutorouteInfo> autorouteInfo_;
  bool planeEscapeObstacle_ = false;
};

}  // namespace freerouting::board::model::items

#include "freerouting/geometry/planar/Point.hpp"

namespace freerouting::board::model::items {
inline bool pointEquals(const geometry::planar::PointPtr& a, const geometry::planar::PointPtr& b) {
  return b != nullptr && a->equals(*b);
}
}  // namespace freerouting::board::model::items
