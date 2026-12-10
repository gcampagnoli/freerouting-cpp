#pragma once
// Port of app.freerouting.board.searchtree.ShapeSearchTree
//
// Collections: Java Collection<TreeEntry> parameters are std::vector<TreeEntry>& (appended to);
// Set<SearchTreeObject> / Set<Item> are ordered sets (Java TreeSet, natural order).
//
// The autoroute room methods (completeShape, restrainShape, divideLargeRoom) are implemented in
// ShapeSearchTreeRooms.cpp.

#include "freerouting/board/searchtree/ExactCopper.hpp"
#include "freerouting/board/searchtree/SearchTreeObject.hpp"
#include "freerouting/datastructures/ComparableObject.hpp"
#include "freerouting/datastructures/MinAreaTree.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
class DrillItem;
class Pin;
class ObstacleArea;
}  // namespace freerouting::board::model::items
namespace freerouting::board::model::trace {
class PolylineTrace;
}
namespace freerouting::board::model::structure {
class BoardOutline;
}
namespace freerouting::autoroute::expansion {
class IncompleteFreeSpaceExpansionRoom;
}

namespace freerouting::board::searchtree {

/// Java TreeSet<SearchTreeObject>.
using ObjectSet = std::set<SearchTreeObject*, datastructures::ComparableLess>;

/// Elementary geometric search functions making direct use of the MinAreaTree.
class ShapeSearchTree : public datastructures::MinAreaTree {
 public:
  using TreeEntry = datastructures::ShapeTree::TreeEntry;
  using TileShapes = std::vector<geometry::planar::TileShapePtr>;
  using Item = model::items::Item;
  using ItemSet = std::set<Item*, datastructures::ComparableLess>;
  using PolylineTrace = model::trace::PolylineTrace;

  ShapeSearchTree(const geometry::planar::ShapeBoundingDirections& directions,
                  facade::BasicBoard* board, int compensatedClearanceClassNo);

  /// Java getClass().getSimpleName().
  virtual std::string className() const { return "ShapeSearchTree"; }
  /// Java getKey: "<Class>_<Directions>_cc<n>".
  static std::string getKey(const ShapeSearchTree& searchTree,
                            const geometry::planar::ShapeBoundingDirections& directions,
                            int clearanceClass);
  std::string toString() const { return key; }

  const int compensatedClearanceClassNo;
  /// Set by the subclass constructors (depends on className()).
  std::string key;

  bool isClearanceCompensationUsed() const { return compensatedClearanceClassNo > 0; }
  int clearanceCompensationValue(int clearanceClassIndex, int layer) const;
  int additionalClearance(int firstClass, int secondClass, int layer) const;

  void changeEntries(PolylineTrace& obj, const geometry::planar::Polyline& newPolyline,
                     int keepAtStartCount, int keepAtEndCount);
  void mergeEntriesInFront(PolylineTrace& fromTrace, PolylineTrace& toTrace,
                           const geometry::planar::Polyline& joinedPolyline, int fromEntryNo,
                           int toEntryNo);
  void mergeEntriesAtEnd(PolylineTrace& fromTrace, PolylineTrace& toTrace,
                         const geometry::planar::Polyline& joinedPolyline, int fromEntryNo,
                         int toEntryNo);
  void reuseEntriesAfterCutout(PolylineTrace& fromTrace, PolylineTrace& startPiece,
                               PolylineTrace& endPiece);

  // --- overlap queries --------------------------------------------------------------------
  void overlappingObjects(const geometry::planar::ConvexShape* shape, int layer,
                          const std::vector<int>& ignoreNetNos, ObjectSet* obstacles) const;
  ObjectSet overlappingObjects(const geometry::planar::ConvexShape* shape, int layer,
                               const std::function<bool(SearchTreeObject*)>& accept) const;
  ObjectSet overlappingObjects(const geometry::planar::ConvexShape* shape, int layer) const;
  /// nullopt if area is not in this tree (Java null).
  std::optional<ObjectSet> overlappingObjectsWithPointIn(
      Item& area, int layer,
      const std::function<std::optional<std::vector<geometry::planar::PointPtr>>(
          SearchTreeObject*)>& points,
      const std::function<bool(SearchTreeObject*)>& byShape);

  void overlappingTreeEntries(const geometry::planar::ConvexShape* shape, int layer,
                              std::vector<TreeEntry>& treeEntries) const;
  void overlappingTreeEntries(const geometry::planar::ConvexShape* shape, int layer,
                              const std::vector<int>& ignoreNetNos,
                              std::vector<TreeEntry>& treeEntries) const;

  void overlappingTreeEntriesWithClearance(const geometry::planar::ConvexShape* shape, int layer,
                                           const std::vector<int>& ignoreNetNos,
                                           int clearanceClassIndex,
                                           std::vector<TreeEntry>& obstacleEntries,
                                           const Item* obstaclesOf = nullptr,
                                           ExactCopperPtr exactQuery = nullptr) const;
  void overlappingTreeEntriesWithClearanceExact(const geometry::planar::ConvexShape* shape,
                                                int layer, const std::vector<int>& ignoreNetNos,
                                                int clearanceClassIndex,
                                                std::vector<TreeEntry>& obstacleEntries,
                                                const geometry::planar::Shape* exactShape) const;
  std::vector<TreeEntry> overlappingTreeEntriesWithClearance(
      const geometry::planar::ConvexShape* shape, int layer, const std::vector<int>& ignoreNetNos,
      int clearanceClassIndex, const Item* obstaclesOf = nullptr,
      ExactCopperPtr exactQuery = nullptr) const;

  void overlappingObjectsWithClearance(const geometry::planar::ConvexShape* shape, int layer,
                                       const std::vector<int>& ignoreNetNos,
                                       int clearanceClassIndex, ObjectSet& obstacles) const;
  void overlappingItemsWithClearance(const geometry::planar::ConvexShape* shape, int layer,
                                     const std::vector<int>& ignoreNetNos, int clearanceClassIndex,
                                     ItemSet& obstacles,
                                     const geometry::planar::Shape* exactShape = nullptr) const;
  ItemSet overlappingItemsWithClearance(const geometry::planar::ConvexShape* shape, int layer,
                                        const std::vector<int>& ignoreNetNos,
                                        int clearanceClassIndex,
                                        const geometry::planar::Shape* exactShape = nullptr) const;

  /// Java copperApart; queryCopper / queryCopperKnown are the one-element holder arrays.
  bool copperApart(const geometry::planar::ConvexShape* queryShape, bool queryIsCopper,
                   ExactCopperPtr& queryCopper, bool& queryCopperKnown,
                   datastructures::ShapeTree::Storable* entryObject, int entryIndex,
                   const geometry::planar::TileShapePtr& entryTile, int clearance) const;
  ExactCopperPtr exactCopperOf(SearchTreeObject* treeObject, int index) const;

  static bool enlargedSimplexApart(const geometry::planar::IntOctagon* queryOctagon,
                                   const geometry::planar::TileShape& entryShape,
                                   int halfClearance);
  static bool boundingOctagonsApart(const geometry::planar::ConvexShape& a,
                                    const geometry::planar::ConvexShape& b);

  void reduceTraceShapeAtTiePin(model::items::Pin& tiePin, PolylineTrace& trace);
  void changeItemShape(Item& item, int shapeIndex, geometry::planar::TileShapePtr newShape);

  // --- tree shape calculation (visitor targets of Item::calculateTreeShapes) -----------------
  virtual TileShapes calculateTreeShapes(model::items::DrillItem& drillItem);
  virtual TileShapes calculateTreeShapes(model::items::ObstacleArea& obstacleArea);
  virtual TileShapes calculateTreeShapes(model::structure::BoardOutline& boardOutline);
  TileShapes calculateTreeShapes(PolylineTrace& trace);

  int drillHoleClearanceDelta(model::items::DrillItem& drillItem,
                              const geometry::planar::Shape* shape, int layer) const;
  virtual geometry::planar::TileShapePtr offsetShape(const geometry::planar::Polyline& polyline,
                                                     int halfWidth, int no) const;
  virtual TileShapes offsetShapes(const geometry::planar::Polyline& polyline, int halfWidth,
                                  int fromNo, int toNo) const;

  bool validateEntries(Item& item) const;

  facade::BasicBoard* getBoard() const { return board; }

  // --- autoroute rooms ------------------------------------------------------------------
  using IncompleteRoomPtr = std::shared_ptr<autoroute::expansion::IncompleteFreeSpaceExpansionRoom>;
  using IncompleteRooms = std::vector<IncompleteRoomPtr>;
  /// Restrains the shape of room to the free space not overlapping with trace obstacles of
  /// netNumber on the room layer. ignoreObject and ignoreShape may be nullptr.
  virtual IncompleteRooms completeShape(const autoroute::expansion::IncompleteFreeSpaceExpansionRoom& room,
                                        int netNumber, const SearchTreeObject* ignoreObject,
                                        const geometry::planar::TileShapePtr& ignoreShape);

 protected:
  int storedShapeLayer(const datastructures::ShapeTree::Storable& object, int index) const override;
  geometry::planar::ShapePtr drillHoleObstacle(model::items::DrillItem& drillItem) const;
  /// Divides a single large room into sections (Java divideLargeRoom).
  virtual IncompleteRooms divideLargeRoom(IncompleteRooms roomList,
                                          const geometry::planar::IntBox& boardBoundingBox);

  facade::BasicBoard* const board;

 private:
  static constexpr int DRILL_HOLE_CLEARANCE_MARGIN = 10;
  static constexpr int ENLARGED_OCTAGON_MARGIN = 2;

  void overlappingTreeEntriesUnlocked(const geometry::planar::ConvexShape* shape, int layer,
                                      const std::vector<int>& ignoreNetNos,
                                      std::vector<TreeEntry>& treeEntries,
                                      const Item* obstaclesOf, bool inLeafOrder) const;
  void overlappingTreeEntriesWithClearanceUnlocked(const geometry::planar::ConvexShape* shape,
                                                   int layer, const std::vector<int>& ignoreNetNos,
                                                   int clearanceClassIndex,
                                                   std::vector<TreeEntry>& obstacleEntries,
                                                   const Item* obstaclesOf,
                                                   const ExactCopperPtr& exactQuery) const;
  void changeItemShapeUnlocked(Item& item, int shapeIndex, geometry::planar::TileShapePtr newShape);
  IncompleteRooms restrainShape(const autoroute::expansion::IncompleteFreeSpaceExpansionRoom& incompleteRoom,
                                const geometry::planar::TileShape& obstacleShape);
};

/// Search tree optimized for 45 degree shapes (IntOctagon tree shapes).
class ShapeSearchTree45Degree : public ShapeSearchTree {
 public:
  ShapeSearchTree45Degree(facade::BasicBoard* board, int compensatedClearanceClassNo);
  std::string className() const override { return "ShapeSearchTree45Degree"; }
  using ShapeSearchTree::calculateTreeShapes;
  TileShapes calculateTreeShapes(model::items::DrillItem& drillItem) override;
  TileShapes calculateTreeShapes(model::items::ObstacleArea& obstacleArea) override;
  TileShapes calculateTreeShapes(model::structure::BoardOutline& outline) override;
  IncompleteRooms completeShape(const autoroute::expansion::IncompleteFreeSpaceExpansionRoom& room,
                                int netNumber, const SearchTreeObject* ignoreObject,
                                const geometry::planar::TileShapePtr& ignoreShape) override;
  geometry::planar::IntOctagonPtr calcOutsideRestrainedShape(const geometry::planar::IntOctagon& obstacleShape,
                                                            int obstacleLineNo,
                                                            const geometry::planar::IntOctagon& roomShape) const;
  geometry::planar::IntOctagonPtr calcInsideRestrainedShape(const geometry::planar::IntOctagon& obstacleShape,
                                                           int obstacleLineNo,
                                                           const geometry::planar::IntOctagon& roomShape) const;

 protected:
  IncompleteRooms divideLargeRoom(IncompleteRooms roomList,
                                  const geometry::planar::IntBox& boardBoundingBox) override;

 private:
  IncompleteRooms restrainShape(const autoroute::expansion::IncompleteFreeSpaceExpansionRoom& incompleteRoom,
                                const geometry::planar::IntOctagon& obstacleShape);
};

/// Search tree optimized for box shapes (IntBox tree shapes).
class ShapeSearchTree90Degree : public ShapeSearchTree {
 public:
  ShapeSearchTree90Degree(facade::BasicBoard* board, int compensatedClearanceClassNo);
  std::string className() const override { return "ShapeSearchTree90Degree"; }
  using ShapeSearchTree::calculateTreeShapes;
  TileShapes calculateTreeShapes(model::items::DrillItem& drillItem) override;
  TileShapes calculateTreeShapes(model::items::ObstacleArea& obstacleArea) override;
  TileShapes calculateTreeShapes(model::structure::BoardOutline& outline) override;
  geometry::planar::TileShapePtr offsetShape(const geometry::planar::Polyline& polyline,
                                             int halfWidth, int no) const override;
  TileShapes offsetShapes(const geometry::planar::Polyline& polyline, int halfWidth, int fromNo,
                          int toNo) const override;
  IncompleteRooms completeShape(const autoroute::expansion::IncompleteFreeSpaceExpansionRoom& room,
                                int netNumber, const SearchTreeObject* ignoreObject,
                                const geometry::planar::TileShapePtr& ignoreShape) override;

 private:
  IncompleteRooms restrainShape(const autoroute::expansion::IncompleteFreeSpaceExpansionRoom& incompleteRoom,
                                const geometry::planar::IntBox& obstacleShape);
};

}  // namespace freerouting::board::searchtree
