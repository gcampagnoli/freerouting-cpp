#pragma once
// Port of app.freerouting.autoroute.path.FoundConnectionLocator and its subclasses
// FoundConnectionLocator45Degree and FoundConnectionLocatorAnyAngle.
//
// Java compares FloatPoint references in calculateNextTrace (currentNextCorner != prevCorner).
// The only corner object a subclass returns that can be identical to prevCorner is the current
// from point itself; the C++ subclasses mark such a corner with NextCorner::isCurrentFromPoint.
// Likewise adjustStartCorner returns nullopt where Java returns the currentFromPoint reference.
// The compare_trace_* / BACKTRACK_* debug traces of Java are dropped (logging only).

#include "freerouting/autoroute/AutorouteDiagnostic.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/autoroute/maze/MazeSearchEngine.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <optional>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Pin;
}
namespace freerouting::board::searchtree {
class ShapeSearchTree;
}
namespace freerouting::autoroute::expansion {
class CompleteExpansionRoom;
class TargetItemExpansionDoor;
}  // namespace freerouting::autoroute::expansion

namespace freerouting::autoroute::path {

/// Calculates from the backtrack list the location of the traces and vias, which realize a
/// connection found by the maze search algorithm.
class FoundConnectionLocator {
 public:
  struct ResultItem {
    std::vector<geometry::planar::IntPointPtr> corners;
    int layer;
  };

  virtual ~FoundConnectionLocator() = default;
  FoundConnectionLocator(const FoundConnectionLocator&) = delete;
  FoundConnectionLocator& operator=(const FoundConnectionLocator&) = delete;

  /// Returns a new instance (45 degree for NINETY / FORTYFIVE angle restriction, any angle
  /// otherwise). ripupCosts may be nullptr; the ripped items are added to rippedItemList.
  static std::unique_ptr<FoundConnectionLocator> getInstance(const maze::MazeSearchEngine::Result& mazeSearchResult,
                                                             maze::AutorouteControl& ctrl,
                                                             board::searchtree::ShapeSearchTree& searchTree,
                                                             board::model::structure::AngleRestriction angleRestriction,
                                                             board::model::items::ItemSet& rippedItemList,
                                                             maze::RipupCosts* ripupCosts);

  static bool unshovableCopperOverlapsPad(board::facade::BasicBoard& board, board::model::items::Pin& pin,
                                          const geometry::planar::TileShape& copper, int layer, int netNumber);

  /// Package private in Java (used by FoundConnectionInserter).
  static geometry::planar::FloatPoint calculateAdditionalCorner(const geometry::planar::FloatPoint& fromPoint,
                                                                const geometry::planar::FloatPoint& toPoint,
                                                                bool horizontalFirst,
                                                                board::model::structure::AngleRestriction angleRestriction);

  void emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) const;

  /// Java connectionItems (always non null after construction).
  std::optional<std::vector<ResultItem>> connectionItems;
  board::model::items::Item* startItem = nullptr;
  int startLayer = 0;
  board::model::items::Item* targetItem = nullptr;
  int targetLayer = 0;

 protected:
  struct BacktrackElement {
    expansion::ExpandableObjectPtr door;
    int sectionNoOfDoor;
    std::shared_ptr<expansion::CompleteExpansionRoom> nextRoom;
  };

  /// A corner returned by calculateNextTraceCorners; isCurrentFromPoint marks the Java case
  /// where the corner object is the currentFromPoint reference itself.
  struct NextCorner {
    geometry::planar::FloatPoint point;
    bool isCurrentFromPoint = false;
  };

  FoundConnectionLocator(maze::AutorouteControl& ctrl, board::searchtree::ShapeSearchTree& searchTree,
                         board::model::structure::AngleRestriction angleRestriction);
  /// The body of the Java constructor (calls the virtual calculateNextTraceCorners).
  void locate(const maze::MazeSearchEngine::Result& mazeSearchResult, board::model::items::ItemSet& rippedItemList,
              maze::RipupCosts* ripupCosts);


  virtual std::vector<NextCorner> calculateNextTraceCorners() = 0;

  std::vector<BacktrackElement> backtrackArray;
  maze::AutorouteControl& ctrl;
  board::searchtree::ShapeSearchTree& searchTree;
  const board::model::structure::AngleRestriction angleRestriction;
  std::shared_ptr<expansion::TargetItemExpansionDoor> startDoor;

  geometry::planar::FloatPoint currentFromPoint;
  geometry::planar::FloatPoint previousFromPoint;
  int currentTraceLayer = 0;
  int currentFromDoorIndex = 0;
  int currentToDoorIndex = 0;
  int currentTargetDoorIndex = 0;
  geometry::planar::TileShapePtr currentTargetShape;

 private:
  static std::vector<BacktrackElement> backtrack(const maze::MazeSearchEngine::Result& mazeSearchResult,
                                                 board::model::items::ItemSet& rippedItemList,
                                                 maze::RipupCosts* ripupCosts);
  ResultItem calculateNextTrace(bool layerChanged, bool atFanoutEnd);
  std::optional<geometry::planar::FloatPoint> adjustStartCorner();
  /// nullptr (Java null) if the usual end is fine or no clear end was found.
  geometry::planar::IntPointPtr padEndWithClearStub(board::model::items::Pin& pin,
                                                    const geometry::planar::TileShape& copper,
                                                    const geometry::planar::TileShape& shrunkRoom,
                                                    const geometry::planar::IntPointPtr& usualEnd, int layer,
                                                    bool fromPad);
};

/// Port of FoundConnectionLocator45Degree.
class FoundConnectionLocator45Degree final : public FoundConnectionLocator {
 public:
  FoundConnectionLocator45Degree(maze::AutorouteControl& ctrl, board::searchtree::ShapeSearchTree& searchTree,
                                 board::model::structure::AngleRestriction angleRestriction)
      : FoundConnectionLocator(ctrl, searchTree, angleRestriction) {}

 protected:
  std::vector<NextCorner> calculateNextTraceCorners() override;
};

/// Port of FoundConnectionLocatorAnyAngle.
class FoundConnectionLocatorAnyAngle final : public FoundConnectionLocator {
 public:
  FoundConnectionLocatorAnyAngle(maze::AutorouteControl& ctrl, board::searchtree::ShapeSearchTree& searchTree,
                                 board::model::structure::AngleRestriction angleRestriction)
      : FoundConnectionLocator(ctrl, searchTree, angleRestriction) {}

 protected:
  std::vector<NextCorner> calculateNextTraceCorners() override;

 private:
  static constexpr double cTolerance = 1.0;
  std::optional<geometry::planar::FloatPoint> rightTurnNextCorner(const geometry::planar::FloatPoint& fromCorner,
                                                                  double dist,
                                                                  const geometry::planar::FloatPoint& toCorner,
                                                                  const geometry::planar::FloatPoint& nextCorner,
                                                                  bool& returnedFromCorner);
  std::optional<geometry::planar::FloatPoint> leftTurnNextCorner(const geometry::planar::FloatPoint& fromCorner,
                                                                 double dist,
                                                                 const geometry::planar::FloatPoint& toCorner,
                                                                 const geometry::planar::FloatPoint& nextCorner,
                                                                 bool& returnedFromCorner);
};

}  // namespace freerouting::autoroute::path
