#pragma once
// Port of app.freerouting.autoroute.maze.AutorouteEngine
//
// Java SortedSet<Item> rippedItemList is a board ItemSet; Java Map<Item, Integer> ripupCosts is a
// nullable pointer to a RipupCosts map.

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/AutorouteDiagnostic.hpp"
#include "freerouting/autoroute/drill/DrillPageArray.hpp"
#include "freerouting/autoroute/expansion/ExpansionArena.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/board/model/items/Item.hpp"

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::searchtree {
class ShapeSearchTree;
}
namespace freerouting::datastructures {
class Stoppable;
class TimeLimit;
}  // namespace freerouting::datastructures

namespace freerouting::autoroute::expansion {
class CompleteExpansionRoom;
class ObstacleExpansionRoom;
}  // namespace freerouting::autoroute::expansion

namespace freerouting::autoroute::maze {

class AutorouteControl;

/// Java Map<Item, Integer> (lookups only).
using RipupCosts = std::map<board::model::items::Item*, int>;

/// Temporary autoroute data stored on the RoutingBoard.
class AutorouteEngine {
 public:
  static constexpr int TRACE_WIDTH_TOLERANCE = 2;

  AutorouteEngine(board::facade::RoutingBoard* board, int traceClearanceClassIndex, bool maintainDatabase);
  ~AutorouteEngine();
  AutorouteEngine(const AutorouteEngine&) = delete;
  AutorouteEngine& operator=(const AutorouteEngine&) = delete;

  board::searchtree::ShapeSearchTree& autorouteSearchTree;
  const bool maintainDatabase;
  drill::DrillPageArray drillPageArray;
  board::facade::RoutingBoard* const board;
  const datastructures::Stoppable* stoppableThread = nullptr;

  void initConnection(int netNumber, const datastructures::Stoppable* stoppableThread,
                      const datastructures::TimeLimit* timeLimit);
  /// Autoroutes a connection between startSet and destSet. ripupCosts may be nullptr.
  AutorouteAttemptResult autorouteConnection(const board::model::items::ItemSet& startSet,
                                             const board::model::items::ItemSet& destSet,
                                             AutorouteControl& ctrl,
                                             board::model::items::ItemSet& rippedItemList,
                                             RipupCosts* ripupCosts);
  /// Removes the connections of rippedItems from the board and returns the changed nets.
  static std::set<int> ripConnections(board::facade::RoutingBoard& board,
                                      const board::model::items::ItemSet* rippedItems,
                                      bool removeUnconnectedVias);
  int getNetNumber() const { return netNumber_; }
  bool isStopRequested() const;
  /// Clears all temporary data of this engine.
  void clear();
  void emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity);
  expansion::IncompleteFreeSpaceExpansionRoomPtr addIncompleteExpansionRoom(
      geometry::planar::TileShapePtr shape, int layer, geometry::planar::TileShapePtr containedShape);
  /// nullptr if there is no incomplete room.
  expansion::IncompleteFreeSpaceExpansionRoomPtr getFirstIncompleteExpansionRoom() const;
  void removeIncompleteExpansionRoom(expansion::IncompleteFreeSpaceExpansionRoom* room);
  void removeCompleteExpansionRoom(expansion::CompleteFreeSpaceExpansionRoom* room);
  /// Completes the shape of room and calculates its doors. room is removed from the incomplete
  /// rooms.
  std::vector<expansion::CompleteFreeSpaceExpansionRoomPtr> completeExpansionRoom(
      const expansion::IncompleteFreeSpaceExpansionRoomPtr& room);
  /// Completes the neighbour rooms of room (calculates their doors).
  void completeNeighbourRooms(expansion::CompleteExpansionRoom& room);
  void invalidateDrillPages(const geometry::planar::TileShape& shape);
  /// Removes all doors from room and its neighbours.
  void removeAllDoors(expansion::ExpansionRoom& room);
  /// The complete rooms containing target doors to items (Java TreeSet, descending room id).
  std::vector<expansion::CompleteFreeSpaceExpansionRoom*> getRoomsWithTargetItems(
      const board::model::items::ItemSet& items) const;
  bool validate();
  int generateRoomIdNo() { return ++expansionRoomInstanceCount_; }

  /// The complete rooms (empty if none; Java null), for diagnostics and ExpansionArena.
  const std::vector<expansion::CompleteFreeSpaceExpansionRoomPtr>& completeExpansionRooms() const {
    return completeExpansionRooms_;
  }

 private:
  expansion::CompleteFreeSpaceExpansionRoomPtr addCompleteRoom(
      const expansion::IncompleteFreeSpaceExpansionRoomPtr& room);
  std::shared_ptr<expansion::CompleteExpansionRoom> calculateDoors(expansion::ExpansionRoom& room);
  bool isDisabledSignalLayer(const AutorouteControl& ctrl, int layer) const;
  void resetAllDoors();
  void markRoots(expansion::ExpansionArena::Marker& marker) const;

  int netNumber_ = -1;
  const datastructures::TimeLimit* timeLimit_ = nullptr;
  /// Java null and an empty list are both an empty vector (callers only iterate).
  std::vector<expansion::IncompleteFreeSpaceExpansionRoomPtr> incompleteExpansionRooms_;
  std::vector<expansion::CompleteFreeSpaceExpansionRoomPtr> completeExpansionRooms_;
  bool completeRoomsAllocated_ = false;
  int expansionRoomInstanceCount_ = 0;
};

}  // namespace freerouting::autoroute::maze
