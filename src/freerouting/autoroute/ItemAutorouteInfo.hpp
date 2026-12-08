#pragma once
// Port of app.freerouting.autoroute.ItemAutorouteInfo

#include "freerouting/autoroute/AutorouteDiagnostic.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::board::searchtree {
class ShapeSearchTree;
}
namespace freerouting::autoroute::expansion {
class ObstacleExpansionRoom;
}
namespace freerouting::autoroute::path {
class Connection;
}

namespace freerouting::autoroute {

/// Temporary data stored in board items used in the autoroute algorithm.
class ItemAutorouteInfo {
 public:
  explicit ItemAutorouteInfo(board::model::items::Item* item) : item_(item) {}

  bool isStartInfo() const { return startInfo_; }
  void setStartInfo(bool value) { startInfo_ = value; }
  bool isDestinationInfo() const { return destinationInfo_; }
  void setDestinationInfo(bool value) { destinationInfo_ = value; }
  /// nullptr if not calculated (Java null).
  const std::shared_ptr<path::Connection>& getPrecalculatedConnection() const {
    return precalculatedConnection_;
  }
  void setPrecalculatedConnection(std::shared_ptr<path::Connection> connection) {
    precalculatedConnection_ = std::move(connection);
  }
  /// The expansion room of the tree shape with index; created on demand. nullptr if index is out
  /// of range.
  std::shared_ptr<expansion::ObstacleExpansionRoom> getExpansionRoom(
      int index, board::searchtree::ShapeSearchTree& autorouteTree);
  void resetDoors();
  void emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity);
  /// The expansion rooms created so far (entries may be nullptr), for ExpansionArena.
  const std::vector<std::shared_ptr<expansion::ObstacleExpansionRoom>>& expansionRooms() const {
    return expansionRoomArr_;
  }

 private:
  board::model::items::Item* const item_;
  bool startInfo_ = false;
  bool destinationInfo_ = false;
  std::shared_ptr<path::Connection> precalculatedConnection_;
  /// Java expansionRoomArr; empty and !roomsAllocated_ is Java null.
  std::vector<std::shared_ptr<expansion::ObstacleExpansionRoom>> expansionRoomArr_;
  bool roomsAllocated_ = false;
};

}  // namespace freerouting::autoroute
