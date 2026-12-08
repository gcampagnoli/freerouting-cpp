#pragma once
// Port of app.freerouting.autoroute.expansion.SortedRoomNeighbours,
// SortedOrthogonalRoomNeighbours and Sorted45DegreeRoomNeighbours (entry points; the classes
// themselves live in the .cpp files).

#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>

namespace freerouting::board::searchtree {
class ShapeSearchTree;
}
namespace freerouting::autoroute::maze {
class AutorouteEngine;
}

namespace freerouting::autoroute::expansion {

class ObstacleExpansionRoom;

/// Calculates the doors of an expansion room to its neighbours.
class SortedRoomNeighbours {
 public:
  enum class CalculationMode { ORTHOGONAL, DEGREE_45, ANY_ANGLE };

  /// Completes room (an incomplete free space room or an obstacle room) and calculates its doors
  /// with the algorithm matching the search tree of autorouteEngine. nullptr if room cannot be
  /// completed.
  static std::shared_ptr<CompleteExpansionRoom> complete(ExpansionRoom& room,
                                                         maze::AutorouteEngine& autorouteEngine);
  static CalculationMode selectCalculationMode(const board::searchtree::ShapeSearchTree& searchTree);
  /// The any-angle algorithm.
  static std::shared_ptr<CompleteExpansionRoom> calculate(ExpansionRoom& room,
                                                          maze::AutorouteEngine& autorouteEngine);
  /// Checks if a door between room1 and room2 with doorShape may be inserted.
  static bool insertDoorOk(ExpansionRoom& room1, ExpansionRoom& room2,
                           const geometry::planar::TileShape& doorShape);
  /// doorLine may be nullptr.
  static bool insertDoorOk(ObstacleExpansionRoom& room, const geometry::planar::LinePtr& doorLine);
};

/// Port of SortedOrthogonalRoomNeighbours.calculate (box shaped rooms).
std::shared_ptr<CompleteExpansionRoom> calculateOrthogonalRoomNeighbours(
    ExpansionRoom& room, maze::AutorouteEngine& autorouteEngine);
/// Port of Sorted45DegreeRoomNeighbours.calculate (octagon shaped rooms).
std::shared_ptr<CompleteExpansionRoom> calculate45DegreeRoomNeighbours(
    ExpansionRoom& room, maze::AutorouteEngine& autorouteEngine);

}  // namespace freerouting::autoroute::expansion
