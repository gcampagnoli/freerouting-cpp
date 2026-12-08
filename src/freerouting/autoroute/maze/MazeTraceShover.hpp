#pragma once
// Port of app.freerouting.autoroute.maze.MazeTraceShover

#include "freerouting/autoroute/maze/MazeListElement.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::autoroute::expansion {
class ExpansionDoor;
class ObstacleExpansionRoom;
}  // namespace freerouting::autoroute::expansion

namespace freerouting::autoroute::maze {

class AutorouteControl;

/// Checks if a trace obstacle of the maze search can be shoved aside.
class MazeTraceShover {
 public:
  struct DoorSection {
    std::shared_ptr<expansion::ExpansionDoor> door;
    int sectionIndex;
    geometry::planar::FloatLine sectionLine;
  };

  MazeTraceShover() = delete;

  /// Checks if the trace of obstacleRoom can be shoved into the given direction; appends the door
  /// sections reachable after shoving to toDoorList.
  static bool checkShoveTraceLine(const MazeListElement& listElement, expansion::ObstacleExpansionRoom& obstacleRoom,
                                  board::facade::RoutingBoard& board, const AutorouteControl& ctrl,
                                  bool shoveToTheLeft, std::vector<DoorSection>& toDoorList);
};

}  // namespace freerouting::autoroute::maze
