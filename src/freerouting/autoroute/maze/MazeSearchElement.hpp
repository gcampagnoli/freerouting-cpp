#pragma once
// Port of app.freerouting.autoroute.maze.MazeSearchElement

#include <memory>

namespace freerouting::autoroute::expansion {
class ExpandableObject;
}

namespace freerouting::autoroute::maze {

/// Information about an expandable object for the maze search.
///
/// backtrackDoor is a strong reference (Java GC semantics): the door it points to stays alive
/// while the element refers to it.
class MazeSearchElement {
 public:
  enum class Adjustment { NONE, RIGHT, LEFT };

  bool isOccupied = false;
  std::shared_ptr<expansion::ExpandableObject> backtrackDoor;
  int sectionNoOfBacktrackDoor = 0;
  bool roomRipped = false;
  Adjustment adjustment = Adjustment::NONE;
  int ripupCost = 0;

  void reset() {
    isOccupied = false;
    backtrackDoor.reset();
    sectionNoOfBacktrackDoor = 0;
    roomRipped = false;
    adjustment = Adjustment::NONE;
    ripupCost = 0;
  }
};

}  // namespace freerouting::autoroute::maze
