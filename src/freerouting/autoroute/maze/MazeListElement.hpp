#pragma once
// Port of app.freerouting.autoroute.maze.MazeListElement

#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/maze/MazeSearchElement.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"

#include <memory>
#include <optional>

namespace freerouting::autoroute::expansion {
class CompleteExpansionRoom;
}

namespace freerouting::autoroute::maze {

/// An element of the maze expansion list (priority queue).
struct MazeListElement {
  expansion::ExpandableObjectPtr door;
  int sectionNoOfDoor;
  expansion::ExpandableObjectPtr backtrackDoor;  // nullptr for start doors
  int sectionNoOfBacktrackDoor;
  double expansionValue;
  double sortingValue;
  /// The room entered by this element (nullptr for destination doors).
  std::shared_ptr<expansion::CompleteExpansionRoom> nextRoom;
  /// Java nullable FloatLine.
  std::optional<geometry::planar::FloatLine> shapeEntry;
  bool roomRipped;
  MazeSearchElement::Adjustment adjustment;
  bool alreadyChecked;
  int ripupCost = 0;

  /// Java compareTo.
  int compareTo(const MazeListElement& other) const {
    if (sortingValue < other.sortingValue) return -1;
    if (sortingValue > other.sortingValue) return 1;
    if (expansionValue < other.expansionValue) return -1;
    if (expansionValue > other.expansionValue) return 1;
    int id1 = door->getId();
    int id2 = other.door->getId();
    if (id1 < id2) return -1;
    if (id1 > id2) return 1;
    if (sectionNoOfDoor < other.sectionNoOfDoor) return -1;
    if (sectionNoOfDoor > other.sectionNoOfDoor) return 1;
    return 0;
  }
};

}  // namespace freerouting::autoroute::maze
