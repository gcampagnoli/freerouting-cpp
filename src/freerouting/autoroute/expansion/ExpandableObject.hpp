#pragma once
// Port of app.freerouting.autoroute.expansion.ExpandableObject

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <functional>
#include <memory>

namespace freerouting::autoroute::maze {
class MazeSearchElement;
}

namespace freerouting::autoroute::expansion {

class CompleteExpansionRoom;
class ExpansionRoom;

/// An object, which can be expanded by the maze expansion algorithm (doors, drills, drill pages).
///
/// Lifetime: expandable objects are owned by std::shared_ptr (Java GC semantics, see
/// ExpansionArena).
class ExpandableObject : public std::enable_shared_from_this<ExpandableObject> {
 public:
  virtual ~ExpandableObject() = default;

  virtual geometry::planar::TileShapePtr getShape() const = 0;
  /// 2 for an overlap, 1 for a touching object.
  virtual int getDimension() const = 0;
  /// The other room of this object; nullptr if room is not a room of this object or the other
  /// room is not complete.
  virtual CompleteExpansionRoom* otherRoom(const CompleteExpansionRoom* room) const = 0;
  virtual int mazeSearchElementCount() const = 0;
  virtual maze::MazeSearchElement& getMazeSearchElement(int index) = 0;
  /// Resets this object for the next autoroute pass.
  virtual void reset() = 0;
  virtual int getId() const = 0;

  /// For ExpansionArena: calls onRoom / onObject for every room and expandable object this object
  /// holds a strong reference to.
  virtual void forEachReference(const std::function<void(ExpansionRoom*)>& onRoom,
                                const std::function<void(ExpandableObject*)>& onObject) = 0;
};

using ExpandableObjectPtr = std::shared_ptr<ExpandableObject>;

}  // namespace freerouting::autoroute::expansion
