#pragma once
// Port of app.freerouting.autoroute.expansion.ExpansionRoom and CompleteExpansionRoom

#include "freerouting/autoroute/AutorouteDiagnostic.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::searchtree {
class SearchTreeObject;
}

namespace freerouting::autoroute::expansion {

class ExpandableObject;
class CompleteFreeSpaceExpansionRoom;
class CompleteExpansionRoom;
class FreeSpaceExpansionRoom;
class IncompleteFreeSpaceExpansionRoom;
class ObstacleExpansionRoom;
class ExpansionDoor;
class TargetItemExpansionDoor;

using ExpansionDoorPtr = std::shared_ptr<ExpansionDoor>;
using TargetItemExpansionDoorPtr = std::shared_ptr<TargetItemExpansionDoor>;

/// A room for the expansion of the maze search.
///
/// Lifetime: rooms are owned by std::shared_ptr. Doors hold strong references to their rooms and
/// rooms to their doors (Java GC semantics); ExpansionArena breaks the cycles at the points where
/// Java makes the rooms unreachable. Java reference comparisons are pointer comparisons.
class ExpansionRoom : public std::enable_shared_from_this<ExpansionRoom> {
 public:
  virtual ~ExpansionRoom() = default;

  virtual void addDoor(ExpansionDoorPtr door) = 0;
  /// The live door list (Java List).
  virtual std::vector<ExpansionDoorPtr>& getDoors() = 0;
  virtual void clearDoors() = 0;
  virtual void resetDoors() = 0;
  virtual bool doorExists(const ExpansionRoom* other) const = 0;
  virtual bool removeDoor(const ExpandableObject* door) = 0;
  virtual geometry::planar::TileShapePtr getShape() const = 0;
  virtual int getLayer() const = 0;
  virtual int getId() const = 0;

  /// Type query for fastCast (FastCast.hpp): this room as CompleteFreeSpaceExpansionRoom or nullptr.
  virtual CompleteFreeSpaceExpansionRoom* asCompleteFreeSpaceExpansionRoom() { return nullptr; }
  virtual const CompleteFreeSpaceExpansionRoom* asCompleteFreeSpaceExpansionRoom() const { return nullptr; }
  /// Further type queries for fastCast (same result as dynamic_cast).
  virtual CompleteExpansionRoom* asCompleteExpansionRoom() { return nullptr; }
  virtual const CompleteExpansionRoom* asCompleteExpansionRoom() const { return nullptr; }
  virtual FreeSpaceExpansionRoom* asFreeSpaceExpansionRoom() { return nullptr; }
  virtual const FreeSpaceExpansionRoom* asFreeSpaceExpansionRoom() const { return nullptr; }
  virtual IncompleteFreeSpaceExpansionRoom* asIncompleteFreeSpaceExpansionRoom() { return nullptr; }
  virtual const IncompleteFreeSpaceExpansionRoom* asIncompleteFreeSpaceExpansionRoom() const { return nullptr; }
  virtual ObstacleExpansionRoom* asObstacleExpansionRoom() { return nullptr; }
  virtual const ObstacleExpansionRoom* asObstacleExpansionRoom() const { return nullptr; }
};

using ExpansionRoomPtr = std::shared_ptr<ExpansionRoom>;

/// An expansion room whose shape is completely calculated.
class CompleteExpansionRoom : public virtual ExpansionRoom {
 public:
  CompleteExpansionRoom* asCompleteExpansionRoom() override { return this; }
  const CompleteExpansionRoom* asCompleteExpansionRoom() const override { return this; }
  /// The target doors of this room (empty for rooms without target doors).
  virtual const std::vector<TargetItemExpansionDoorPtr>& getTargetDoors() const = 0;
  /// The object of this room (the room itself or the obstacle item).
  virtual board::searchtree::SearchTreeObject* getObject() = 0;
  virtual void emitDiagnostic(const AutorouteDiagnostic::Sink& sink, double intensity) = 0;
};

}  // namespace freerouting::autoroute::expansion
