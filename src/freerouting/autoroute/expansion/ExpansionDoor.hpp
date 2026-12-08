#pragma once
// Port of app.freerouting.autoroute.expansion.ExpansionDoor

#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/autoroute/maze/MazeSearchElement.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"

#include <memory>
#include <vector>

namespace freerouting::autoroute::expansion {

/// An ExpansionDoor is a common edge between two ExpansionRooms.
class ExpansionDoor final : public ExpandableObject {
 public:
  ExpansionDoor* asExpansionDoor() override { return this; }
  const ExpansionDoor* asExpansionDoor() const override { return this; }
  /// Creates a door and registers it in the ExpansionArena.
  static ExpansionDoorPtr create(ExpansionRoomPtr firstRoom, ExpansionRoomPtr secondRoom,
                                 int dimension);
  /// The dimension is calculated from the intersection of the room shapes.
  static ExpansionDoorPtr create(ExpansionRoomPtr firstRoom, ExpansionRoomPtr secondRoom);

  ExpansionDoor(ExpansionRoomPtr firstRoom, ExpansionRoomPtr secondRoom, int dimension);

  const ExpansionRoomPtr firstRoom;
  const ExpansionRoomPtr secondRoom;
  const int dimension;
  std::vector<maze::MazeSearchElement> sectionArr;
  /// Java sectionArr == null.
  bool sectionsAllocated() const { return sectionsAllocated_; }

  geometry::planar::TileShapePtr getShape() const override;
  int getDimension() const override { return dimension; }
  /// The other room of this door; nullptr if room is not a room of this door.
  ExpansionRoom* otherRoom(const ExpansionRoom* room) const;
  CompleteExpansionRoom* otherRoom(const CompleteExpansionRoom* room) const override;
  /// Java: throws NullPointerException if the sections are not allocated.
  int mazeSearchElementCount() const override;
  maze::MazeSearchElement& getMazeSearchElement(int index) override;
  /// The section segments of this door, shrinked by offset (cached).
  std::vector<geometry::planar::FloatLine> getSectionSegments(double offsetParam);
  void reset() override;
  int getId() const override;
  void allocateSections(int sectionCount);
  void forEachReference(const std::function<void(ExpansionRoom*)>& onRoom,
                        const std::function<void(ExpandableObject*)>& onObject) override;

 private:
  std::optional<geometry::planar::FloatLine> calcDoorLineSegment(
      const geometry::planar::TileShape& doorShape) const;

  bool sectionsAllocated_ = false;
  mutable geometry::planar::TileShapePtr cachedShape_;
  mutable geometry::planar::TileShapePtr cachedFirstRoomShape_;
  mutable geometry::planar::TileShapePtr cachedSecondRoomShape_;
  std::optional<std::vector<geometry::planar::FloatLine>> cachedSectionSegments_;
  geometry::planar::TileShapePtr cachedSectionShape_;
  double cachedSectionOffset_ = 0;
  int cachedSectionCount_ = 0;
};

}  // namespace freerouting::autoroute::expansion
