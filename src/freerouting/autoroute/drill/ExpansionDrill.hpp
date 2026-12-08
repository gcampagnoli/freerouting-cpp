#pragma once
// Port of app.freerouting.autoroute.drill.ExpansionDrill

#include "freerouting/autoroute/AutorouteDiagnostic.hpp"
#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/maze/MazeSearchElement.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <vector>

namespace freerouting::autoroute::maze {
class AutorouteEngine;
}

namespace freerouting::autoroute::drill {

/// Layer change expansion object in the maze search algorithm.
class ExpansionDrill final : public expansion::ExpandableObject {
 public:
  ExpansionDrill* asExpansionDrill() override { return this; }
  const ExpansionDrill* asExpansionDrill() const override { return this; }
  ExpansionDrill(geometry::planar::TileShapePtr shape, geometry::planar::PointPtr location,
                 int firstLayer, int lastLayer);

  const geometry::planar::PointPtr location;
  const int firstLayer;
  const int lastLayer;
  /// The room of this drill on each layer from firstLayer to lastLayer (entries may be nullptr).
  std::vector<std::shared_ptr<expansion::CompleteExpansionRoom>> roomArr;

  /// Looks for the expansion room of this drill on each layer; creates it if not yet existing.
  /// Returns false if no unique room could be found.
  bool calculateExpansionRooms(maze::AutorouteEngine& autorouteEngine);
  geometry::planar::TileShapePtr getShape() const override { return shape_; }
  int getDimension() const override { return 2; }
  expansion::CompleteExpansionRoom* otherRoom(const expansion::CompleteExpansionRoom*) const override {
    return nullptr;
  }
  int mazeSearchElementCount() const override { return static_cast<int>(mazeSearchElements_.size()); }
  maze::MazeSearchElement& getMazeSearchElement(int index) override {
    return mazeSearchElements_.at(static_cast<size_t>(index));
  }
  void reset() override;
  int getId() const override;
  void emitDiagnostic(const AutorouteDiagnostic::Sink& sink, double intensity) const;
  void forEachReference(const std::function<void(expansion::ExpansionRoom*)>& onRoom,
                        const std::function<void(expansion::ExpandableObject*)>& onObject) override;

 private:
  std::vector<maze::MazeSearchElement> mazeSearchElements_;
  geometry::planar::TileShapePtr shape_;
};

using ExpansionDrillPtr = std::shared_ptr<ExpansionDrill>;

}  // namespace freerouting::autoroute::drill
