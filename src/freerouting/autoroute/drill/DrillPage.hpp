#pragma once
// Port of app.freerouting.autoroute.drill.DrillPage

#include "freerouting/autoroute/AutorouteDiagnostic.hpp"
#include "freerouting/autoroute/drill/ExpansionDrill.hpp"
#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/maze/MazeSearchElement.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <optional>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Pin;
}
namespace freerouting::rules {
class Net;
}

namespace freerouting::autoroute::drill {

/// A rectangular page of the board containing the drills (layer change locations) of the page.
class DrillPage final : public expansion::ExpandableObject {
 public:
  DrillPage* asDrillPage() override { return this; }
  const DrillPage* asDrillPage() const override { return this; }
  DrillPage(geometry::planar::IntBoxPtr shape, board::facade::RoutingBoard* board);

  const geometry::planar::IntBoxPtr shape;

  /// The drills of this page, calculated on demand (cached per net and options).
  const std::vector<ExpansionDrillPtr>& getDrills(maze::AutorouteEngine& autorouteEngine, bool attachSmd);
  const std::vector<ExpansionDrillPtr>& getDrills(maze::AutorouteEngine& autorouteEngine, bool attachSmd,
                                                  bool centreOfGravityCandidate);
  geometry::planar::TileShapePtr getShape() const override;
  int getDimension() const override { return 2; }
  int mazeSearchElementCount() const override { return static_cast<int>(mazeSearchElements_.size()); }
  maze::MazeSearchElement& getMazeSearchElement(int index) override {
    return mazeSearchElements_.at(static_cast<size_t>(index));
  }
  void reset() override;
  /// Marks the drills of this page as invalid (Java drills = null).
  void invalidate() { drills_.reset(); }
  void emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) const;
  expansion::CompleteExpansionRoom* otherRoom(const expansion::CompleteExpansionRoom*) const override {
    return nullptr;
  }
  int getId() const override;
  void forEachReference(const std::function<void(expansion::ExpansionRoom*)>& onRoom,
                        const std::function<void(expansion::ExpandableObject*)>& onObject) override;

 private:
  static geometry::planar::PointPtr calcPinCenterInDrill(const geometry::planar::TileShape& drillShape,
                                                         int layer, board::facade::RoutingBoard& board);
  void addPlanePinCandidates(maze::AutorouteEngine& autorouteEngine,
                             const geometry::planar::TileShapePtr& drillShape,
                             const std::vector<board::model::items::Pin*>& planePins, rules::Net* net);

  std::vector<maze::MazeSearchElement> mazeSearchElements_;
  board::facade::RoutingBoard* const board_;
  std::optional<std::vector<ExpansionDrillPtr>> drills_;
  int netNumber_ = -1;
  bool attachSmdCached_ = false;
  bool centreOfGravityCandidateCached_ = false;
};

using DrillPagePtr = std::shared_ptr<DrillPage>;

}  // namespace freerouting::autoroute::drill
