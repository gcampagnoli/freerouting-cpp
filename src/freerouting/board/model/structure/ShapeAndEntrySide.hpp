#pragma once
// Port of app.freerouting.board.model.structure.ShapeAndEntrySide

#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <optional>

namespace freerouting::board::model::trace {
class PolylineTrace;
}

namespace freerouting::board::model::structure {

/// The (possibly cut off) shape of a trace segment together with its entry side.
class ShapeAndEntrySide {
 public:
  ShapeAndEntrySide(trace::PolylineTrace& trace, int index, bool orthogonal, bool inShoveCheck);

  geometry::planar::TileShapePtr shape;
  /// Java nullable ShapeEntrySide.
  std::optional<ShapeEntrySide> fromSide;
};

}  // namespace freerouting::board::model::structure
