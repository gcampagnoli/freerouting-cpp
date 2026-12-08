#pragma once
// Port of the shape conversions of app.freerouting.io.CoordinateTransform (boardToDsn /
// boardToDsnRel for planar shapes). They live here because they create Specctra shapes.

#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"

namespace freerouting::io::specctra::parser {

/// CoordinateTransform.boardToDsn(Shape, Layer); nullptr for unsupported shapes.
ShapePtr boardToDsn(const CoordinateTransform& transform, const geometry::planar::Shape& boardShape,
                    const LayerPtr& layer);
/// CoordinateTransform.boardToDsnRel(Shape, Layer); nullptr for unsupported shapes.
ShapePtr boardToDsnRel(const CoordinateTransform& transform, const geometry::planar::Shape& boardShape,
                       const LayerPtr& layer);

}  // namespace freerouting::io::specctra::parser
