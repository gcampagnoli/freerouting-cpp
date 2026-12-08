#pragma once
// Port of app.freerouting.io.specctra.parser.Polygon

#include "freerouting/io/specctra/parser/Shape.hpp"

#include <vector>

namespace freerouting::io::specctra::parser {

class Polygon : public Shape {
 public:
  const std::vector<double> coor;

  Polygon(LayerPtr layer, std::vector<double> coor) : Shape(std::move(layer)), coor(std::move(coor)) {}

  geometry::planar::ShapePtr transformToBoard(
      const CoordinateTransform& coordinateTransform) const override;
  geometry::planar::ShapePtr transformToBoardRel(
      const CoordinateTransform& coordinateTransform) const override;
  RectanglePtr boundingBox() const override;
  void writeScope(datastructures::IndentFileWriter& file,
                  const datastructures::IdentifierType& identifier) const override;
  void writeScopeInt(datastructures::IndentFileWriter& file,
                     const datastructures::IdentifierType& identifier) const override;
};

}  // namespace freerouting::io::specctra::parser
