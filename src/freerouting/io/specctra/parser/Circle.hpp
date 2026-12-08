#pragma once
// Port of app.freerouting.io.specctra.parser.Circle

#include "freerouting/io/specctra/parser/Shape.hpp"

#include <array>

namespace freerouting::io::specctra::parser {

class Circle : public Shape {
 public:
  /// diameter, center x, center y
  const std::array<double, 3> coor;

  Circle(LayerPtr layer, const std::array<double, 3>& coor) : Shape(std::move(layer)), coor(coor) {}
  Circle(LayerPtr layer, double radius, double centerX, double centerY)
      : Shape(std::move(layer)), coor{radius, centerX, centerY} {}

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
