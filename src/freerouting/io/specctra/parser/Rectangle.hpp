#pragma once
// Port of app.freerouting.io.specctra.parser.Rectangle

#include "freerouting/io/specctra/parser/Shape.hpp"

#include <array>

namespace freerouting::io::specctra::parser {

class Rectangle : public Shape, public std::enable_shared_from_this<Rectangle> {
 public:
  const std::array<double, 4> coor;

  Rectangle(LayerPtr layer, const std::array<double, 4>& coor) : Shape(std::move(layer)), coor(coor) {}

  RectanglePtr boundingBox() const override;
  RectanglePtr unionWith(const Rectangle& other) const;
  geometry::planar::ShapePtr transformToBoardRel(
      const CoordinateTransform& coordinateTransform) const override;
  geometry::planar::ShapePtr transformToBoard(
      const CoordinateTransform& coordinateTransform) const override;
  void writeScope(datastructures::IndentFileWriter& file,
                  const datastructures::IdentifierType& identifier) const override;
  void writeScopeInt(datastructures::IndentFileWriter& file,
                     const datastructures::IdentifierType& identifier) const override;
};

}  // namespace freerouting::io::specctra::parser
