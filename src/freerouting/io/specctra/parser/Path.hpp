#pragma once
// Port of app.freerouting.io.specctra.parser.Path, PolygonPath and PolylinePath.

#include "freerouting/io/specctra/parser/Shape.hpp"

#include <optional>
#include <vector>

namespace freerouting::core::library {
struct PadOval;
}

namespace freerouting::io::specctra::parser {

class Path : public Shape {
 public:
  const double width;
  const std::vector<double> coordinateArr;

 protected:
  Path(LayerPtr layer, double width, std::vector<double> coordinateArr)
      : Shape(std::move(layer)), width(width), coordinateArr(std::move(coordinateArr)) {}
};

class PolygonPath : public Path {
 public:
  PolygonPath(LayerPtr layer, double width, std::vector<double> coordinateArr)
      : Path(std::move(layer), width, std::move(coordinateArr)) {}

  void writeScope(datastructures::IndentFileWriter& file,
                  const datastructures::IdentifierType& identifier) const override;
  void writeScopeInt(datastructures::IndentFileWriter& file,
                     const datastructures::IdentifierType& identifier) const override;
  geometry::planar::ShapePtr transformToBoard(
      const CoordinateTransform& coordinateTransform) const override;
  /// nullopt where Java returns null.
  std::optional<core::library::PadOval> padOvalRel(const CoordinateTransform& coordinateTransform) const;
  geometry::planar::ShapePtr transformToBoardRel(
      const CoordinateTransform& coordinateTransform) const override;
  RectanglePtr boundingBox() const override;
};

class PolylinePath : public Path {
 public:
  PolylinePath(LayerPtr layer, double width, std::vector<double> corners)
      : Path(std::move(layer), width, std::move(corners)) {}

  void writeScope(datastructures::IndentFileWriter& file,
                  const datastructures::IdentifierType& identifier) const override;
  void writeScopeInt(datastructures::IndentFileWriter& file,
                     const datastructures::IdentifierType& identifier) const override;
  /// Not implemented in Java: warns and returns nullptr.
  geometry::planar::ShapePtr transformToBoardRel(
      const CoordinateTransform& coordinateTransform) const override;
  geometry::planar::ShapePtr transformToBoard(
      const CoordinateTransform& coordinateTransform) const override;
  RectanglePtr boundingBox() const override;
};

}  // namespace freerouting::io::specctra::parser
