#pragma once
// Port of app.freerouting.io.specctra.parser.Shape: shape description of a Specctra DSN file.

#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/io/specctra/parser/Layer.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

#include <list>
#include <memory>
#include <optional>
#include <string>

namespace freerouting::datastructures {
class IdentifierType;
class IndentFileWriter;
}  // namespace freerouting::datastructures

namespace freerouting::io {
class CoordinateTransform;
}

namespace freerouting::io::specctra::parser {

class LayerStructure;
class Shape;
class Rectangle;
class Polygon;
class Circle;
class PolygonPath;
class PolylinePath;
using ShapePtr = std::shared_ptr<Shape>;
using RectanglePtr = std::shared_ptr<Rectangle>;

/// Java "token instanceof Double / Integer": stores the number in value. Other tokens (including
/// BigDecimal numbers in exact-number mode) are rejected, as in Java.
bool tokenToDoubleOrInteger(const Token& token, double& value);

class Shape {
 public:
  LayerPtr layer;

  virtual ~Shape() = default;

  /// Reads a shape scope; nullptr on error (Java null).
  static ShapePtr readScope(IJFlexScanner& scanner, const LayerStructure* layerStructure);
  static ShapePtr readScopeFromKeyword(IJFlexScanner& scanner, const Token& keyword,
                                       const LayerStructure* layerStructure);
  static std::shared_ptr<PolylinePath> readPolylinePathScope(IJFlexScanner& scanner,
                                                             const LayerStructure* layerStructure);

  struct ReadAreaScopeResult {
    /// Elements may be nullptr (Java adds unreadable window shapes as null).
    std::list<ShapePtr> shapeList;
    std::optional<std::string> clearanceClassName;
    std::optional<std::string> areaName;
  };
  /// nullopt where Java returns null.
  static std::optional<ReadAreaScopeResult> readAreaScope(IJFlexScanner& scanner,
                                                          const LayerStructure* layerStructure,
                                                          bool skipWindowScopes);
  static RectanglePtr readRectangleScope(IJFlexScanner& scanner, const LayerStructure* layerStructure);
  static std::shared_ptr<Polygon> readPolygonScope(IJFlexScanner& scanner,
                                                   const LayerStructure* layerStructure);
  static std::shared_ptr<Circle> readCircleScope(IJFlexScanner& scanner,
                                                 const LayerStructure* layerStructure);
  static std::shared_ptr<PolygonPath> readPolygonPathScope(IJFlexScanner& scanner,
                                                           const LayerStructure* layerStructure);

  /// The first shape is the border, the others are holes; nullptr on error.
  static geometry::planar::AreaPtr transformAreaToBoard(const std::list<ShapePtr>& area,
                                                        const CoordinateTransform& coordinateTransform);
  static geometry::planar::AreaPtr transformAreaToBoardRel(
      const std::list<ShapePtr>& area, const CoordinateTransform& coordinateTransform);

  virtual void writeScope(datastructures::IndentFileWriter& file,
                          const datastructures::IdentifierType& identifier) const = 0;
  virtual void writeScopeInt(datastructures::IndentFileWriter& file,
                             const datastructures::IdentifierType& identifier) const = 0;
  void writeHoleScope(datastructures::IndentFileWriter& file,
                      const datastructures::IdentifierType& identifierType) const;
  /// nullptr where Java returns null.
  virtual geometry::planar::ShapePtr transformToBoard(
      const CoordinateTransform& coordinateTransform) const = 0;
  virtual RectanglePtr boundingBox() const = 0;
  virtual geometry::planar::ShapePtr transformToBoardRel(
      const CoordinateTransform& coordinateTransform) const = 0;

 protected:
  explicit Shape(LayerPtr layer) : layer(std::move(layer)) {}
};

}  // namespace freerouting::io::specctra::parser
