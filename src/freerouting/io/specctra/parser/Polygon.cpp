#include "freerouting/io/specctra/parser/Polygon.hpp"

#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polygon.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"

#include <algorithm>
#include <limits>

namespace freerouting::io::specctra::parser {

namespace planar = geometry::planar;

planar::ShapePtr Polygon::transformToBoard(const CoordinateTransform& coordinateTransform) const {
  std::vector<planar::PointPtr> corners(coor.size() / 2);
  double currentPoint[2];
  for (std::size_t i = 0; i < corners.size(); i++) {
    currentPoint[0] = coor[2 * i];
    currentPoint[1] = coor[2 * i + 1];
    corners[i] = coordinateTransform.dsnToBoard(currentPoint).round();
  }
  return planar::PolygonShape::make(planar::Polygon::withoutSpikes(corners));
}

planar::ShapePtr Polygon::transformToBoardRel(const CoordinateTransform& coordinateTransform) const {
  if (coor.size() < 2) {
    return planar::Simplex::EMPTY();
  }
  std::vector<planar::PointPtr> corners(coor.size() / 2);
  for (std::size_t i = 0; i < corners.size(); i++) {
    int currentX = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(coor[2 * i])));
    int currentY = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(coor[2 * i + 1])));
    corners[i] = planar::IntPoint::make(currentX, currentY);
  }
  return planar::PolygonShape::make(planar::Polygon::withoutSpikes(corners));
}

RectanglePtr Polygon::boundingBox() const {
  std::array<double, 4> bounds{static_cast<double>(std::numeric_limits<int>::max()),
                               static_cast<double>(std::numeric_limits<int>::max()),
                               static_cast<double>(std::numeric_limits<int>::min()),
                               static_cast<double>(std::numeric_limits<int>::min())};
  for (std::size_t i = 0; i < coor.size(); i++) {
    if (i % 2 == 0) {
      bounds[0] = std::min(bounds[0], coor[i]);
      bounds[2] = std::max(bounds[2], coor[i]);
    } else {
      bounds[1] = std::min(bounds[1], coor[i]);
      bounds[3] = std::max(bounds[3], coor[i]);
    }
  }
  return std::make_shared<Rectangle>(layer, bounds);
}

void Polygon::writeScope(datastructures::IndentFileWriter& file,
                         const datastructures::IdentifierType& identifierType) const {
  file.startScope();
  file.write("polygon ");
  identifierType.write(layer->name, file.stream());
  file.write(" ");
  file.write("0");
  std::size_t cornerCount = coor.size() / 2;
  for (std::size_t i = 0; i < cornerCount; i++) {
    file.newLine();
    file.write(javaDoubleToString(coor[2 * i]));
    file.write(" ");
    file.write(javaDoubleToString(coor[2 * i + 1]));
  }
  file.endScope();
}

void Polygon::writeScopeInt(datastructures::IndentFileWriter& file,
                            const datastructures::IdentifierType& identifierType) const {
  file.startScope();
  file.write("polygon ");
  identifierType.write(layer->name, file.stream());
  file.write(" ");
  file.write("0");
  std::size_t cornerCount = coor.size() / 2;
  for (std::size_t i = 0; i < cornerCount; i++) {
    file.newLine();
    file.write(std::to_string(static_cast<int>(javaRound(coor[2 * i]))));
    file.write(" ");
    file.write(std::to_string(static_cast<int>(javaRound(coor[2 * i + 1]))));
  }
  file.endScope();
}

}  // namespace freerouting::io::specctra::parser
