#include "freerouting/io/specctra/parser/Circle.hpp"

#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"

namespace freerouting::io::specctra::parser {

namespace planar = geometry::planar;

planar::ShapePtr Circle::transformToBoard(const CoordinateTransform& coordinateTransform) const {
  double location[2] = {coor[1], coor[2]};
  planar::IntPointPtr center = coordinateTransform.dsnToBoard(location).round();
  int radius = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(coor[0]) / 2));
  return planar::Circle::make(center, radius);
}

planar::ShapePtr Circle::transformToBoardRel(const CoordinateTransform& coordinateTransform) const {
  int newCoor[3];
  newCoor[0] = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(coor[0]) / 2));
  for (int i = 1; i < 3; i++) {
    newCoor[i] = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(coor[i])));
  }
  return planar::Circle::make(planar::IntPoint::make(newCoor[1], newCoor[2]), newCoor[0]);
}

RectanglePtr Circle::boundingBox() const {
  std::array<double, 4> bounds{coor[1] - coor[0], coor[2] - coor[0], coor[1] + coor[0], coor[2] + coor[0]};
  return std::make_shared<Rectangle>(layer, bounds);
}

void Circle::writeScope(datastructures::IndentFileWriter& file,
                        const datastructures::IdentifierType& identifierType) const {
  file.newLine();
  file.write("(circle ");
  identifierType.write(layer->name, file.stream());
  for (double value : coor) {
    file.write(" ");
    file.write(javaDoubleToString(value));
  }
  file.write(")");
}

void Circle::writeScopeInt(datastructures::IndentFileWriter& file,
                           const datastructures::IdentifierType& identifierType) const {
  file.newLine();
  file.write("(circle ");
  identifierType.write(layer->name, file.stream());
  for (double value : coor) {
    file.write(" ");
    file.write(std::to_string(static_cast<int>(javaRound(value))));
  }
  file.write(")");
}

}  // namespace freerouting::io::specctra::parser
