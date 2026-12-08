#include "freerouting/io/specctra/parser/Rectangle.hpp"

#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"

#include <algorithm>

namespace freerouting::io::specctra::parser {

namespace planar = geometry::planar;

RectanglePtr Rectangle::boundingBox() const {
  return std::const_pointer_cast<Rectangle>(shared_from_this());
}

RectanglePtr Rectangle::unionWith(const Rectangle& other) const {
  std::array<double, 4> resultCoor{std::min(coor[0], other.coor[0]), std::min(coor[1], other.coor[1]),
                                   std::max(coor[2], other.coor[2]), std::max(coor[3], other.coor[3])};
  return std::make_shared<Rectangle>(layer, resultCoor);
}

planar::ShapePtr Rectangle::transformToBoardRel(const CoordinateTransform& coordinateTransform) const {
  int boxCoor[4];
  for (int i = 0; i < 4; i++) {
    boxCoor[i] = static_cast<int>(javaRound(coordinateTransform.dsnToBoard(coor[i])));
  }
  if (boxCoor[1] <= boxCoor[3]) {
    return planar::IntBox::make(boxCoor[0], boxCoor[1], boxCoor[2], boxCoor[3]);
  }
  return planar::IntBox::make(boxCoor[0], boxCoor[3], boxCoor[2], boxCoor[1]);
}

planar::ShapePtr Rectangle::transformToBoard(const CoordinateTransform& coordinateTransform) const {
  double currentPoint[2] = {std::min(coor[0], coor[2]), std::min(coor[1], coor[3])};
  planar::FloatPoint lowerLeft = coordinateTransform.dsnToBoard(currentPoint);
  currentPoint[0] = std::max(coor[0], coor[2]);
  currentPoint[1] = std::max(coor[1], coor[3]);
  planar::FloatPoint upperRight = coordinateTransform.dsnToBoard(currentPoint);
  return std::make_shared<const planar::IntBox>(lowerLeft.round(), upperRight.round());
}

void Rectangle::writeScope(datastructures::IndentFileWriter& file,
                           const datastructures::IdentifierType& identifier) const {
  file.newLine();
  file.write("(rect ");
  identifier.write(layer->name, file.stream());
  for (double value : coor) {
    file.write(" ");
    file.write(javaDoubleToString(value));
  }
  file.write(")");
}

void Rectangle::writeScopeInt(datastructures::IndentFileWriter& file,
                              const datastructures::IdentifierType& identifier) const {
  file.newLine();
  file.write("(rect ");
  identifier.write(layer->name, file.stream());
  for (double value : coor) {
    file.write(" ");
    file.write(std::to_string(static_cast<int>(javaRound(value))));
  }
  file.write(")");
}

}  // namespace freerouting::io::specctra::parser
