#include "freerouting/io/specctra/parser/Path.hpp"

#include "freerouting/core/library/PadOval.hpp"
#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <limits>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
namespace planar = geometry::planar;

namespace {

planar::ShapePtr pathToBoard(const std::vector<planar::FloatPoint>& corners, double offset) {
  if (corners.size() <= 2) {
    planar::IntOctagonPtr boundingOct = planar::FloatPoint::boundingOctagon(corners);
    return boundingOct->enlarge(offset);
  }
  std::vector<planar::PointPtr> roundedCornerArr(corners.size());
  for (std::size_t i = 0; i < corners.size(); i++) {
    roundedCornerArr[i] = corners[i].round();
  }
  planar::ShapePtr result = planar::PolygonShape::make(roundedCornerArr);
  if (offset > 0) {
    result = result->boundingTile()->enlarge(offset);
  }
  return result;
}

void writePathScope(datastructures::IndentFileWriter& file,
                    const datastructures::IdentifierType& identifierType, const char* keyword,
                    const Path& path, bool asInt, int coordinatesPerLine, bool trailingSpace) {
  file.startScope();
  file.write(keyword);
  identifierType.write(path.layer->name, file.stream());
  file.write(" ");
  file.write(javaDoubleToString(path.width));
  std::size_t lineCount = path.coordinateArr.size() / coordinatesPerLine;
  for (std::size_t i = 0; i < lineCount; i++) {
    file.newLine();
    for (int j = 0; j < coordinatesPerLine; j++) {
      double value = path.coordinateArr[coordinatesPerLine * i + j];
      file.write(asInt ? std::to_string(static_cast<int>(javaRound(value))) : javaDoubleToString(value));
      if (trailingSpace || j + 1 < coordinatesPerLine) file.write(" ");
    }
  }
  file.endScope();
}

}  // namespace

void PolygonPath::writeScope(datastructures::IndentFileWriter& file,
                             const datastructures::IdentifierType& identifierType) const {
  writePathScope(file, identifierType, "path ", *this, false, 2, false);
}

void PolygonPath::writeScopeInt(datastructures::IndentFileWriter& file,
                                const datastructures::IdentifierType& identifierType) const {
  writePathScope(file, identifierType, "path ", *this, true, 2, false);
}

planar::ShapePtr PolygonPath::transformToBoard(const CoordinateTransform& coordinateTransform) const {
  std::vector<planar::FloatPoint> corners(coordinateArr.size() / 2);
  double currentPoint[2];
  for (std::size_t i = 0; i < corners.size(); i++) {
    currentPoint[0] = coordinateArr[2 * i];
    currentPoint[1] = coordinateArr[2 * i + 1];
    corners[i] = coordinateTransform.dsnToBoard(currentPoint);
  }
  const double offset = coordinateTransform.dsnToBoard(width) / 2;
  return pathToBoard(corners, offset);
}

std::optional<core::library::PadOval> PolygonPath::padOvalRel(
    const CoordinateTransform& coordinateTransform) const {
  int cornerCount = static_cast<int>(coordinateArr.size() / 2);
  double radius = coordinateTransform.dsnToBoard(width) / 2;
  if (cornerCount < 1 || cornerCount > 2 || !(radius > 0)) {
    return std::nullopt;
  }
  double startCoor[2] = {coordinateArr[0], coordinateArr[1]};
  double endCoor[2] = {coordinateArr[2 * cornerCount - 2], coordinateArr[2 * cornerCount - 1]};
  return core::library::PadOval{coordinateTransform.dsnToBoardRel(startCoor),
                                coordinateTransform.dsnToBoardRel(endCoor), radius};
}

planar::ShapePtr PolygonPath::transformToBoardRel(const CoordinateTransform& coordinateTransform) const {
  std::vector<planar::FloatPoint> corners(coordinateArr.size() / 2);
  double currentPoint[2];
  for (std::size_t i = 0; i < corners.size(); i++) {
    currentPoint[0] = coordinateArr[2 * i];
    currentPoint[1] = coordinateArr[2 * i + 1];
    corners[i] = coordinateTransform.dsnToBoardRel(currentPoint);
  }
  const double offset = coordinateTransform.dsnToBoard(width) / 2;
  return pathToBoard(corners, offset);
}

RectanglePtr PolygonPath::boundingBox() const {
  const double offset = width / 2;
  std::array<double, 4> bounds{static_cast<double>(std::numeric_limits<int>::max()),
                               static_cast<double>(std::numeric_limits<int>::max()),
                               static_cast<double>(std::numeric_limits<int>::min()),
                               static_cast<double>(std::numeric_limits<int>::min())};
  for (std::size_t i = 0; i < coordinateArr.size(); i++) {
    if (i % 2 == 0) {
      bounds[0] = std::min(bounds[0], coordinateArr[i] - offset);
      // sic: Java adds the offset after taking the maximum
      bounds[2] = std::max(bounds[2], coordinateArr[i]) + offset;
    } else {
      bounds[1] = std::min(bounds[1], coordinateArr[i] - offset);
      bounds[3] = std::max(bounds[3], coordinateArr[i] + offset);
    }
  }
  return std::make_shared<Rectangle>(layer, bounds);
}

void PolylinePath::writeScope(datastructures::IndentFileWriter& file,
                              const datastructures::IdentifierType& identifier) const {
  writePathScope(file, identifier, "polyline_path ", *this, false, 4, true);
}

void PolylinePath::writeScopeInt(datastructures::IndentFileWriter& file,
                                 const datastructures::IdentifierType& identifier) const {
  writePathScope(file, identifier, "polyline_path ", *this, true, 4, true);
}

planar::ShapePtr PolylinePath::transformToBoardRel(const CoordinateTransform&) const {
  logger::warn("PolylinePath.transform_to_board_rel not implemented");
  return nullptr;
}

planar::ShapePtr PolylinePath::transformToBoard(const CoordinateTransform&) const {
  logger::warn("PolylinePath.transform_to_board not implemented");
  return nullptr;
}

RectanglePtr PolylinePath::boundingBox() const {
  logger::warn("PolylinePath.boundingBox not implemented");
  return nullptr;
}

}  // namespace freerouting::io::specctra::parser
