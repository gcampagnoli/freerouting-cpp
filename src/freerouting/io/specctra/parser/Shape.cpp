#include "freerouting/io/specctra/parser/Shape.hpp"

#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/PolylineArea.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/Circle.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/Path.hpp"
#include "freerouting/io/specctra/parser/Polygon.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <vector>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
namespace planar = geometry::planar;

bool tokenToDoubleOrInteger(const Token& token, double& value) {
  if (token.isDouble() || token.isInteger()) {
    value = token.doubleValue();
    return true;
  }
  return false;
}

namespace {

LayerPtr getLayer(const LayerStructure* layerStructure, const std::string& layerName) {
  if (layerName == Keyword::PCB_SCOPE->getName()) {
    return Layer::PCB;
  }
  if (layerName == Keyword::SIGNAL->getName()) {
    return Layer::SIGNAL;
  }
  if (layerStructure == nullptr) {
    logger::warn("Shape.read_circle_scope: layerStructure != null expected");
    return nullptr;
  }
  int layerIndex = layerStructure->getNo(layerName);
  if (layerIndex < 0 || layerIndex >= static_cast<int>(layerStructure->layers.size())) {
    logger::warn("Shape.read_circle_scope: layer with name '" + layerName +
                 "' not found in layer structure.");
    return nullptr;
  }
  return layerStructure->layers[layerIndex];
}

LayerPtr findLayerByExactName(const LayerStructure* layerStructure, const std::string& layerName) {
  if (layerStructure == nullptr) {
    return nullptr;
  }
  for (const auto& layer : layerStructure->layers) {
    if (layerName == layer->name) {
      return layer;
    }
  }
  return nullptr;
}

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

}  // namespace

ShapePtr Shape::readScope(IJFlexScanner& scanner, const LayerStructure* layerStructure) {
  Token nextToken = scanner.nextToken();
  if (nextToken.is(Keyword::OPEN_BRACKET)) {
    nextToken = scanner.nextToken();
  }
  return readScopeFromKeyword(scanner, nextToken, layerStructure);
}

ShapePtr Shape::readScopeFromKeyword(IJFlexScanner& scanner, const Token& keyword,
                                     const LayerStructure* layerStructure) {
  if (keyword.is(Keyword::RECTANGLE)) {
    return readRectangleScope(scanner, layerStructure);
  }
  if (keyword.is(Keyword::POLYGON)) {
    return readPolygonScope(scanner, layerStructure);
  }
  if (keyword.is(Keyword::CIRCLE)) {
    return readCircleScope(scanner, layerStructure);
  }
  if (keyword.is(Keyword::POLYGON_PATH)) {
    return readPolygonPathScope(scanner, layerStructure);
  }
  if (keyword.is(Keyword::POLYLINE_PATH)) {
    return readPolylinePathScope(scanner, layerStructure);
  }
  ScopeKeyword::skipScope(scanner);
  return nullptr;
}

std::shared_ptr<PolylinePath> Shape::readPolylinePathScope(IJFlexScanner& scanner,
                                                           const LayerStructure* layerStructure) {
  std::string layerName = scanner.nextString();
  const LayerPtr layer = getLayer(layerStructure, layerName);
  std::vector<Token> cornerList;
  for (;;) {
    Token nextToken = scanner.nextToken();
    // Java loops forever at end of file here; stop instead.
    if (nextToken.is(Keyword::CLOSED_BRACKET) || nextToken.isNull()) {
      break;
    }
    cornerList.push_back(nextToken);
  }
  if (cornerList.size() < 5) {
    logger::warn("PolylinePath.read_scope: too few numbers in scope" + at(scanner));
    return nullptr;
  }
  double width = 0;
  if (!tokenToDoubleOrInteger(cornerList[0], width)) {
    logger::warn("PolylinePath.read_scope: number expected" + at(scanner));
    return nullptr;
  }
  std::vector<double> corners(cornerList.size() - 1);
  for (std::size_t i = 0; i < corners.size(); i++) {
    if (!tokenToDoubleOrInteger(cornerList[i + 1], corners[i])) {
      logger::warn("Shape.read_polygon_path_scope: number expected" + at(scanner));
      return nullptr;
    }
  }
  return std::make_shared<PolylinePath>(layer, width, std::move(corners));
}

std::optional<Shape::ReadAreaScopeResult> Shape::readAreaScope(IJFlexScanner& scanner,
                                                               const LayerStructure* layerStructure,
                                                               bool skipWindowScopes) {
  ReadAreaScopeResult result;
  bool resultOk = true;
  Token nextToken = scanner.nextToken();
  if (nextToken.isString()) {
    const std::string& currentName = nextToken.string();
    scanner.setScopeIdentifier(currentName);
    if (!currentName.empty()) {
      result.areaName = currentName;
    }
  }
  ShapePtr currentShape = Shape::readScope(scanner, layerStructure);
  if (currentShape == nullptr) {
    logger::warn("Shape.read_area_scope: could not read shape" + at(scanner));
    resultOk = false;
  }
  result.shapeList.push_back(currentShape);
  nextToken = Token();
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Shape.read_area_scope: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::WINDOW) && !skipWindowScopes) {
        ShapePtr holeShape = Shape::readScope(scanner, layerStructure);
        result.shapeList.push_back(holeShape);
        nextToken = scanner.nextToken();
        if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
          logger::warn("Shape.read_area_scope: closed bracket expected" + at(scanner));
          return std::nullopt;
        }
      } else if (nextToken.is(Keyword::CLEARANCE_CLASS)) {
        result.clearanceClassName = DsnFile::readStringScope(scanner);
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  if (!resultOk) {
    return std::nullopt;
  }
  return result;
}

RectanglePtr Shape::readRectangleScope(IJFlexScanner& scanner, const LayerStructure* layerStructure) {
  std::string layerName = scanner.nextString();
  LayerPtr rectLayer = getLayer(layerStructure, layerName);
  if (rectLayer == nullptr) {
    rectLayer = getLayer(layerStructure, Keyword::SIGNAL->getName());
  }
  std::array<double, 4> rectCoor{};
  for (int i = 0; i < 4; i++) {
    Token nextToken = scanner.nextToken();
    if (!tokenToDoubleOrInteger(nextToken, rectCoor[i])) {
      logger::warn("Shape.read_rectangle_scope: number expected" + at(scanner));
      return nullptr;
    }
  }
  Token nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Shape.read_rectangle_scope ) expected" + at(scanner));
    return nullptr;
  }
  if (rectLayer == nullptr) {
    return nullptr;
  }
  return std::make_shared<Rectangle>(rectLayer, rectCoor);
}

std::shared_ptr<Polygon> Shape::readPolygonScope(IJFlexScanner& scanner,
                                                 const LayerStructure* layerStructure) {
  LayerPtr polygonLayer;
  bool layerOk = true;
  Token nextToken = scanner.nextToken();
  if (nextToken.is(Keyword::PCB_SCOPE) || nextToken.is(Keyword::SIGNAL)) {
    std::string text = scanner.yytext();
    LayerPtr namedLayer =
        nextToken.keyword()->getName() == text ? nullptr : findLayerByExactName(layerStructure, text);
    if (namedLayer != nullptr) {
      polygonLayer = namedLayer;
    } else if (nextToken.is(Keyword::PCB_SCOPE)) {
      polygonLayer = Layer::PCB;
    } else {
      polygonLayer = Layer::SIGNAL;
    }
  } else {
    if (layerStructure == nullptr) {
      logger::warn("Shape.read_polygon_scope: only layer types pcb or signal expected" + at(scanner));
      return nullptr;
    }
    if (!nextToken.isString()) {
      logger::warn("Shape.read_polygon_scope: layer name string expected" + at(scanner));
      return nullptr;
    }
    int layerIndex = layerStructure->getNo(nextToken.string());
    if (layerIndex < 0 || layerIndex >= static_cast<int>(layerStructure->layers.size())) {
      logger::warn("Shape.read_polygon_scope: layer name '" + nextToken.string() +
                   "' not found in layer structure " + at(scanner));
      layerOk = false;
    } else {
      polygonLayer = layerStructure->layers[layerIndex];
    }
  }
  // the aperture width (ignored)
  scanner.nextToken();
  std::vector<Token> coorList;
  for (;;) {
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Shape.read_polygon_scope: unexpected end of file" + at(scanner));
      return nullptr;
    }
    if (nextToken.is(Keyword::OPEN_BRACKET)) {
      ScopeKeyword::skipScope(scanner);
      nextToken = scanner.nextToken();
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    coorList.push_back(nextToken);
  }
  if (!layerOk) {
    return nullptr;
  }
  std::vector<double> coorArr(coorList.size());
  for (std::size_t i = 0; i < coorArr.size(); i++) {
    if (!tokenToDoubleOrInteger(coorList[i], coorArr[i])) {
      logger::warn("Shape.read_polygon_scope: number expected" + at(scanner));
      return nullptr;
    }
  }
  return std::make_shared<Polygon>(polygonLayer, std::move(coorArr));
}

std::shared_ptr<Circle> Shape::readCircleScope(IJFlexScanner& scanner,
                                               const LayerStructure* layerStructure) {
  std::string layerName = scanner.nextString();
  LayerPtr circleLayer = getLayer(layerStructure, layerName);
  if (circleLayer == nullptr) {
    logger::warn("Circle.read_circle_scope: layer with name '" + layerName +
                 "' not found in layer structure" + at(scanner));
  }
  std::array<double, 3> circleCoor{};
  int currentIndex = 0;
  for (;;) {
    Token nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (currentIndex > 2) {
      logger::warn("Shape.read_circle_scope: closed bracket expected" + at(scanner));
      return nullptr;
    }
    if (!tokenToDoubleOrInteger(nextToken, circleCoor[currentIndex])) {
      logger::warn("Shape.read_circle_scope: number expected" + at(scanner));
      return nullptr;
    }
    ++currentIndex;
  }
  if (circleLayer == nullptr) {
    return nullptr;
  }
  return std::make_shared<Circle>(circleLayer, circleCoor);
}

std::shared_ptr<PolygonPath> Shape::readPolygonPathScope(IJFlexScanner& scanner,
                                                         const LayerStructure* layerStructure) {
  std::string layerName = scanner.nextString();
  LayerPtr layer = getLayer(layerStructure, layerName);
  std::vector<Token> cornerList;
  for (;;) {
    Token nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::OPEN_BRACKET)) {
      ScopeKeyword::skipScope(scanner);
      nextToken = scanner.nextToken();
    }
    // Java loops forever at end of file here; stop instead.
    if (nextToken.is(Keyword::CLOSED_BRACKET) || nextToken.isNull()) {
      break;
    }
    cornerList.push_back(nextToken);
  }
  if (cornerList.size() < 5) {
    logger::debug(
        "Shape.read_polygon_path_scope: skipping path with too few coordinates (need at least 2 "
        "points)" +
        at(scanner));
    return nullptr;
  }
  if (layer == nullptr) {
    return nullptr;
  }
  double width = 0;
  if (!tokenToDoubleOrInteger(cornerList[0], width)) {
    logger::warn("Shape.read_polygon_path_scope: number expected" + at(scanner));
    return nullptr;
  }
  std::vector<double> coordinateArr(cornerList.size() - 1);
  for (std::size_t i = 0; i < coordinateArr.size(); i++) {
    if (!tokenToDoubleOrInteger(cornerList[i + 1], coordinateArr[i])) {
      logger::warn("Shape.read_polygon_path_scope: number expected" + at(scanner));
      return nullptr;
    }
  }
  return std::make_shared<PolygonPath>(layer, width, std::move(coordinateArr));
}

namespace {

planar::AreaPtr transformArea(const std::list<ShapePtr>& area,
                              const CoordinateTransform& coordinateTransform, bool relative,
                              const char* method) {
  int holeCount = static_cast<int>(area.size()) - 1;
  if (holeCount <= -1) {
    logger::warn(std::string("Shape.") + method + ": area.size() > 0 expected");
    return nullptr;
  }
  auto it = area.begin();
  const ShapePtr& boundary = *it++;
  // Java dereferences null shapes here (NullPointerException).
  if (boundary == nullptr) throw std::runtime_error("Shape.transform_area_to_board: null shape");
  planar::ShapePtr boundaryShape = relative ? boundary->transformToBoardRel(coordinateTransform)
                                            : boundary->transformToBoard(coordinateTransform);
  if (holeCount == 0) {
    return boundaryShape;
  }
  auto border = std::dynamic_pointer_cast<const planar::PolylineShape>(boundaryShape);
  if (border == nullptr) {
    logger::warn(std::string("Shape.") + method + ": PolylineShape expected");
    return nullptr;
  }
  std::vector<planar::PolylineShapePtr> holes(holeCount);
  for (int i = 0; i < holeCount; i++) {
    const ShapePtr& hole = *it++;
    if (hole == nullptr) throw std::runtime_error("Shape.transform_area_to_board: null shape");
    planar::ShapePtr holeShape = relative ? hole->transformToBoardRel(coordinateTransform)
                                          : hole->transformToBoard(coordinateTransform);
    holes[i] = std::dynamic_pointer_cast<const planar::PolylineShape>(holeShape);
    if (holes[i] == nullptr) {
      logger::warn("Shape.transform_area_to_board: PolylineShape expected");
      return nullptr;
    }
  }
  return planar::PolylineArea::make(border, std::move(holes));
}

}  // namespace

planar::AreaPtr Shape::transformAreaToBoard(const std::list<ShapePtr>& area,
                                            const CoordinateTransform& coordinateTransform) {
  return transformArea(area, coordinateTransform, false, "transform_area_to_board");
}

planar::AreaPtr Shape::transformAreaToBoardRel(const std::list<ShapePtr>& area,
                                               const CoordinateTransform& coordinateTransform) {
  return transformArea(area, coordinateTransform, true, "transform_area_to_board_rel");
}

void Shape::writeHoleScope(datastructures::IndentFileWriter& file,
                           const datastructures::IdentifierType& identifierType) const {
  file.startScope();
  file.write("window");
  writeScope(file, identifierType);
  file.endScope();
}

}  // namespace freerouting::io::specctra::parser
