#include "freerouting/FastCast.hpp"
#include "freerouting/io/specctra/parser/Library.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/PadOval.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/core/library/Packages.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/PolygonShape.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/KiCadRoundRectPad.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/Package.hpp"
#include "freerouting/io/specctra/parser/Path.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <cmath>
#include <map>
#include <regex>
#include <stdexcept>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
namespace planar = geometry::planar;
namespace library = core::library;

namespace {

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

bool isKiCad(const ReadScopeParameter& scopeParameter) {
  return scopeParameter.hostCad && javaToLowerCase(*scopeParameter.hostCad).find("kicad") != std::string::npos;
}

void generateMissingKeepoutNames(const std::string& keepoutType, std::list<Shape::ReadAreaScopeResult>& keepoutList) {
  bool allNamesExisting = true;
  for (const Shape::ReadAreaScopeResult& currentKeepout : keepoutList) {
    if (!currentKeepout.areaName) {
      allNamesExisting = false;
      break;
    }
  }
  if (allNamesExisting) {
    return;
  }
  int currentNameIndex = 1;
  for (Shape::ReadAreaScopeResult& currentKeepout : keepoutList) {
    currentKeepout.areaName = keepoutType + std::to_string(currentNameIndex);
    ++currentNameIndex;
  }
}

std::vector<library::Package::Keepout> transformKeepouts(const std::list<Shape::ReadAreaScopeResult>& keepoutList,
                                                         const CoordinateTransform& coordinateTransform) {
  std::vector<library::Package::Keepout> result;
  result.reserve(keepoutList.size());
  for (const Shape::ReadAreaScopeResult& currentKeepout : keepoutList) {
    if (currentKeepout.shapeList.empty()) {
      throw std::runtime_error("Library.read_scope: keepout without shapes (NoSuchElementException)");
    }
    const LayerPtr currentLayer = currentKeepout.shapeList.front()->layer;
    planar::AreaPtr currentArea = Shape::transformAreaToBoardRel(currentKeepout.shapeList, coordinateTransform);
    result.push_back(library::Package::Keepout{currentKeepout.areaName.value_or(""), currentArea, currentLayer->no});
  }
  return result;
}

}  // namespace

bool Library::readPadstackScope(IJFlexScanner& scanner, const LayerStructure& layerStructure,
                                const CoordinateTransform* coordinateTransform,
                                library::Padstacks& boardPadstacks,
                                std::optional<board::model::structure::Unit> kicadDsnUnit) {
  std::string padstackName;
  bool isDrilllable = true;
  bool placedAbsolute = false;
  std::optional<double> drillDiameter;
  std::list<ShapePtr> shapeList;
  Token nextToken = scanner.nextToken();
  if (nextToken.isString()) {
    padstackName = nextToken.string();
    scanner.setScopeIdentifier(padstackName);
  } else {
    logger::warn("Library.read_padstack_scope: unexpected padstack identifier" + at(scanner));
    return false;
  }
  while (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Library.read_padstack_scope: unexpected end of file" + at(scanner));
      return false;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::SHAPE)) {
        ShapePtr currentShape = Shape::readScope(scanner, &layerStructure);
        if (currentShape != nullptr) {
          if (kicadDsnUnit) {
            currentShape = KiCadRoundRectPad::correct(padstackName, currentShape, *kicadDsnUnit, coordinateTransform);
          }
          shapeList.push_back(currentShape);
        }
        Token currentNextToken = scanner.nextToken();
        while (currentNextToken.is(Keyword::OPEN_BRACKET)) {
          skipScope(scanner);
          currentNextToken = scanner.nextToken();
        }
        if (!currentNextToken.is(Keyword::CLOSED_BRACKET)) {
          logger::warn("Library.read_padstack_scope: closing bracket expected" + at(scanner));
          return false;
        }
      } else if (nextToken.is(Keyword::ATTACH)) {
        isDrilllable = DsnFile::readOnOffScope(scanner);
      } else if (nextToken.is(Keyword::ABSOLUTE)) {
        placedAbsolute = DsnFile::readOnOffScope(scanner);
      } else if (nextToken.isString() && nextToken.string() == "freerouting_drill_diameter") {
        Token diaToken = scanner.nextToken();
        double diameter = std::nan("");
        if (diaToken.isInteger()) {
          diameter = diaToken.integer();
        } else if (diaToken.isDouble()) {
          diameter = diaToken.doubleValue();
        }
        if (!std::isfinite(diameter) || diameter < 0 || !scanner.nextToken().is(Keyword::CLOSED_BRACKET)) {
          logger::warn("Invalid native drill diameter in padstack '" + padstackName + "'");
          return false;
        }
        drillDiameter = diameter;
      } else {
        skipScope(scanner);
      }
    }
  }
  library::Padstack* existingPadstack = boardPadstacks.get(padstackName);
  if (existingPadstack != nullptr && padstackName == existingPadstack->name) {
    return true;
  }
  if (shapeList.empty()) {
    logger::warn("Library.read_padstack_scope: shape not found for padstack with name '" + padstackName + "'");
    return true;
  }
  if (coordinateTransform == nullptr) throwJavaNullPointer("Library.read_padstack_scope: coordinate transform");
  const std::size_t layerCount = layerStructure.layers.size();
  std::vector<bool> isGenericDefault(layerCount, false);
  std::vector<std::vector<planar::ConvexShapePtr>> layerPieces(layerCount);
  std::map<const planar::ConvexShape*, library::PadOval> ovalOfPiece;
  for (const ShapePtr& padShape : shapeList) {
    planar::ShapePtr currentShape = padShape->transformToBoardRel(*coordinateTransform);
    std::vector<planar::ConvexShapePtr> pieces;
    if (auto shape1 = std::dynamic_pointer_cast<const planar::ConvexShape>(currentShape)) {
      pieces.push_back(shape1);
      if (const auto* path = dynamic_cast<const PolygonPath*>(padShape.get())) {
        std::optional<library::PadOval> oval = path->padOvalRel(*coordinateTransform);
        if (oval) {
          ovalOfPiece.emplace(shape1.get(), *oval);
        }
      }
    } else {
      std::vector<planar::TileShapePtr> convexPieces;
      if (currentShape != nullptr) {
        convexPieces = currentShape->splitToConvex();
      }
      if (!convexPieces.empty()) {
        for (const planar::TileShapePtr& piece : convexPieces) {
          planar::ConvexShapePtr convexPiece = piece;
          if (fastCast<const planar::Simplex>(piece.get()) != nullptr) {
            convexPiece = piece->simplify();
          }
          pieces.push_back(convexPiece);
        }
      } else {
        if (auto shape = std::dynamic_pointer_cast<const planar::PolygonShape>(currentShape)) {
          currentShape = shape->convexHull();
        }
        std::optional<std::vector<planar::TileShapePtr>> fallback;
        if (currentShape != nullptr) {
          fallback = currentShape->splitToConvex();
        }
        if (fallback && fallback->size() != 1) {
          logger::warn("Library.read_padstack_scope: convex shape expected" + at(scanner));
        }
        planar::ConvexShapePtr fallbackShape = (fallback && !fallback->empty()) ? (*fallback)[0] : nullptr;
        if (fallbackShape != nullptr && fastCast<const planar::Simplex>(fallbackShape.get()) != nullptr) {
          fallbackShape = (*fallback)[0]->simplify();
        }
        if (fallbackShape != nullptr) {
          pieces.push_back(fallbackShape);
        }
      }
    }
    std::vector<planar::ConvexShapePtr> validatedPieces;
    validatedPieces.reserve(pieces.size());
    for (planar::ConvexShapePtr p : pieces) {
      if (p != nullptr) {
        if (p->dimension() < 2) {
          logger::warn("Library.read_padstack_scope: the shape of padstack '" + padstackName +
                       "' is not an area. We will enlarge it as a workaround, but it may result in unintended "
                       "consequences.");
          p = p->offset(1);
        }
        if (p->dimension() >= 2) {
          validatedPieces.push_back(p);
        }
      }
    }
    if (padShape->layer == Layer::PCB || padShape->layer == Layer::SIGNAL) {
      for (std::size_t l = 0; l < layerCount; l++) {
        if (isGenericDefault[l]) {
          layerPieces[l].insert(layerPieces[l].end(), validatedPieces.begin(), validatedPieces.end());
        } else if (layerPieces[l].empty()) {
          layerPieces[l].insert(layerPieces[l].end(), validatedPieces.begin(), validatedPieces.end());
          isGenericDefault[l] = true;
        } else {
          layerPieces[l].insert(layerPieces[l].end(), validatedPieces.begin(), validatedPieces.end());
        }
      }
    } else {
      int shapeLayer = layerStructure.getNo(padShape->layer->name);
      if (shapeLayer < 0 || shapeLayer >= static_cast<int>(layerCount)) {
        logger::warn("Library.read_padstack_scope: layer number found" + at(scanner));
        return false;
      }
      if (isGenericDefault[shapeLayer]) {
        layerPieces[shapeLayer].clear();
        isGenericDefault[shapeLayer] = false;
      }
      layerPieces[shapeLayer].insert(layerPieces[shapeLayer].end(), validatedPieces.begin(),
                                     validatedPieces.end());
    }
  }
  std::vector<planar::ConvexShapePtr> padstackShapes(layerCount);
  std::vector<std::vector<planar::ConvexShapePtr>> auxiliaryShapes(layerCount);
  std::vector<std::optional<library::PadOval>> ovals(layerCount);
  bool hasOvals = false;
  bool hasNonConvex = false;
  for (std::size_t l = 0; l < layerCount; l++) {
    const std::vector<planar::ConvexShapePtr>& pieces = layerPieces[l];
    if (pieces.empty()) {
      continue;
    }
    if (pieces.size() == 1) {
      padstackShapes[l] = pieces[0];
      auto it = ovalOfPiece.find(pieces[0].get());
      if (it != ovalOfPiece.end()) {
        ovals[l] = it->second;
      }
      hasOvals |= ovals[l].has_value();
    } else {
      hasNonConvex = true;
      logger::warn("Library.read_padstack_scope: Padstack '" + padstackName + "' contains non-convex custom geometry (" +
                   std::to_string(pieces.size()) + " convex tiles on layer " + std::to_string(l) +
                   "). Decomposing into primary core pin and auxiliary copper obstacles.");
      int coreIndex = -1;
      for (std::size_t p = 0; p < pieces.size(); p++) {
        if (pieces[p]->contains(*planar::Point::ZERO())) {
          coreIndex = static_cast<int>(p);
          break;
        }
      }
      if (coreIndex < 0) {
        double maxArea = -1;
        for (std::size_t p = 0; p < pieces.size(); p++) {
          double area = pieces[p]->area();
          if (area > maxArea) {
            maxArea = area;
            coreIndex = static_cast<int>(p);
          }
        }
      }
      if (coreIndex < 0) {
        coreIndex = 0;
      }
      padstackShapes[l] = pieces[coreIndex];
      std::vector<planar::ConvexShapePtr> aux;
      aux.reserve(pieces.size() - 1);
      for (std::size_t p = 0; p < pieces.size(); p++) {
        if (static_cast<int>(p) != coreIndex) {
          aux.push_back(pieces[p]);
        }
      }
      auxiliaryShapes[l] = std::move(aux);
    }
  }
  library::Padstack* padstack = boardPadstacks.add(padstackName, std::move(padstackShapes),
                                                   std::move(auxiliaryShapes), isDrilllable, placedAbsolute);
  if (drillDiameter) {
    padstack->setExplicitDrillRadius(coordinateTransform->dsnToBoard(*drillDiameter) / 2.0);
  }
  if (hasNonConvex) {
    padstack->hasNonConvexGeometry = true;
  }
  if (hasOvals) {
    padstack->setOvals(std::move(ovals));
  }
  return true;
}

bool Library::readScope(ReadScopeParameter& scopeParameter) const {
  board::facade::RoutingBoard* board = scopeParameter.boardHandling.getRoutingBoard();
  if (board == nullptr) throwJavaNullPointer("Library.read_scope: board");
  if (scopeParameter.layerStructure == nullptr) throwJavaNullPointer("Library.read_scope: layer structure");
  board->library->padstacks = std::make_unique<library::Padstacks>(board->layerStructure);
  const CoordinateTransform* coordinateTransform =
      scopeParameter.coordinateTransform ? &*scopeParameter.coordinateTransform : nullptr;
  std::list<Package> packageList;
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Library.read_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(Keyword::PADSTACK)) {
        std::optional<board::model::structure::Unit> kicadUnit;
        if (isKiCad(scopeParameter)) {
          kicadUnit = scopeParameter.unit;
        }
        if (!readPadstackScope(scopeParameter.scanner, *scopeParameter.layerStructure, coordinateTransform,
                               *board->library->padstacks, kicadUnit)) {
          return false;
        }
      } else if (nextToken.is(Keyword::IMAGE)) {
        std::optional<Package> currentPackage =
            Package::readScope(scopeParameter.scanner, scopeParameter.layerStructure.get());
        if (!currentPackage) {
          return false;
        }
        packageList.push_back(std::move(*currentPackage));
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
  }
  board->library->packages = std::make_unique<library::Packages>(*board->library->padstacks);
  if (!packageList.empty() && coordinateTransform == nullptr) {
    throwJavaNullPointer("Library.read_scope: coordinate transform");
  }
  static const std::regex suffixPattern(R"(\.\d+)");
  for (Package& currentPackage : packageList) {
    std::vector<library::Package::Pin> pins;
    pins.reserve(currentPackage.pinInfoArr.size());
    for (const Package::PinInfo& pinInfo : currentPackage.pinInfoArr) {
      planar::FloatPoint exactRel = coordinateTransform->dsnToBoardRel(pinInfo.relCoor.data());
      library::Padstack* boardPadstack = board->library->padstacks->get(pinInfo.padstackName);
      if (boardPadstack == nullptr) {
        boardPadstack =
            board->library->padstacks->get(std::regex_replace(pinInfo.padstackName, suffixPattern, ""));
      }
      if (boardPadstack == nullptr) {
        logger::warn("Library.read_scope: board padstack '" + pinInfo.padstackName + "' not found" +
                     at(scopeParameter.scanner));
        return false;
      }
      pins.emplace_back(pinInfo.pinName, boardPadstack->id, exactRel, pinInfo.rotation);
    }
    std::vector<planar::ShapePtr> outlines(currentPackage.outline.size());
    std::vector<double> outlineWidths(currentPackage.outline.size(), 0.0);
    std::vector<bool> outlineIsClosed(currentPackage.outline.size(), false);
    auto it3 = currentPackage.outline.begin();
    for (std::size_t i = 0; i < outlines.size(); i++, ++it3) {
      const ShapePtr& currentShape = *it3;
      if (currentShape != nullptr) {
        outlines[i] = currentShape->transformToBoardRel(*coordinateTransform);
        if (const auto* path = dynamic_cast<const Path*>(currentShape.get())) {
          outlineWidths[i] = path->width;
          const std::vector<double>& coords = path->coordinateArr;
          if (coords.size() >= 4) {
            outlineIsClosed[i] =
                coords[0] == coords[coords.size() - 2] && coords[1] == coords[coords.size() - 1];
          }
        } else {
          outlineWidths[i] = 0.0;
          outlineIsClosed[i] = true;
        }
      } else {
        logger::warn("Library.read_scope: outline shape is null" + at(scopeParameter.scanner));
      }
    }
    generateMissingKeepoutNames("keepout_", currentPackage.keepouts);
    generateMissingKeepoutNames("via_keepout_", currentPackage.viaKeepouts);
    generateMissingKeepoutNames("place_keepout_", currentPackage.placeKeepouts);
    std::vector<library::Package::Keepout> keepouts =
        transformKeepouts(currentPackage.keepouts, *coordinateTransform);
    std::vector<library::Package::Keepout> viaKeepouts =
        transformKeepouts(currentPackage.viaKeepouts, *coordinateTransform);
    std::vector<library::Package::Keepout> placeKeepoutArr =
        transformKeepouts(currentPackage.placeKeepouts, *coordinateTransform);
    board->library->packages->add(currentPackage.name, std::move(pins), std::move(outlines),
                                  std::move(outlineWidths), std::move(outlineIsClosed), std::move(keepouts),
                                  std::move(viaKeepouts), std::move(placeKeepoutArr), currentPackage.isFront);
  }
  return true;
}

}  // namespace freerouting::io::specctra::parser
