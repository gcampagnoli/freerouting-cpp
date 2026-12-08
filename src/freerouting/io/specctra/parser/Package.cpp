#include "freerouting/io/specctra/parser/Package.hpp"

#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <stdexcept>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

namespace {

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

}  // namespace

std::optional<Package> Package::readScope(IJFlexScanner& scanner, const LayerStructure* layerStructure) {
  bool isFront = true;
  std::list<ShapePtr> outline;
  std::list<Shape::ReadAreaScopeResult> keepouts;
  std::list<Shape::ReadAreaScopeResult> viaKeepouts;
  std::list<Shape::ReadAreaScopeResult> placeKeepouts;
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Package.read_scope: String expected" + at(scanner));
    return std::nullopt;
  }
  const std::string packageName = nextToken.string();
  scanner.setScopeIdentifier(packageName);
  std::vector<PinInfo> pinInfoList;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Package.read_scope: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::PIN)) {
        std::optional<PinInfo> nextPin = readPinInfo(scanner);
        if (!nextPin) {
          return std::nullopt;
        }
        pinInfoList.push_back(std::move(*nextPin));
      } else if (nextToken.is(Keyword::SIDE)) {
        isFront = readPlacementSide(scanner);
      } else if (nextToken.is(Keyword::OUTLINE)) {
        ShapePtr currentShape = Shape::readScope(scanner, layerStructure);
        if (currentShape != nullptr) {
          outline.push_back(currentShape);
        }
        nextToken = scanner.nextToken();
        if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
          logger::warn("Package.read_scope: closed bracket expected" + at(scanner));
          return std::nullopt;
        }
      } else if (nextToken.is(Keyword::KEEPOUT)) {
        auto keepoutArea = Shape::readAreaScope(scanner, layerStructure, false);
        if (keepoutArea) {
          keepouts.push_back(std::move(*keepoutArea));
        } else {
          logger::error("Package.read_scope: could not read keepout area of package '" + packageName + "'");
        }
      } else if (nextToken.is(Keyword::VIA_KEEPOUT)) {
        auto keepoutArea = Shape::readAreaScope(scanner, layerStructure, false);
        if (keepoutArea) {
          viaKeepouts.push_back(std::move(*keepoutArea));
        }
      } else if (nextToken.is(Keyword::PLACE_KEEPOUT)) {
        auto keepoutArea = Shape::readAreaScope(scanner, layerStructure, false);
        if (keepoutArea) {
          placeKeepouts.push_back(std::move(*keepoutArea));
        }
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  return Package{packageName,         std::move(pinInfoList),   std::move(outline), std::move(keepouts),
                 std::move(viaKeepouts), std::move(placeKeepouts), isFront};
}

std::optional<Package::PinInfo> Package::readPinInfo(IJFlexScanner& scanner) {
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString() && !nextToken.isInteger()) {
    logger::warn("Package.read_pin_info: String or Integer expected" + at(scanner));
    return std::nullopt;
  }
  const std::string padstackName =
      nextToken.isString() ? nextToken.string() : std::to_string(nextToken.integer());
  double rotation = 0;
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  nextToken = scanner.nextToken();
  if (nextToken.is(Keyword::OPEN_BRACKET)) {
    nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::ROTATE)) {
      rotation = readRotation(scanner);
    } else {
      ScopeKeyword::skipScope(scanner);
    }
    scanner.yybegin(SpecctraDsnStreamReader::NAME);
    nextToken = scanner.nextToken();
  }
  if (!nextToken.isString() && !nextToken.isInteger()) {
    logger::warn("Package.read_pin_info: String or Integer expected" + at(scanner));
    return std::nullopt;
  }
  std::string pinName = nextToken.isString() ? nextToken.string() : std::to_string(nextToken.integer());
  std::array<double, 2> pinCoor{};
  for (int i = 0; i < 2; i++) {
    nextToken = scanner.nextToken();
    if (nextToken.isDouble()) {
      pinCoor[i] = nextToken.doubleValue();
    } else if (nextToken.isInteger()) {
      pinCoor[i] = nextToken.integer();
    } else {
      logger::warn("Package.read_pin_info: number expected" + at(scanner));
      return std::nullopt;
    }
  }
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Package.read_pin_info: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::ROTATE)) {
        rotation = readRotation(scanner);
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  return PinInfo{padstackName, std::move(pinName), pinCoor, rotation};
}

double Package::readRotation(IJFlexScanner& scanner) {
  std::string nextString = scanner.nextString();
  std::optional<double> parsed = javaParseDouble(nextString);
  if (!parsed) {
    // Java: NumberFormatException from Double.parseDouble.
    throw std::invalid_argument("Package.read_rotation: invalid number '" + nextString + "'");
  }
  Token nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Package.read_rotation: closing bracket expected" + at(scanner));
  }
  return *parsed;
}

bool Package::readPlacementSide(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  bool result = !nextToken.is(Keyword::BACK);
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Package.read_placement_side: closing bracket expected" + at(scanner));
  }
  return result;
}

}  // namespace freerouting::io::specctra::parser
