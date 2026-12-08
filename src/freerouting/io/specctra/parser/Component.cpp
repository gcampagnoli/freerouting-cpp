#include "freerouting/io/specctra/parser/Component.hpp"

#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

namespace {

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

std::optional<ComponentPlacement::ItemClearanceInfo> readItemClearanceInfo(IJFlexScanner& scanner) {
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Component.read_item_clearance_info: String expected" + at(scanner));
    return std::nullopt;
  }
  std::string name = nextToken.string();
  std::optional<std::string> clClassName;
  nextToken = scanner.nextToken();
  while (nextToken.is(Keyword::OPEN_BRACKET)) {
    nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::CLEARANCE_CLASS) ||
        (nextToken.isString() && (javaEqualsIgnoreCase("clearance_class", nextToken.string()) ||
                                  javaEqualsIgnoreCase("clearanceClass", nextToken.string())))) {
      clClassName = DsnFile::readStringScope(scanner);
    } else {
      ScopeKeyword::skipScope(scanner);
    }
    nextToken = scanner.nextToken();
  }
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Component.read_item_clearance_info: ) expected" + at(scanner));
    return std::nullopt;
  }
  if (!clClassName) {
    logger::warn("Component.read_item_clearance_info: clearance class name not found" + at(scanner));
    return std::nullopt;
  }
  return ComponentPlacement::ItemClearanceInfo{name, *clClassName};
}

bool readLockType(IJFlexScanner& scanner) {
  bool result = false;
  for (;;) {
    Token nextToken = scanner.nextToken();
    if (nextToken.isNull() || nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (nextToken.is(Keyword::POSITION)) {
      result = true;
    }
  }
  return result;
}

std::optional<ComponentPlacement::ComponentLocation> readPlaceScope(IJFlexScanner& scanner) {
  ComponentPlacement::ComponentLocation result;
  result.name = scanner.nextString(true);
  result.isFront = true;
  result.rotation = 0;
  result.positionFixed = false;
  std::array<double, 2> location{};
  Token nextToken;
  for (int i = 0; i < 2; i++) {
    nextToken = scanner.nextToken();
    if (tokenToDoubleOrInteger(nextToken, location[i])) {
      continue;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      return result;  // unplaced component: no coordinates
    }
    logger::warn(
        "Component.read_place_scope: Double was expected as the second and third parameter of the "
        "component/place command" +
        at(scanner));
    return std::nullopt;
  }
  result.coor = location;
  nextToken = scanner.nextToken();
  if (nextToken.is(Keyword::BACK)) {
    result.isFront = false;
  } else if (!nextToken.is(Keyword::FRONT)) {
    logger::warn("Component.read_place_scope: Keyword.FRONT expected" + at(scanner));
  }
  nextToken = scanner.nextToken();
  if (!tokenToDoubleOrInteger(nextToken, result.rotation)) {
    logger::warn("Component.read_place_scope: number expected" + at(scanner));
    return std::nullopt;
  }
  nextToken = scanner.nextToken();
  while (nextToken.is(Keyword::OPEN_BRACKET)) {
    nextToken = scanner.nextToken();
    std::map<std::string, ComponentPlacement::ItemClearanceInfo>* infos = nullptr;
    if (nextToken.is(Keyword::LOCK_TYPE)) {
      result.positionFixed = readLockType(scanner);
    } else if (nextToken.is(Keyword::PIN)) {
      infos = &result.pinInfos;
    } else if (nextToken.is(Keyword::KEEPOUT)) {
      infos = &result.keepoutInfos;
    } else if (nextToken.is(Keyword::VIA_KEEPOUT)) {
      infos = &result.viaKeepoutInfos;
    } else if (nextToken.is(Keyword::PLACE_KEEPOUT)) {
      infos = &result.placeKeepoutInfos;
    } else if (nextToken.is(Keyword::PN) || (nextToken.isString() && javaEqualsIgnoreCase("PN", nextToken.string()))) {
      result.partNumber = DsnFile::readStringScope(scanner);
    } else {
      ScopeKeyword::skipScope(scanner);
    }
    if (infos != nullptr) {
      std::optional<ComponentPlacement::ItemClearanceInfo> info = readItemClearanceInfo(scanner);
      if (!info) {
        return std::nullopt;
      }
      (*infos).insert_or_assign(info->name, *info);
    }
    nextToken = scanner.nextToken();
  }
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Component.read_place_scope: ) expected" + at(scanner));
    return std::nullopt;
  }
  return result;
}

}  // namespace

std::optional<ComponentPlacement> Component::readComponentScope(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Component.read_scope: component name expected" + at(scanner));
    return std::nullopt;
  }
  ComponentPlacement componentPlacement(nextToken.string());
  Token prevToken = nextToken;
  nextToken = scanner.nextToken();
  while (!nextToken.is(CLOSED_BRACKET) && !nextToken.isNull()) {
    if (prevToken.is(OPEN_BRACKET) && nextToken.is(PLACE)) {
      std::optional<ComponentPlacement::ComponentLocation> nextLocation = readPlaceScope(scanner);
      if (!nextLocation) {
        return std::nullopt;
      }
      componentPlacement.locations.push_back(std::move(*nextLocation));
    }
    prevToken = nextToken;
    nextToken = scanner.nextToken();
  }
  return componentPlacement;
}

bool Component::readScope(ReadScopeParameter& scopeParameter) const {
  std::optional<ComponentPlacement> componentPlacement = readComponentScope(scopeParameter.scanner);
  if (!componentPlacement) {
    return false;
  }
  scopeParameter.placementList.push_back(std::move(*componentPlacement));
  return true;
}

}  // namespace freerouting::io::specctra::parser
