#include "freerouting/io/specctra/parser/PartLibrary.hpp"

#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

namespace {
std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }
}  // namespace

bool PartLibrary::readScope(ReadScopeParameter& scopeParameter) const {
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("PartLibrary.read_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(LOGICAL_PART_MAPPING)) {
        std::optional<LogicalPartMapping> nextMapping = readLogicalPartMapping(scopeParameter.scanner);
        if (!nextMapping) {
          return false;
        }
        scopeParameter.logicalPartMappings.push_back(std::move(*nextMapping));
      } else if (nextToken.is(LOGICAL_PART) || (nextToken.isString() && nextToken.string() == "logicalPart")) {
        std::optional<LogicalPart> nextPart = readLogicalPart(scopeParameter.scanner);
        if (!nextPart) {
          return false;
        }
        scopeParameter.logicalParts.push_back(std::move(*nextPart));
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
  }
  return true;
}

std::optional<PartLibrary::LogicalPartMapping> PartLibrary::readLogicalPartMapping(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("PartLibrary.read_logical_part_mapping: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string name = nextToken.string();
  nextToken = scanner.nextToken();
  if (!nextToken.is(OPEN_BRACKET)) {
    logger::warn("PartLibrary.read_logical_part_mapping: open bracket expected" + at(scanner));
    return std::nullopt;
  }
  nextToken = scanner.nextToken();
  if (!nextToken.is(COMPONENT_SCOPE)) {
    logger::warn("PartLibrary.read_logical_part_mapping: Keyword.COMPONENT_SCOPE expected" + at(scanner));
    return std::nullopt;
  }
  std::set<std::string> result;
  for (;;) {
    scanner.yybegin(SpecctraDsnStreamReader::NAME);
    nextToken = scanner.nextToken();
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (!nextToken.isString()) {
      logger::warn("PartLibrary.read_logical_part_mapping: string expected" + at(scanner));
      return std::nullopt;
    }
    result.insert(nextToken.string());
  }
  nextToken = scanner.nextToken();
  if (!nextToken.is(CLOSED_BRACKET)) {
    logger::warn("PartLibrary.read_logical_part_mapping: closing bracket expected" + at(scanner));
    return std::nullopt;
  }
  return LogicalPartMapping{name, std::move(result)};
}

std::optional<PartLibrary::LogicalPart> PartLibrary::readLogicalPart(IJFlexScanner& scanner) {
  std::list<PartPin> partPins;
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("PartLibrary.read_logical_part: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string partName = nextToken.string();
  scanner.setScopeIdentifier(partName);
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("PartLibrary.read_logical_part: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(PIN)) {
        std::optional<PartPin> currentPartPin = readPartPin(scanner);
        if (!currentPartPin) {
          return std::nullopt;
        }
        partPins.push_back(std::move(*currentPartPin));
      } else {
        skipScope(scanner);
      }
    }
  }
  return LogicalPart{partName, std::move(partPins)};
}

std::optional<PartLibrary::PartPin> PartLibrary::readPartPin(IJFlexScanner& scanner) {
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("PartLibrary.read_part_pin: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string pinName = nextToken.string();
  scanner.setScopeIdentifier(pinName);
  nextToken = scanner.nextToken();
  if (!nextToken.isInteger()) {
    logger::warn("PartLibrary.read_part_pin: integer expected" + at(scanner));
    return std::nullopt;
  }
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("PartLibrary.read_part_pin: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string gateName = nextToken.string();
  scanner.setScopeIdentifier(gateName);
  nextToken = scanner.nextToken();
  if (!nextToken.isInteger()) {
    logger::warn("PartLibrary.read_part_pin: integer expected" + at(scanner));
    return std::nullopt;
  }
  const int gateSwapCode = nextToken.integer();
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("PartLibrary.read_part_pin: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string gatePinName = nextToken.string();
  scanner.setScopeIdentifier(gatePinName);
  nextToken = scanner.nextToken();
  if (!nextToken.isInteger()) {
    logger::warn("PartLibrary.read_part_pin: integer expected" + at(scanner));
    return std::nullopt;
  }
  int gatePinSwapCode = nextToken.integer();
  do {
    nextToken = scanner.nextToken();
  } while (!nextToken.is(CLOSED_BRACKET) && !nextToken.isNull());
  return PartPin{pinName, gateName, gateSwapCode, gatePinName, gatePinSwapCode};
}

}  // namespace freerouting::io::specctra::parser
