#include "freerouting/io/specctra/DsnReader.hpp"

#include "freerouting/board/actions/ItemIdGenerator.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/PolygonWireScan.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <filesystem>
#include <iterator>
#include <sstream>

namespace freerouting::io::specctra {

using logger = freerouting::logger::FRLogger;
using namespace parser;

namespace {

bool isBlank(const std::string& s) {
  for (unsigned char c : s) {
    if (c > ' ') return false;
  }
  return true;
}

const char* const HEADER_ERROR = "Not a Specctra DSN file: expected '(pcb <name>' header";

BoardReadResult readBoardFromText(const std::string& dsnText, std::unique_ptr<board::state::BoardObservers> observers,
                                  std::unique_ptr<datastructures::IdGenerator> idGenerator,
                                  const std::optional<std::string>& designName, const DsnReadOptions& options) {
  SpecctraDsnStreamReader scanner = SpecctraDsnStreamReader::fromString(dsnText);
  std::optional<std::string> pcbTokenName;
  for (int i = 0; i < 3; i++) {
    Token token = scanner.nextToken();
    bool ok = true;
    if (i == 0) {
      ok = token.is(Keyword::OPEN_BRACKET);
    } else if (i == 1) {
      ok = token.is(Keyword::PCB_SCOPE);
      scanner.yybegin(SpecctraDsnStreamReader::NAME);
    } else if (token.isString()) {
      pcbTokenName = token.string();
    }
    if (!ok) {
      return BoardReadResult::parseError("(pcb", HEADER_ERROR);
    }
  }
  std::string effectiveDesignName;
  if (designName && !isBlank(*designName)) {
    effectiveDesignName = std::filesystem::path(*designName).filename().string();
  } else if (pcbTokenName && !isBlank(*pcbTokenName)) {
    effectiveDesignName = *pcbTokenName;
  } else {
    effectiveDesignName = "unknown";
  }
  ReadScopeParameter scopeParameter(scanner, std::move(observers), std::move(idGenerator),
                                    options.canonicalPlacementOrder);
  scopeParameter.polygonWireNetsByLayer = PolygonWireScan::netsByLayer(dsnText);
  bool readOk = Keyword::PCB_SCOPE->readScope(scopeParameter);
  board::facade::BasicBoard* board = scopeParameter.getBoard();
  auto logWarnings = [&]() {
    const std::vector<std::string>& warnings = scopeParameter.getWarnings();
    if (!warnings.empty()) {
      logger::warn("DSN file '" + effectiveDesignName + "' was loaded with " + std::to_string(warnings.size()) +
                   " warning(s).");
    }
  };
  if (readOk) {
    DsnFile::convertPlatedSlotKeepouts(board);
    DsnFile::removePinEnclosingKeepouts(board);
    if (!scopeParameter.autorouteSettings) {
      DsnFile::adjustPlaneAutorouteSettings(board);
    }
    logWarnings();
    return BoardReadResult::success(scopeParameter.boardHandling.releaseBoard(), std::nullopt,
                                    scopeParameter.getWarnings());
  }
  if (!scopeParameter.boardOutlineOk) {
    logWarnings();
    return BoardReadResult::outlineMissing(scopeParameter.boardHandling.releaseBoard(), std::nullopt,
                                           scopeParameter.getWarnings());
  }
  return BoardReadResult::parseError("(pcb", "DSN structure parsing failed");
}

}  // namespace

BoardReadResult DsnReader::readBoard(std::istream& input, std::unique_ptr<board::state::BoardObservers> observers,
                                     std::unique_ptr<datastructures::IdGenerator> idGenerator,
                                     const std::optional<std::string>& designName, const DsnReadOptions& options) {
  std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  if (input.bad()) {
    return BoardReadResult::ioErrorResult("error reading the DSN input stream");
  }
  if (observers == nullptr) {
    observers = std::make_unique<board::state::BoardObserverAdaptor>();
  }
  if (idGenerator == nullptr) {
    idGenerator = std::make_unique<board::actions::ItemIdGenerator>();
  }
  return readBoardFromText(text, std::move(observers), std::move(idGenerator), designName, options);
}

BoardReadResult DsnReader::readBoard(const std::string& dsnText,
                                     std::unique_ptr<board::state::BoardObservers> observers,
                                     std::unique_ptr<datastructures::IdGenerator> idGenerator,
                                     const std::optional<std::string>& designName, const DsnReadOptions& options) {
  if (dsnText.empty()) {
    return BoardReadResult::parseError("(pcb", "dsnBytes must not be null or empty");
  }
  if (observers == nullptr) {
    observers = std::make_unique<board::state::BoardObserverAdaptor>();
  }
  if (idGenerator == nullptr) {
    idGenerator = std::make_unique<board::actions::ItemIdGenerator>();
  }
  return readBoardFromText(dsnText, std::move(observers), std::move(idGenerator), designName, options);
}

BoardReadResult DsnReader::readMetadata(std::istream& input) {
  SpecctraDsnStreamReader scanner(input);
  for (int i = 0; i < 3; i++) {
    Token token = scanner.nextToken();
    bool ok = true;
    if (i == 0) {
      ok = token.is(Keyword::OPEN_BRACKET);
    } else if (i == 1) {
      ok = token.is(Keyword::PCB_SCOPE);
      scanner.yybegin(SpecctraDsnStreamReader::NAME);
    }
    if (!ok) {
      return BoardReadResult::parseError("(pcb", HEADER_ERROR);
    }
  }
  ReadScopeParameter scopeParameter(scanner, std::make_unique<board::state::BoardObserverAdaptor>(),
                                    std::make_unique<board::actions::ItemIdGenerator>());
  scopeParameter.wiringIsRead = false;
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull() || nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::PARSER_SCOPE)) {
        Keyword::PARSER_SCOPE->readScope(scopeParameter);
      } else if (nextToken.is(Keyword::RESOLUTION_SCOPE)) {
        Keyword::RESOLUTION_SCOPE->readScope(scopeParameter);
      } else if (nextToken.is(Keyword::STRUCTURE_SCOPE)) {
        Keyword::STRUCTURE_SCOPE->readScope(scopeParameter);
        break;
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  int layerCount = 0;
  if (scopeParameter.layerStructure != nullptr) {
    layerCount = static_cast<int>(scopeParameter.layerStructure->layers.size());
  } else if (scopeParameter.getBoard() != nullptr) {
    layerCount = scopeParameter.getBoard()->getLayerCount();
  }
  BoardMetadata metadata{scopeParameter.hostCad, scopeParameter.hostVersion, layerCount,
                         scopeParameter.unit,    scopeParameter.resolution,  scopeParameter.snapAngle,
                         scopeParameter.autorouteSettings};
  return BoardReadResult::success(scopeParameter.boardHandling.releaseBoard(), std::move(metadata),
                                  scopeParameter.getWarnings());
}

}  // namespace freerouting::io::specctra
