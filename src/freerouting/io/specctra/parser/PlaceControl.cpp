#include "freerouting/io/specctra/parser/PlaceControl.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

bool PlaceControl::readFlipStyleRotateFirst(IJFlexScanner& scanner) {
  bool result = false;
  Token nextToken = scanner.nextToken();
  if (nextToken.is(ROTATE_FIRST)) {
    result = true;
  }
  nextToken = scanner.nextToken();
  if (!nextToken.is(CLOSED_BRACKET)) {
    logger::warn("Structure.read_flip_style: closing bracket expected at '" + scanner.getScopeIdentifier() + "'");
    return false;
  }
  return result;
}

bool PlaceControl::readScope(ReadScopeParameter& scopeParameter) const {
  bool flipStyleRotateFirst = false;
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("PlaceControl.read_scope: unexpected end of file at '" +
                   scopeParameter.scanner.getScopeIdentifier() + "'");
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(OPEN_BRACKET) && nextToken.is(FLIP_STYLE)) {
      flipStyleRotateFirst = readFlipStyleRotateFirst(scopeParameter.scanner);
    }
  }
  if (flipStyleRotateFirst) {
    // Java dereferences the board without a null check.
    scopeParameter.boardHandling.getRoutingBoard()->components.setFlipStyleRotateFirst(true);
  }
  return true;
}

}  // namespace freerouting::io::specctra::parser
