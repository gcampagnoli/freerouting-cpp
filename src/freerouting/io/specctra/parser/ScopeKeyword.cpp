#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <exception>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

bool ScopeKeyword::skipScope(IJFlexScanner& scanner) {
  int openBracketCount = 1;
  while (openBracketCount > 0) {
    scanner.yybegin(SpecctraDsnStreamReader::NAME);
    Token currentToken;
    try {
      currentToken = scanner.nextToken();
    } catch (const std::exception& e) {
      logger::error("ScopeKeyword.skip_scope: Error while scanning file", &e);
      return false;
    }
    if (currentToken.isNull()) {
      return false;
    }
    if (currentToken.is(Keyword::OPEN_BRACKET)) {
      ++openBracketCount;
    } else if (currentToken.is(Keyword::CLOSED_BRACKET)) {
      --openBracketCount;
    }
  }
  scanner.yybegin(SpecctraDsnStreamReader::YYINITIAL);
  return true;
}

bool ScopeKeyword::readScope(ReadScopeParameter& scopeParameter) const {
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      return true;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      const auto* nextScope = dynamic_cast<const ScopeKeyword*>(nextToken.keyword());
      if (nextScope != nullptr) {
        if (!nextScope->readScope(scopeParameter)) {
          return false;
        }
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
  }
  return true;
}

}  // namespace freerouting::io::specctra::parser
