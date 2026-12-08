#include "freerouting/io/specctra/parser/Parser.hpp"

#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;
using WriteResolution = board::state::Communication::SpecctraParserInfo::WriteResolution;

namespace {

std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

std::optional<WriteResolution> readWriteSolution(ReadScopeParameter& scopeParameter) {
  IJFlexScanner& scanner = scopeParameter.scanner;
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Parser.read_write_solution: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string resolutionString = nextToken.string();
  nextToken = scanner.nextToken();
  if (!nextToken.isInteger()) {
    logger::warn("Parser.read_write_solution: integer expected expected" + at(scanner));
    return std::nullopt;
  }
  int resolutionValue = nextToken.integer();
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Parser.read_write_solution: closing_bracket expected" + at(scanner));
    return std::nullopt;
  }
  return WriteResolution{resolutionString, resolutionValue};
}

std::optional<std::array<std::string, 2>> readConstant(ReadScopeParameter& scopeParameter) {
  IJFlexScanner& scanner = scopeParameter.scanner;
  std::array<std::string, 2> result;
  for (int i = 0; i < 2; i++) {
    scanner.yybegin(SpecctraDsnStreamReader::NAME);
    Token nextToken = scanner.nextToken();
    if (!nextToken.isString()) {
      logger::warn("Parser.read_constant: string expected" + at(scanner));
      return std::nullopt;
    }
    result[i] = nextToken.string();
  }
  Token nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Parser.read_constant: closing_bracket expected" + at(scanner));
    return std::nullopt;
  }
  return result;
}

std::optional<std::string> readQuoteChar(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Parser.read_quote_char: string expected" + at(scanner));
    return std::nullopt;
  }
  std::string result = nextToken.string();
  nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Parser.read_quote_char: closing bracket expected" + at(scanner));
    return std::nullopt;
  }
  return result;
}

}  // namespace

bool Parser::readScope(ReadScopeParameter& scopeParameter) const {
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scopeParameter.scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Parser.read_scope: unexpected end of file" + at(scopeParameter.scanner));
      return false;
    }
    if (nextToken.is(CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(OPEN_BRACKET)) {
      if (nextToken.is(STRING_QUOTE)) {
        std::optional<std::string> quoteChar = readQuoteChar(scopeParameter.scanner);
        if (!quoteChar) {
          return false;
        }
        scopeParameter.stringQuote = *quoteChar;
      } else if (nextToken.is(HOST_CAD)) {
        scopeParameter.hostCad = DsnFile::readStringScope(scopeParameter.scanner);
      } else if (nextToken.is(HOST_VERSION)) {
        scopeParameter.hostVersion = DsnFile::readStringScope(scopeParameter.scanner);
      } else if (nextToken.is(CONSTANT)) {
        std::optional<std::array<std::string, 2>> currentConstant = readConstant(scopeParameter);
        if (currentConstant) {
          scopeParameter.constants.push_back(*currentConstant);
        }
      } else if (nextToken.is(WRITE_RESOLUTION)) {
        scopeParameter.writeResolution = readWriteSolution(scopeParameter);
      } else if (nextToken.is(GENERATED_BY_FREEROUTING)) {
        scopeParameter.dsnFileGeneratedByHost = false;
        skipScope(scopeParameter.scanner);
      } else {
        skipScope(scopeParameter.scanner);
      }
    }
  }
  return true;
}

void Parser::writeScope(datastructures::IndentFileWriter& file,
                        const board::state::Communication::SpecctraParserInfo& parserInfo,
                        const datastructures::IdentifierType& identifierType, bool reduced) {
  file.startScope();
  file.write("parser");
  if (!reduced) {
    file.newLine();
    file.write("(string_quote ");
    file.write(parserInfo.stringQuote);
    file.write(")");
    file.newLine();
    file.write("(space_in_quoted_tokens on)");
  }
  if (parserInfo.hostCad) {
    file.newLine();
    file.write("(host_cad ");
    identifierType.write(*parserInfo.hostCad, file.stream());
    file.write(")");
  }
  if (parserInfo.hostVersion) {
    file.newLine();
    file.write("(host_version ");
    identifierType.write(*parserInfo.hostVersion, file.stream());
    file.write(")");
  }
  for (const auto& currentConstant : parserInfo.constants) {
    file.newLine();
    file.write("(constant ");
    for (const std::string& part : currentConstant) {
      identifierType.write(part, file.stream());
      file.write(" ");
    }
    file.write(")");
  }
  if (parserInfo.writeResolution) {
    file.newLine();
    file.write("(write_resolution ");
    // Java substring(0, 1): throws on an empty name.
    file.write(parserInfo.writeResolution->charName.substr(0, 1));
    file.write(" ");
    file.write(std::to_string(parserInfo.writeResolution->positiveInt));
    file.write(")");
  }
  if (!reduced) {
    file.newLine();
    file.write("(generated_by_freerouting)");
  }
  file.endScope();
}

}  // namespace freerouting::io::specctra::parser
