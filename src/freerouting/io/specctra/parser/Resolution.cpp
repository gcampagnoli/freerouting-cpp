#include "freerouting/io/specctra/parser/Resolution.hpp"

#include "freerouting/io/specctra/parser/ReadScopeParameter.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

bool Resolution::readScope(ReadScopeParameter& scopeParameter) const {
  IJFlexScanner& scanner = scopeParameter.scanner;
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("Resolution.read_scope: string expected at '" + scanner.getScopeIdentifier() + "'");
    return false;
  }
  std::optional<board::model::structure::Unit> unit = board::model::structure::unitFromString(nextToken.string());
  if (!unit) {
    logger::warn("Resolution.read_scope: unit mil, inch or mm expected at '" + scanner.getScopeIdentifier() +
                 "'");
    return false;
  }
  scopeParameter.unit = *unit;
  nextToken = scanner.nextToken();
  if (!nextToken.isInteger()) {
    logger::warn("Resolution.read_scope: integer expected at '" + scanner.getScopeIdentifier() + "'");
    return false;
  }
  scopeParameter.resolution = nextToken.integer();
  nextToken = scanner.nextToken();
  if (!nextToken.is(CLOSED_BRACKET)) {
    logger::warn("Resolution.read_scope: closing bracket expected at '" + scanner.getScopeIdentifier() + "'");
    return false;
  }
  return true;
}

void Resolution::writeScope(datastructures::IndentFileWriter& file,
                            const board::state::Communication& boardCommunication) {
  file.newLine();
  file.write("(resolution ");
  file.write(board::model::structure::toString(boardCommunication.unit));
  file.write(" ");
  file.write(std::to_string(boardCommunication.resolution));
  file.write(")");
}

}  // namespace freerouting::io::specctra::parser
