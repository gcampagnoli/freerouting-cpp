#pragma once
// Port of app.freerouting.io.specctra.parser.Parser

#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"

namespace freerouting::io::specctra::parser {

class Parser : public ScopeKeyword {
 public:
  static const Parser& instance() {
    static const Parser keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

  static void writeScope(datastructures::IndentFileWriter& file,
                         const board::state::Communication::SpecctraParserInfo& parserInfo,
                         const datastructures::IdentifierType& identifierType, bool reduced);

 private:
  Parser() : ScopeKeyword("parser") {}
};

}  // namespace freerouting::io::specctra::parser
