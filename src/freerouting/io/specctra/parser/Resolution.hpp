#pragma once
// Port of app.freerouting.io.specctra.parser.Resolution

#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"

namespace freerouting::io::specctra::parser {

class Resolution : public ScopeKeyword {
 public:
  static const Resolution& instance() {
    static const Resolution keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

  static void writeScope(datastructures::IndentFileWriter& file, const board::state::Communication& boardCommunication);

 private:
  Resolution() : ScopeKeyword("resolution") {}
};

}  // namespace freerouting::io::specctra::parser
