#pragma once
// Port of app.freerouting.io.specctra.parser.Wiring

#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

namespace freerouting::io::specctra::parser {

class Wiring : public ScopeKeyword {
 public:
  static const Wiring& instance() {
    static const Wiring keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

  /// Reads the rest of a (type ...) scope.
  static board::model::structure::FixedState calcFixed(IJFlexScanner& scanner);

 private:
  Wiring() : ScopeKeyword("wiring") {}
};

}  // namespace freerouting::io::specctra::parser
