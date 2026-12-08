#pragma once
// Port of app.freerouting.io.specctra.parser.Plane
// Deferred with the DSN writer: writeScope.
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

namespace freerouting::io::specctra::parser {

class Plane : public ScopeKeyword {
 public:
  static const Plane& instance() {
    static const Plane keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

 private:
  Plane() : ScopeKeyword("plane") {}
};

}  // namespace freerouting::io::specctra::parser
