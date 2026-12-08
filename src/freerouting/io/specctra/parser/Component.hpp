#pragma once
// Port of app.freerouting.io.specctra.parser.Component
// Deferred with the DSN writer: writeScope.
#include "freerouting/io/specctra/parser/ComponentPlacement.hpp"
#include <optional>
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

namespace freerouting::io::specctra::parser {

class Component : public ScopeKeyword {
 public:
  static const Component& instance() {
    static const Component keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;
  /// Reads a component scope; nullopt on error (Java null).
  static std::optional<ComponentPlacement> readComponentScope(IJFlexScanner& scanner);

 private:
  Component() : ScopeKeyword("component") {}
};

}  // namespace freerouting::io::specctra::parser
