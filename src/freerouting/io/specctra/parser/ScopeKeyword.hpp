#pragma once
// Port of app.freerouting.io.specctra.parser.ScopeKeyword

#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

namespace freerouting::io::specctra::parser {

class ReadScopeParameter;

class ScopeKeyword : public Keyword {
 public:
  explicit ScopeKeyword(std::string name) : Keyword(std::move(name)) {}

  /// Skips the current scope while reading a DSN file. Returns false if no legal end of scope was
  /// found.
  static bool skipScope(IJFlexScanner& scanner);

  /// Reads the next scope of this keyword from the DSN file.
  virtual bool readScope(ReadScopeParameter& scopeParameter) const;
};

}  // namespace freerouting::io::specctra::parser
