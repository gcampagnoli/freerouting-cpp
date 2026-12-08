#pragma once
// Port of app.freerouting.io.specctra.parser.PartLibrary
// Deferred with the DSN writer: writeScope.

#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

#include <list>
#include <optional>
#include <set>
#include <string>

namespace freerouting::io::specctra::parser {

class PartLibrary : public ScopeKeyword {
 public:
  struct LogicalPartMapping {
    std::string name;
    /// Java SortedSet<String> (String.compareTo order).
    std::set<std::string> components;
  };

  struct PartPin {
    std::string pinName;
    std::string gateName;
    int gateSwapCode;
    std::string gatePinName;
    int gatePinSwapCode;
  };

  struct LogicalPart {
    std::string name;
    std::list<PartPin> partPins;
  };

  static const PartLibrary& instance() {
    static const PartLibrary keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

 private:
  PartLibrary() : ScopeKeyword("part_library") {}
  static std::optional<LogicalPartMapping> readLogicalPartMapping(IJFlexScanner& scanner);
  static std::optional<LogicalPart> readLogicalPart(IJFlexScanner& scanner);
  static std::optional<PartPin> readPartPin(IJFlexScanner& scanner);
};

}  // namespace freerouting::io::specctra::parser
