#pragma once
// Port of app.freerouting.io.specctra.parser.Structure: the structure scope of a DSN file (layers,
// boundary, rules, keepouts, planes); creates the board.
// Deferred with the DSN writer: writeScope and its helpers (conduction areas, keepouts,
// boundaries, layers, default rules, via padstacks, control scope, snap angle).

#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/io/specctra/parser/Rule.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

#include <list>
#include <optional>
#include <string>

namespace freerouting::rules {
class BoardRules;
}

namespace freerouting::io::specctra::parser {

class Structure : public ScopeKeyword {
 public:
  static const Structure& instance() {
    static const Structure keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

  /// The via padstack names (spare vias last); nullopt where Java returns null.
  static std::optional<std::list<std::string>> readViaPadstacks(IJFlexScanner& scanner);
  /// nullopt where Java returns null.
  static std::optional<board::model::structure::AngleRestriction> readSnapAngle(IJFlexScanner& scanner);
  /// Applies a clearance rule; true if it was a smd_to_turn_gap rule. layerIndex < 0: all layers.
  static bool setClearanceRule(const Rule::ClearanceRule& rule, int layerIndex,
                               const CoordinateTransform& coordinateTransform, rules::BoardRules& boardRules,
                               const std::string& stringQuote);
  static bool containsWireClearancePair(const std::list<std::string>& clearancePairs);

 private:
  Structure() : ScopeKeyword("structure") {}
};

}  // namespace freerouting::io::specctra::parser
