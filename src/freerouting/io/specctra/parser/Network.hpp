#pragma once
// Port of app.freerouting.io.specctra.parser.Network

#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/NetClass.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <list>
#include <optional>
#include <string>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::io::specctra::parser {

class Network : public ScopeKeyword {
 public:
  static const Network& instance() {
    static const Network keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

  /// nullptr where Java returns null.
  static rules::ViaInfoPtr readViaInfo(IJFlexScanner& scanner, board::facade::BasicBoard& board);
  /// nullopt where Java returns null.
  static std::optional<std::list<std::string>> readViaRule(IJFlexScanner& scanner);
  /// Adds a via rule (first name = rule name, rest = via infos); false if a via info is missing.
  static bool addViaRule(const std::list<std::string>& nameList, board::facade::BasicBoard& board);
  static void insertNetClass(const NetClass& netClass, const LayerStructure& layerStructure,
                             board::facade::BasicBoard& board, const CoordinateTransform& coordinateTransform,
                             bool viaAtSmdAllowed);

 private:
  Network() : ScopeKeyword("network") {}
};

}  // namespace freerouting::io::specctra::parser
