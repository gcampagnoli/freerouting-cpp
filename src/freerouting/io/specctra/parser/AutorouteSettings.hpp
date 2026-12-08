#pragma once
// Port of app.freerouting.io.specctra.parser.AutorouteSettings: reads and writes the
// autoroute_settings scope.

#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <optional>

namespace freerouting::board::model::structure {
class LayerStructure;
}
namespace freerouting::datastructures {
class IdentifierType;
class IndentFileWriter;
}  // namespace freerouting::datastructures

namespace freerouting::io::specctra::parser {

class LayerStructure;

class AutorouteSettings {
 public:
  /// nullopt where Java returns null.
  static std::optional<settings::RouterSettings> readScope(IJFlexScanner& scanner,
                                                           const LayerStructure& layerStructure);
  static bool readLayerRule(IJFlexScanner& scanner, const LayerStructure& layerStructure,
                            settings::RouterSettings& settings);
  static void writeScope(datastructures::IndentFileWriter& file, const settings::RouterSettings& settings,
                         const board::model::structure::LayerStructure& layerStructure,
                         const datastructures::IdentifierType& identifierType);

  AutorouteSettings() = delete;
};

}  // namespace freerouting::io::specctra::parser
