#pragma once
// Port of app.freerouting.io.specctra.parser.Library

#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

#include <optional>

namespace freerouting::core::library {
class Padstacks;
}

namespace freerouting::io::specctra::parser {

class Library : public ScopeKeyword {
 public:
  static const Library& instance() {
    static const Library keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;

  /// Reads a padstack scope and adds the padstack to boardPadstacks. kicadDsnUnit is set for KiCad
  /// files to correct legacy round-rect pads.
  static bool readPadstackScope(IJFlexScanner& scanner, const LayerStructure& layerStructure,
                                const CoordinateTransform* coordinateTransform,
                                core::library::Padstacks& boardPadstacks,
                                std::optional<board::model::structure::Unit> kicadDsnUnit = std::nullopt);

 private:
  Library() : ScopeKeyword("library") {}
};

}  // namespace freerouting::io::specctra::parser
