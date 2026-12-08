#pragma once
// Port of app.freerouting.io.specctra.parser.PlaceControl

#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

namespace freerouting::io::specctra::parser {

class PlaceControl : public ScopeKeyword {
 public:
  static const PlaceControl& instance() {
    static const PlaceControl keyword;
    return keyword;
  }

  bool readScope(ReadScopeParameter& scopeParameter) const override;
  /// Reads the flip_style scope; true for rotate_first.
  static bool readFlipStyleRotateFirst(IJFlexScanner& scanner);

 private:
  PlaceControl() : ScopeKeyword("place_control") {}
};

}  // namespace freerouting::io::specctra::parser
