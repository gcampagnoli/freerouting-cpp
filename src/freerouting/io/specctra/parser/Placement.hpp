#pragma once
// Port of app.freerouting.io.specctra.parser.Placement
// Deferred with the DSN writer: writeScope. readScope is the generic ScopeKeyword one.
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"

namespace freerouting::io::specctra::parser {

class Placement : public ScopeKeyword {
 public:
  static const Placement& instance() {
    static const Placement keyword;
    return keyword;
  }


 private:
  Placement() : ScopeKeyword("placement") {}
};

}  // namespace freerouting::io::specctra::parser
