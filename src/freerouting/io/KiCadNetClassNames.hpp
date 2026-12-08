#pragma once
// Port of app.freerouting.io.KiCadNetClassNames

#include "freerouting/java_string.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <string>

namespace freerouting::io {

/// KiCad names for the default net class ("Default" in KiCad, "kicad_default" in DSN exports).
class KiCadNetClassNames {
 public:
  static constexpr const char* KICAD_DSN_DEFAULT = "kicad_default";

  KiCadNetClassNames() = delete;

  static bool isKiCadDefaultNetClassName(const std::string& name) {
    if (name.empty()) {
      return false;
    }
    return javaEqualsIgnoreCase("default", name) || javaEqualsIgnoreCase(KICAD_DSN_DEFAULT, name);
  }

  /// The board net class with name; the default net class for KiCad default names. nullptr if none.
  static rules::NetClass* resolveNetClass(rules::BoardRules& rules, const std::string& name) {
    if (isKiCadDefaultNetClassName(name)) {
      return rules.getDefaultNetClass();
    }
    return rules.netClasses.get(name);
  }
};

}  // namespace freerouting::io
