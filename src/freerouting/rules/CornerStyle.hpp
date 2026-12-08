#pragma once
// Port of app.freerouting.rules.CornerStyle

#include "freerouting/java_string.hpp"

#include <string>

namespace freerouting::rules {

/// Corner style of meanders.
enum class CornerStyle { FILLET, CHAMFER };

/// CornerStyle.parse: FILLET for blank or unknown names.
inline CornerStyle parseCornerStyle(const std::string& name) {
  std::string s = name;
  while (!s.empty() && static_cast<unsigned char>(s.front()) <= ' ') s.erase(s.begin());
  while (!s.empty() && static_cast<unsigned char>(s.back()) <= ' ') s.pop_back();
  s = javaToUpperCase(s);
  if (s == "CHAMFER") return CornerStyle::CHAMFER;
  return CornerStyle::FILLET;
}

inline const char* toString(CornerStyle c) { return c == CornerStyle::FILLET ? "fillet" : "chamfer"; }

}  // namespace freerouting::rules
