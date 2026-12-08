#pragma once
// Port of app.freerouting.board.model.structure.Unit

#include "freerouting/java_string.hpp"

#include <optional>
#include <string>

namespace freerouting::board::model::structure {

enum class Unit { MIL, INCH, MM, UM };

inline double micrometers(Unit u) {
  switch (u) {
    case Unit::MIL: return 25.4;
    case Unit::INCH: return 25'400;
    case Unit::MM: return 1000;
    case Unit::UM: return 1;
  }
  return 1;
}

/// Unit.scale
inline double scale(double value, Unit fromUnit, Unit toUnit) {
  return value * micrometers(fromUnit) / micrometers(toUnit);
}

/// Unit.fromString (case-insensitive); std::nullopt if unknown.
inline std::optional<Unit> unitFromString(const std::string& string) {
  std::string s = javaToUpperCase(string);
  if (s == "MIL") return Unit::MIL;
  if (s == "INCH") return Unit::INCH;
  if (s == "MM") return Unit::MM;
  if (s == "UM") return Unit::UM;
  return std::nullopt;
}

/// Unit.toString (lower case).
inline const char* toString(Unit u) {
  switch (u) {
    case Unit::MIL: return "mil";
    case Unit::INCH: return "inch";
    case Unit::MM: return "mm";
    case Unit::UM: return "um";
  }
  return "";
}

}  // namespace freerouting::board::model::structure
