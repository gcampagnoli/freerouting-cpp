#pragma once
// Port of app.freerouting.io.specctra.parser.ComponentPlacement

#include <array>
#include <list>
#include <map>
#include <optional>
#include <string>

namespace freerouting::io::specctra::parser {

class ComponentPlacement {
 public:
  struct ItemClearanceInfo {
    std::string name;
    std::string clearanceClass;
  };

  struct ComponentLocation {
    std::string name;
    /// nullopt where Java has a null coordinate array.
    std::optional<std::array<double, 2>> coor;
    bool isFront;
    double rotation;
    bool positionFixed;
    /// Java TreeMap<String, ...> keyed by name (String.compareTo ordering == byte ordering for
    /// UTF-8 within the BMP; see javaCompareTo for the exact rule).
    std::map<std::string, ItemClearanceInfo> pinInfos;
    std::map<std::string, ItemClearanceInfo> keepoutInfos;
    std::map<std::string, ItemClearanceInfo> viaKeepoutInfos;
    std::map<std::string, ItemClearanceInfo> placeKeepoutInfos;
    std::optional<std::string> partNumber;
  };

  const std::string libName;
  std::list<ComponentLocation> locations;

  explicit ComponentPlacement(std::string libName) : libName(std::move(libName)) {}
};

}  // namespace freerouting::io::specctra::parser
