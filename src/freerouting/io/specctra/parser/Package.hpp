#pragma once
// Port of app.freerouting.io.specctra.parser.Package (reading part; writeScope / writePlacementScope
// are ported with the DSN writer).

#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

#include <array>
#include <list>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::io::specctra::parser {

class LayerStructure;

/// Class for reading and writing package scopes from dsn-files.
class Package {
 public:
  struct PinInfo {
    std::string padstackName;
    std::string pinName;
    std::array<double, 2> relCoor;
    double rotation;
  };

  std::string name;
  std::vector<PinInfo> pinInfoArr;
  std::list<ShapePtr> outline;
  std::list<Shape::ReadAreaScopeResult> keepouts;
  std::list<Shape::ReadAreaScopeResult> viaKeepouts;
  std::list<Shape::ReadAreaScopeResult> placeKeepouts;
  bool isFront;

  /// Reads an image scope; std::nullopt on error (Java null).
  static std::optional<Package> readScope(IJFlexScanner& scanner, const LayerStructure* layerStructure);

 private:
  static std::optional<PinInfo> readPinInfo(IJFlexScanner& scanner);
  static double readRotation(IJFlexScanner& scanner);
  static bool readPlacementSide(IJFlexScanner& scanner);
};

}  // namespace freerouting::io::specctra::parser
