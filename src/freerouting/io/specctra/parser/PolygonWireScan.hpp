#pragma once
// Port of app.freerouting.io.specctra.parser.PolygonWireScan

#include <string>
#include <utility>
#include <vector>

namespace freerouting::io::specctra::parser {

/// Pre-scan of a DSN text for wiring polygons: which nets have copper polygons on which layer.
class PolygonWireScan {
 public:
  PolygonWireScan() = delete;

  /// Java LinkedHashMap<layer, LinkedHashSet<net>> in first-seen order; empty on any scan error.
  static std::vector<std::pair<std::string, std::vector<std::string>>> netsByLayer(const std::string& dsnText);
};

}  // namespace freerouting::io::specctra::parser
