#pragma once
// Port of DesignRulesChecker.generateReport / getAllUnconnectedItems and the KiCadDrcReport model
// of the Java version (KiCad DRC JSON, https://schemas.kicad.org/drc.v1.json): clearance
// violations, unconnected nets and dangling traces / vias. Not ported: the zone island check
// (getZoneIslandViolations, it needs the plane fracturing that is not ported either).

#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::drc {

struct DrcReportItem {
  std::string description;
  double x = 0;
  double y = 0;
  std::string uuid;  // the item id, as in Java
};

struct DrcReportViolation {
  std::string type;
  std::string description;
  std::string severity;  // "error" or "warning"
  std::vector<DrcReportItem> items;
};

struct DrcReport {
  std::string coordinateUnits;
  std::string source;
  std::string date;  // ISO 8601 with offset
  std::string freeroutingVersion;
  std::vector<DrcReportViolation> violations;
  std::vector<DrcReportViolation> unconnectedItems;
};

/// Java UnconnectedItems.
struct UnconnectedItems {
  board::model::items::Item* firstItem = nullptr;
  board::model::items::Item* secondItem = nullptr;
  std::vector<board::model::items::Item*> allItems;
  std::string type = "unconnectedItems";
};

/// Java DesignRulesChecker.getAllUnconnectedItems. Nets in number order (Java: hash order).
std::vector<UnconnectedItems> getAllUnconnectedItems(board::facade::BasicBoard& board);

/// Java DesignRulesChecker.generateReport. coordinateUnit: mm, mil, inch or um (else the board unit).
DrcReport generateDrcReport(board::facade::BasicBoard& board, const std::string& sourceFile,
                            const std::string& coordinateUnit, const std::string& version);

}  // namespace freerouting::drc
