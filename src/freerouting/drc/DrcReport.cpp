#include "freerouting/drc/DrcReport.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <map>
#include <set>
#include <typeinfo>

namespace freerouting::drc {

namespace {

using board::model::items::ConductionArea;
using board::model::items::Item;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using board::model::structure::Unit;

struct ById {
  bool operator()(const Item* a, const Item* b) const { return a->getId() < b->getId(); }
};
using IdSet = std::set<Item*, ById>;

std::string isoNow() {
  std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local{};
#ifdef _WIN32
  localtime_s(&local, &now);
#else
  localtime_r(&now, &local);
#endif
  char buffer[40];
  std::strftime(buffer, sizeof buffer, "%Y-%m-%dT%H:%M:%S%z", &local);
  std::string text = buffer;  // +hhmm -> +hh:mm (ISO_OFFSET_DATE_TIME)
  if (text.size() >= 5) text.insert(text.size() - 2, ":");
  return text;
}

class Reporter {
 public:
  Reporter(board::facade::BasicBoard& board, std::string unit) : board_(board), unit_(std::move(unit)) {}

  /// Java convertCoordinate: board units to DSN units, then to the target unit.
  double convert(double boardCoordinate) const {
    const board::state::Communication& c = *board_.communication;
    double dsn = c.coordinateTransform ? c.coordinateTransform->boardToDsn(boardCoordinate)
                                       : boardCoordinate / static_cast<double>(c.resolution);
    Unit target = c.unit;
    if (unit_ == "mm") target = Unit::MM;
    else if (unit_ == "mil") target = Unit::MIL;
    else if (unit_ == "inch") target = Unit::INCH;
    else if (unit_ == "um") target = Unit::UM;
    return target != c.unit ? board::model::structure::scale(dsn, c.unit, target) : dsn;
  }

  std::string netName(const Item& item) const {
    if (item.netCount() == 0) return "";
    rules::Net* net = board_.rules->nets.get(item.getNetNumber(0));
    return net != nullptr ? net->name : "";
  }

  /// Java getItemDescription.
  std::string describe(const Item& item) const {
    std::string desc;
    if (dynamic_cast<const Trace*>(&item) != nullptr) desc = "Trace";
    else if (dynamic_cast<const Via*>(&item) != nullptr) desc = "Via";
    else if (dynamic_cast<const Pin*>(&item) != nullptr) desc = "Pin";
    else if (dynamic_cast<const ConductionArea*>(&item) != nullptr) desc = "Conduction Area";
    else desc = simpleName(item);
    if (item.netCount() > 0) desc += " [" + netName(item) + "]";
    return desc;
  }

  /// Java getDetailedTraceDescription.
  std::string describeTrace(const Item& item) const {
    std::string desc = "Track";
    if (item.netCount() > 0) desc += " [" + netName(item) + "]";
    if (auto* trace = dynamic_cast<const Trace*>(&item)) {
      desc += " on " + board_.layerStructure->layers[static_cast<size_t>(trace->getLayer())].name;
      desc += ", length " + fixed4(convert(trace->getLength())) + " " + unit_;
    }
    return desc;
  }

  DrcReportItem reportItem(const Item& item, const std::string& description) const {
    geometry::planar::FloatPoint centre = item.boundingBox()->centreOfGravity();
    return {description, convert(centre.x), convert(centre.y), std::to_string(item.getId())};
  }

  static bool isHole(const Item& item) {
    return dynamic_cast<const Via*>(&item) != nullptr || dynamic_cast<const Pin*>(&item) != nullptr;
  }

  DrcReportViolation clearance(const ClearanceViolation& v) const {
    std::string first = describe(*v.firstItem);
    std::string second = describe(*v.secondItem);
    DrcReportViolation out;
    out.items.push_back(reportItem(*v.firstItem, first));
    out.items.push_back(reportItem(*v.secondItem, second));
    out.type = v.holeToHole ? "hole_to_hole"
               : isHole(*v.firstItem) || isHole(*v.secondItem) ? "holeClearance"
                                                               : "clearance";
    std::string what = out.type == "hole_to_hole"    ? "Drilled holes too close together: "
                       : out.type == "holeClearance" ? "Hole clearance violation between "
                                                     : "Clearance violation between ";
    out.description = what + first + " and " + second + " (expected: " + fixed4(convert(v.expectedClearance)) + " " +
                      unit_ + ", actual: " + fixed4(convert(v.actualClearance)) + " " + unit_ + ")";
    out.severity = "error";
    return out;
  }

  DrcReportViolation unconnected(const UnconnectedItems& u) const {
    DrcReportViolation out;
    out.type = u.type;
    out.severity = "warning";
    if (u.type == "track_dangling" || u.type == "via_dangling") {
      std::string desc = u.type == "via_dangling" ? describe(*u.firstItem) : describeTrace(*u.firstItem);
      out.items.push_back(reportItem(*u.firstItem, desc));
      out.description = u.type == "via_dangling" ? "Via is not connected or connected on only one layer"
                                                 : "Track has unconnected end";
      return out;
    }
    for (Item* item : u.allItems) out.items.push_back(reportItem(*item, describe(*item)));
    std::string from = describe(*u.firstItem);
    if (u.secondItem != nullptr) {
      out.description = "Unconnected items: " + from + " and " + describe(*u.secondItem) + " (" +
                        std::to_string(u.allItems.size()) + " total items in net)";
    } else {
      out.description = "Unconnected item: " + from;
    }
    return out;
  }

 private:
  static std::string fixed4(double value) {
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%.4f", value);
    return buffer;
  }

  static std::string simpleName(const Item& item) {
    std::string name = typeid(item).name();
    // Itanium mangled names end with "<length><Name>E"; keep the last identifier.
    size_t end = name.size();
    if (end > 0 && name[end - 1] == 'E') end--;
    size_t start = end;
    while (start > 0 && std::isalpha(static_cast<unsigned char>(name[start - 1]))) start--;
    return start < end ? name.substr(start, end - start) : name;
  }

  board::facade::BasicBoard& board_;
  std::string unit_;
};

/// Java findRepresentativeItem: a pin, else a trace, else the first item.
Item* representative(const IdSet& set) {
  for (Item* item : set) {
    if (dynamic_cast<Pin*>(item) != nullptr) return item;
  }
  for (Item* item : set) {
    if (dynamic_cast<Trace*>(item) != nullptr) return item;
  }
  return set.empty() ? nullptr : *set.begin();
}

}  // namespace

std::vector<UnconnectedItems> getAllUnconnectedItems(board::facade::BasicBoard& board) {
  std::vector<UnconnectedItems> result;
  std::vector<Item*> items = board.getItems();
  std::map<int, std::vector<Item*>> itemsByNet;
  for (Item* item : items) {
    if (item->isConnectableType() && item->netCount() > 0) itemsByNet[item->getNetNumber(0)].push_back(item);
  }
  for (auto& [netNumber, netItems] : itemsByNet) {
    if (netItems.size() <= 1) continue;
    IdSet inNet(netItems.begin(), netItems.end());
    std::vector<IdSet> connectedSets;
    IdSet processed;
    for (Item* item : netItems) {
      if (processed.count(item) != 0) continue;
      IdSet set;
      for (Item* connected : item->getConnectedSet(netNumber)) {
        if (inNet.count(connected) != 0) set.insert(connected);
      }
      if (!set.empty()) {
        processed.insert(set.begin(), set.end());
        connectedSets.push_back(std::move(set));
      }
    }
    if (connectedSets.size() >= 2) {
      Item* first = representative(connectedSets[0]);
      Item* second = representative(connectedSets[1]);
      if (first != nullptr && second != nullptr) {
        UnconnectedItems u;
        u.firstItem = first;
        u.secondItem = second;
        u.allItems.assign(connectedSets[0].begin(), connectedSets[0].end());
        u.allItems.insert(u.allItems.end(), connectedSets[1].begin(), connectedSets[1].end());
        result.push_back(std::move(u));
      }
    }
  }
  for (Item* item : items) {
    auto* trace = dynamic_cast<Trace*>(item);
    if (trace == nullptr) continue;
    if (trace->getStartContacts().empty() || trace->getEndContacts().empty()) {
      bool listed = std::any_of(result.begin(), result.end(), [&](const UnconnectedItems& u) { return u.firstItem == item; });
      if (!listed) result.push_back({item, nullptr, {item}, "track_dangling"});
    }
  }
  for (Item* item : items) {
    auto* via = dynamic_cast<Via*>(item);
    if (via != nullptr && via->isTail()) result.push_back({item, nullptr, {item}, "via_dangling"});
  }
  return result;
}

DrcReport generateDrcReport(board::facade::BasicBoard& board, const std::string& sourceFile,
                            const std::string& coordinateUnit, const std::string& version) {
  DrcReport report;
  report.coordinateUnits = coordinateUnit;
  report.source = sourceFile;
  report.date = isoNow();
  report.freeroutingVersion = version;
  Reporter reporter(board, coordinateUnit);
  DesignRulesChecker checker(board);
  for (const ClearanceViolation& v : checker.getAllClearanceViolations()) {
    report.violations.push_back(reporter.clearance(v));
  }
  for (const UnconnectedItems& u : getAllUnconnectedItems(board)) {
    DrcReportViolation v = reporter.unconnected(u);
    if (u.type == "track_dangling" || u.type == "via_dangling") report.violations.push_back(std::move(v));
    else report.unconnectedItems.push_back(std::move(v));
  }
  return report;
}

}  // namespace freerouting::drc
