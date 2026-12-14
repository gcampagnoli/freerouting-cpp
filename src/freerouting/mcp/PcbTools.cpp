#include "freerouting/mcp/PcbTools.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <set>
#include <stdexcept>
#include <tuple>

namespace freerouting::mcp {

namespace {

// ---- Specctra text scanning ---------------------------------------------------------------------
// The tools change a few tokens of a large file, so they work on the text itself and leave every
// other byte as it was: a node is a span of the text, an atom or a parenthesized list.

struct Node {
  size_t start = 0, end = 0;  // [start, end)
  bool list = false;
};

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

size_t skipSpace(const std::string& t, size_t p) {
  while (p < t.size() && isSpace(t[p])) p++;
  return p;
}

/// End (exclusive) of the list that starts at open (a '('); quoted strings respected.
size_t listEnd(const std::string& t, size_t open) {
  int depth = 0;
  bool quoted = false;
  for (size_t k = open; k < t.size(); k++) {
    char c = t[k];
    if (c == '"') quoted = !quoted;
    if (quoted) continue;
    if (c == '(') depth++;
    if (c == ')' && --depth == 0) return k + 1;
  }
  return t.size();
}

/// The children of the list that starts at open.
std::vector<Node> childrenOf(const std::string& t, size_t open) {
  const size_t end = listEnd(t, open);
  const size_t close = (end > open && t[end - 1] == ')') ? end - 1 : end;
  std::vector<Node> out;
  size_t p = open + 1;
  for (;;) {
    p = skipSpace(t, p);
    if (p >= close) break;
    if (t[p] == '(') {
      size_t e = listEnd(t, p);
      out.push_back({p, e, true});
      p = e;
    } else if (t[p] == '"') {
      size_t e = t.find('"', p + 1);
      e = e == std::string::npos || e >= close ? close : e + 1;
      out.push_back({p, e, false});
      p = e;
    } else {
      size_t e = p;
      while (e < close && !isSpace(t[e]) && t[e] != '(' && t[e] != ')') e++;
      out.push_back({p, e, false});
      p = e;
    }
  }
  return out;
}

std::string textOf(const std::string& t, const Node& n) { return t.substr(n.start, n.end - n.start); }

std::string unquote(std::string s) {
  if (s.size() >= 2 && s.front() == '"' && s.back() == '"') return s.substr(1, s.size() - 2);
  return s;
}

std::string atom(const std::string& t, const Node& n) { return unquote(textOf(t, n)); }

/// The first child atom of a list: its keyword.
std::string headOf(const std::string& t, const std::vector<Node>& kids) {
  return kids.empty() || kids[0].list ? std::string() : textOf(t, kids[0]);
}

double toNumber(const std::string& s) { return std::strtod(s.c_str(), nullptr); }

/// Nanometres per unit of a Specctra unit name.
double unitNm(const std::string& unit) {
  if (unit == "um") return 1e3;
  if (unit == "mm") return 1e6;
  if (unit == "cm") return 1e7;
  if (unit == "mil") return 25400;
  if (unit == "inch") return 25.4e6;
  throw std::runtime_error("unknown unit '" + unit + "'");
}

/// The unit of the first "(unit X)" at or after from (the Specctra default, inch, without one).
std::string firstUnit(const std::string& t, size_t from = 0) {
  size_t k = t.find("(unit ", from);
  if (k == std::string::npos) return "inch";
  size_t p = skipSpace(t, k + 6);
  size_t e = p;
  while (e < t.size() && !isSpace(t[e]) && t[e] != ')') e++;
  return unquote(t.substr(p, e - p));
}

struct Edit {
  size_t start, end;
  std::string text;
};

std::string applyEdits(const std::string& t, std::vector<Edit> edits) {
  std::sort(edits.begin(), edits.end(), [](const Edit& a, const Edit& b) { return a.start < b.start; });
  std::string out;
  out.reserve(t.size());
  size_t pos = 0;
  for (const Edit& e : edits) {
    if (e.start < pos) throw std::runtime_error("internal error: overlapping edits");
    out.append(t, pos, e.start - pos);
    out += e.text;
    pos = e.end;
  }
  out.append(t, pos, std::string::npos);
  return out;
}

std::string fixed(double v, int decimals) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.*f", decimals, v);
  return buffer;
}

bool startsWithAny(const std::string& s, const std::vector<std::string>& prefixes) {
  for (const std::string& p : prefixes) {
    if (!p.empty() && s.compare(0, p.size(), p) == 0) return true;
  }
  return false;
}

bool contains(const std::vector<std::string>& v, const std::string& s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

// ---- release_nets ----------------------------------------------------------------------------

struct Pt {
  double x = 0, y = 0;  // nm, DSN coordinates (y up)
};

struct WiringItem {
  Node node;
  bool isVia = false;
  bool simplePath = true;  // false: contains a polygon or an arc, which are only counted
  std::string net, layer;
  std::vector<Pt> pts;
  std::optional<Node> typeValue;  // the token after "type"
  size_t closePos = 0;            // the ')' that closes the item
};

std::vector<WiringItem> parseWiring(const std::string& t, double nmPerUnit) {
  std::vector<WiringItem> items;
  size_t w = t.find("(wiring");
  while (w != std::string::npos && !(w + 7 < t.size() && (isSpace(t[w + 7]) || t[w + 7] == '('))) {
    w = t.find("(wiring", w + 1);
  }
  if (w == std::string::npos) return items;
  for (const Node& child : childrenOf(t, w)) {
    if (!child.list) continue;
    std::vector<Node> kids = childrenOf(t, child.start);
    std::string head = headOf(t, kids);
    if (head != "wire" && head != "via") continue;
    WiringItem item;
    item.node = child;
    item.isVia = head == "via";
    item.closePos = child.end - 1;
    if (item.isVia) {
      if (kids.size() >= 4 && !kids[2].list && !kids[3].list) {
        item.pts.push_back({toNumber(textOf(t, kids[2])) * nmPerUnit, toNumber(textOf(t, kids[3])) * nmPerUnit});
      } else {
        item.simplePath = false;
      }
    }
    for (size_t i = 1; i < kids.size(); i++) {
      if (!kids[i].list) continue;
      std::vector<Node> sub = childrenOf(t, kids[i].start);
      std::string key = headOf(t, sub);
      if (key == "net" && sub.size() >= 2) {
        item.net = atom(t, sub[1]);
      } else if (key == "type" && sub.size() >= 2) {
        item.typeValue = sub[1];
      } else if (key == "path" && !item.isVia && sub.size() >= 4) {
        item.layer = atom(t, sub[1]);
        for (size_t k = 3; k + 1 < sub.size(); k += 2) {
          item.pts.push_back({toNumber(textOf(t, sub[k])) * nmPerUnit, toNumber(textOf(t, sub[k + 1])) * nmPerUnit});
        }
      } else if (key == "polygon" || key == "qarc" || key == "circle" || key == "rect") {
        item.simplePath = false;
      }
    }
    if (!item.isVia && item.pts.size() < 2) item.simplePath = false;
    items.push_back(std::move(item));
  }
  return items;
}

/// Keys of the geometry of an item, one per segment, or one for a via. Endpoints are rounded to q nm
/// and sorted, so the key does not depend on the direction.
std::vector<std::string> itemKeys(const WiringItem& it, double q) {
  std::vector<std::string> keys;
  auto cell = [&](double v) { return std::llround(v / q); };
  if (it.isVia) {
    keys.push_back("V|" + it.net + "|" + std::to_string(cell(it.pts[0].x)) + "|" + std::to_string(cell(it.pts[0].y)));
    return keys;
  }
  for (size_t k = 0; k + 1 < it.pts.size(); k++) {
    auto a = std::make_pair(cell(it.pts[k].x), cell(it.pts[k].y));
    auto b = std::make_pair(cell(it.pts[k + 1].x), cell(it.pts[k + 1].y));
    if (b < a) std::swap(a, b);
    keys.push_back("T|" + it.net + "|" + it.layer + "|" + std::to_string(a.first) + "|" + std::to_string(a.second) + "|" +
                   std::to_string(b.first) + "|" + std::to_string(b.second));
  }
  return keys;
}

}  // namespace

ReleaseNetsResult releaseNets(const std::string& dsn, const std::optional<std::string>& protectedDsn,
                              const ReleaseNetsOptions& options) {
  if (options.netPrefixes.empty()) throw std::runtime_error("netPrefixes is required (at least one prefix)");
  if (!(options.keyRoundingUm > 0)) throw std::runtime_error("keyRoundingUm must be above 0");
  if (options.releasedType.empty() || options.lockedType.empty()) throw std::runtime_error("empty wire type");
  const double q = options.keyRoundingUm * 1e3;

  const double nmPerUnit = unitNm(firstUnit(dsn));
  std::vector<WiringItem> items = parseWiring(dsn, nmPerUnit);
  if (items.empty()) throw std::runtime_error("the design has no wiring section or it is empty");

  std::set<std::string> protectedKeys;
  size_t protectedItems = 0;
  if (protectedDsn) {
    const double refNm = unitNm(firstUnit(*protectedDsn));
    for (const WiringItem& it : parseWiring(*protectedDsn, refNm)) {
      if (!it.simplePath) continue;
      protectedItems++;
      for (const std::string& k : itemKeys(it, q)) protectedKeys.insert(k);
    }
  }

  std::vector<Edit> edits;
  std::map<std::string, size_t> perNet;
  size_t releasedWires = 0, releasedVias = 0, lockedWires = 0, lockedVias = 0, keptProtected = 0, untouched = 0,
         mixed = 0, notSimple = 0, typeAdded = 0;
  Json releasedItems = Json::array();
  auto setType = [&](const WiringItem& it, const std::string& value) {
    if (it.typeValue) {
      if (dsn.compare(it.typeValue->start, it.typeValue->end - it.typeValue->start, value) != 0) {
        edits.push_back({it.typeValue->start, it.typeValue->end, value});
      }
    } else {
      edits.push_back({it.closePos, it.closePos, "(type " + value + ")"});
      typeAdded++;
    }
  };
  for (const WiringItem& it : items) {
    if (!it.simplePath) {
      notSimple++;
      untouched++;
      continue;
    }
    const bool selected = !it.net.empty() && startsWithAny(it.net, options.netPrefixes) && !contains(options.excludeNets, it.net);
    bool isProtected = false;
    if (protectedDsn) {
      size_t hits = 0;
      std::vector<std::string> keys = itemKeys(it, q);
      for (const std::string& k : keys) hits += protectedKeys.count(k);
      isProtected = hits == keys.size();
      if (hits > 0 && !isProtected) mixed++;
    }
    if (selected && !isProtected) {
      setType(it, options.releasedType);
      (it.isVia ? releasedVias : releasedWires)++;
      perNet[it.net]++;
      Json row = Json::object({{"kind", it.isVia ? "via" : "wire"}, {"net", it.net}});
      if (!it.isVia) row.set("layer", it.layer);
      row.set("x1Mm", it.pts.front().x / 1e6);
      row.set("y1Mm", -it.pts.front().y / 1e6);
      if (!it.isVia) {
        row.set("x2Mm", it.pts.back().x / 1e6);
        row.set("y2Mm", -it.pts.back().y / 1e6);
      }
      releasedItems.push(row);
    } else if (options.lockOthers) {
      setType(it, options.lockedType);
      if (isProtected) keptProtected++;
      (it.isVia ? lockedVias : lockedWires)++;
    } else {
      untouched++;
    }
  }

  // Layer types.
  Json layerChanges = Json::array();
  Json layersNotFound = Json::array();
  std::set<std::string> layersSeen;
  size_t structure = dsn.find("(structure");
  if (structure != std::string::npos) {
    for (const Node& child : childrenOf(dsn, structure)) {
      if (!child.list) continue;
      std::vector<Node> kids = childrenOf(dsn, child.start);
      if (headOf(dsn, kids) != "layer" || kids.size() < 2) continue;
      std::string name = atom(dsn, kids[1]);
      auto wanted = options.layerTypes.find(name);
      if (wanted == options.layerTypes.end()) continue;
      layersSeen.insert(name);
      for (size_t i = 2; i < kids.size(); i++) {
        if (!kids[i].list) continue;
        std::vector<Node> sub = childrenOf(dsn, kids[i].start);
        if (headOf(dsn, sub) != "type" || sub.size() < 2) continue;
        std::string current = atom(dsn, sub[1]);
        if (current != wanted->second) {
          edits.push_back({sub[1].start, sub[1].end, wanted->second});
          layerChanges.push(Json::object({{"layer", name}, {"from", current}, {"to", wanted->second}}));
        }
        break;
      }
    }
  }
  for (const auto& [name, type] : options.layerTypes) {
    if (layersSeen.count(name) == 0) layersNotFound.push(name);
  }

  std::vector<std::pair<std::string, size_t>> ranking(perNet.begin(), perNet.end());
  std::sort(ranking.begin(), ranking.end(), [](const auto& a, const auto& b) { return a.second > b.second || (a.second == b.second && a.first < b.first); });
  Json top = Json::array();
  for (size_t i = 0; i < ranking.size() && static_cast<int>(i) < options.topNets; i++) {
    top.push(Json::object({{"net", ranking[i].first}, {"items", ranking[i].second}}));
  }
  Json warnings = Json::array();
  if (mixed > 0) {
    warnings.push(std::to_string(mixed) + " wire(s) are protected only in part: released like the unprotected ones.");
  }
  if (notSimple > 0) {
    warnings.push(std::to_string(notSimple) + " wiring item(s) are polygons, arcs or have no coordinates: left as they are.");
  }
  if (releasedWires + releasedVias == 0) warnings.push("No wire or via was released: check netPrefixes.");

  ReleaseNetsResult result;
  result.dsn = applyEdits(dsn, std::move(edits));
  result.releasedItems = std::move(releasedItems);
  result.report = Json::object(
      {{"unit", firstUnit(dsn)},
       {"keyRoundingUm", options.keyRoundingUm},
       {"wiringItems", items.size()},
       {"released", Json::object({{"wires", releasedWires}, {"vias", releasedVias}, {"nets", perNet.size()}, {"topNets", top}})},
       {"locked", Json::object({{"wires", lockedWires}, {"vias", lockedVias}, {"protectedKept", keptProtected}})},
       {"untouched", untouched},
       {"protectedReferenceItems", protectedItems},
       {"typesAdded", typeAdded},
       {"layerTypesChanged", layerChanges},
       {"layersNotFound", layersNotFound},
       {"warnings", warnings}});
  return result;
}

// ---- pair_route_ratio ----------------------------------------------------------------------------

Json pairRouteRatio(board::facade::RoutingBoard& board, const std::vector<PairSpec>& pairs, const PairRatioOptions& options) {
  using board::model::items::Item;
  using board::model::items::Pin;
  if (!(options.minDistanceMm > 0)) throw std::runtime_error("minDistanceMm must be above 0");
  if (options.padSeparator.empty()) throw std::runtime_error("padSeparator must not be empty");
  const double unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);

  std::map<int, std::string> componentName;
  for (board::model::structure::Component* c : board.components.getAll()) {
    if (c != nullptr) componentName[c->id] = c->name;
  }
  struct PadPos {
    double x = 0, y = 0;  // KiCad mm, y down
    std::string net;
  };
  std::map<std::string, PadPos> pads;
  for (Item* item : board.getItems()) {
    auto* pin = dynamic_cast<Pin*>(item);
    if (pin == nullptr) continue;
    std::optional<std::string> pinName = pin->name();
    auto owner = componentName.find(pin->getComponentId());
    if (!pinName || owner == componentName.end()) continue;
    geometry::planar::FloatPoint c = pin->getCenter()->toFloat();
    PadPos pos;
    pos.x = c.x / unitsPerMm;
    pos.y = -c.y / unitsPerMm;
    if (pin->netCount() > 0) {
      const rules::Net* net = board.rules->nets.get(pin->getNetNumber(0));
      if (net != nullptr) pos.net = net->name;
    }
    pads[owner->second + options.padSeparator + *pinName] = pos;
  }

  auto tail = [&](const std::string& s) {
    return options.netTailChars > 0 && s.size() > static_cast<size_t>(options.netTailChars) ? s.substr(s.size() - options.netTailChars) : s;
  };
  Json rows = Json::array();
  Json missing = Json::array();
  std::string table;
  if (options.table) {
    char head[256];
    std::snprintf(head, sizeof head, "%-*s  straight P/N   route P/N      ratio P/N     skew\n", options.nameWidth, "pair");
    table += head;
  }
  for (const PairSpec& pair : pairs) {
    std::vector<std::string> lost;
    std::array<const PadPos*, 4> p{};
    const std::array<const std::string*, 4> names{&pair.padsP[0], &pair.padsP[1], &pair.padsN[0], &pair.padsN[1]};
    for (size_t i = 0; i < 4; i++) {
      auto it = pads.find(*names[i]);
      if (it == pads.end()) {
        lost.push_back(*names[i]);
      } else {
        p[i] = &it->second;
      }
    }
    if (!lost.empty()) {
      Json list = Json::array();
      for (const std::string& n : lost) {
        list.push(n);
        missing.push(n);
      }
      rows.push(Json::object({{"name", pair.name}, {"error", "pad not found"}, {"missingPads", list}}));
      continue;
    }
    const double straightP = std::hypot(p[0]->x - p[1]->x, p[0]->y - p[1]->y);
    const double straightN = std::hypot(p[2]->x - p[3]->x, p[2]->y - p[3]->y);
    Json row = Json::object({{"name", pair.name},
                             {"padsP", Json::array({pair.padsP[0], pair.padsP[1]})},
                             {"padsN", Json::array({pair.padsN[0], pair.padsN[1]})},
                             {"netP", p[0]->net},
                             {"netN", p[2]->net},
                             {"straightPMm", straightP},
                             {"straightNMm", straightN},
                             {"straightSkewMm", std::fabs(straightP - straightN)}});
    char line[512];
    int len = std::snprintf(line, sizeof line, "%-*s %5.1f/%-5.1f", options.nameWidth, pair.name.c_str(), straightP, straightN);
    if (pair.lengthP && pair.lengthN) {
      const double ratioP = *pair.lengthP / std::max(straightP, options.minDistanceMm);
      const double ratioN = *pair.lengthN / std::max(straightN, options.minDistanceMm);
      row.set("lengthPMm", *pair.lengthP);
      row.set("lengthNMm", *pair.lengthN);
      row.set("ratioP", ratioP);
      row.set("ratioN", ratioN);
      row.set("skewMm", std::fabs(*pair.lengthP - *pair.lengthN));
      std::snprintf(line + len, sizeof line - len, "   %5.1f/%-5.1f    %.2f / %.2f   %5.1f   (%s | %s)", *pair.lengthP, *pair.lengthN,
                    ratioP, ratioN, std::fabs(*pair.lengthP - *pair.lengthN), tail(p[0]->net).c_str(), tail(p[2]->net).c_str());
    } else {
      std::snprintf(line + len, sizeof line - len, "   (no route length)   (%s | %s)", tail(p[0]->net).c_str(), tail(p[2]->net).c_str());
    }
    if (options.table) table += std::string(line) + "\n";
    rows.push(row);
  }
  Json result = Json::object({{"unit", "mm"},
                              {"coordinates", "KiCad (y down)"},
                              {"minDistanceMm", options.minDistanceMm},
                              {"pairs", rows},
                              {"missingPads", missing}});
  if (options.table) result.set("table", table);
  return result;
}

// ---- repair_ses ----------------------------------------------------------------------------------

namespace {

struct SesVia {
  Node node;
  std::string net;
  Node padstack;
  std::string padstackName;
  double x = 0, y = 0;  // KiCad mm, y down
};

struct SesWire {
  Node node;
  std::string net;
  std::string layerText, widthText;
  std::vector<std::pair<std::string, std::string>> coordText;  // as written
  std::vector<Pt> pts;                                         // KiCad mm, y down
  bool editable = true;
  bool ignored = false;  // a locked wire (ignoredWireTypes)
};

/// "Via [NET] on F.Cu - B.Cu" -> NET: the text between the first '[' and its matching ']'.
std::string netOfDescription(const std::string& d) {
  size_t open = d.find('[');
  if (open == std::string::npos) return "";
  int depth = 0;
  for (size_t k = open; k < d.size(); k++) {
    if (d[k] == '[') depth++;
    if (d[k] == ']' && --depth == 0) return d.substr(open + 1, k - open - 1);
  }
  return "";
}

/// The length at the end of a track description ("..., length 5,3470 mm"), in mm.
std::optional<double> lengthOfDescription(std::string d) {
  while (!d.empty() && isSpace(d.back())) d.pop_back();
  if (d.size() < 2 || d.compare(d.size() - 2, 2, "mm") != 0) return std::nullopt;
  d.resize(d.size() - 2);
  while (!d.empty() && isSpace(d.back())) d.pop_back();
  size_t k = d.size();
  while (k > 0 && (std::isdigit(static_cast<unsigned char>(d[k - 1])) || d[k - 1] == '.' || d[k - 1] == ',')) k--;
  if (k == d.size()) return std::nullopt;
  std::string number = d.substr(k);
  std::replace(number.begin(), number.end(), ',', '.');
  return toNumber(number);
}

double distanceToSegment(double px, double py, const Pt& a, const Pt& b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double l2 = dx * dx + dy * dy;
  double u = l2 == 0 ? 0.0 : ((px - a.x) * dx + (py - a.y) * dy) / l2;
  u = std::max(0.0, std::min(1.0, u));
  return std::hypot(px - (a.x + u * dx), py - (a.y + u * dy));
}

/// The whitespace in front of node on its line (its indentation) and the start of the removal span
/// that takes the line break before it as well.
std::string indentBefore(const std::string& t, size_t pos) {
  size_t s = pos;
  while (s > 0 && (t[s - 1] == ' ' || t[s - 1] == '\t')) s--;
  return t.substr(s, pos - s);
}

size_t removalStart(const std::string& t, size_t pos) {
  size_t s = pos;
  while (s > 0 && (t[s - 1] == ' ' || t[s - 1] == '\t')) s--;
  if (s > 0 && t[s - 1] == '\n') {
    s--;
    if (s > 0 && t[s - 1] == '\r') s--;
  }
  return s;
}

struct ViaName {
  std::string prefix;       // "Via[0-3]_"
  std::string diameterText; // "600"
  double diameter = 0, drill = 0;
  bool ok = false;
};

/// KiCad names its via padstacks "<prefix>_<diameter>:<drill>_um".
ViaName parseViaName(const std::string& name) {
  ViaName v;
  size_t u = name.rfind('_');
  if (u == std::string::npos || name.compare(u + 1, std::string::npos, "um") != 0) return v;
  std::string head = name.substr(0, u);
  size_t colon = head.rfind(':');
  if (colon == std::string::npos) return v;
  size_t us = head.rfind('_', colon);
  if (us == std::string::npos) return v;
  v.prefix = head.substr(0, us + 1);
  v.diameterText = head.substr(us + 1, colon - us - 1);
  v.diameter = toNumber(v.diameterText);
  v.drill = toNumber(head.substr(colon + 1));
  v.ok = v.diameter > 0 && v.drill > 0;
  return v;
}

}  // namespace

RepairSesResult repairSes(const std::string& ses, const Json& drc, const RepairSesOptions& options) {
  if (!(options.matchToleranceMm > 0)) throw std::runtime_error("matchToleranceMm must be above 0");
  if (!(options.drillDeltaMm > 0)) throw std::runtime_error("drillDeltaMm must be above 0");
  if (!drc["violations"].isArray()) throw std::runtime_error("the DRC JSON has no violations array");
  if (drc["coordinate_units"].isString() && drc["coordinate_units"].asString() != "mm") {
    throw std::runtime_error("the DRC JSON is in '" + drc["coordinate_units"].asString() + "': only mm is supported");
  }

  size_t routes = ses.find("(routes");
  if (routes == std::string::npos) throw std::runtime_error("the SES has no routes section");
  size_t resolution = ses.find("(resolution", routes);
  if (resolution == std::string::npos) resolution = ses.find("(resolution");
  if (resolution == std::string::npos) throw std::runtime_error("the SES has no resolution");
  std::vector<Node> resKids = childrenOf(ses, resolution);
  if (resKids.size() < 3) throw std::runtime_error("bad resolution in the SES");
  const double resolutionValue = toNumber(textOf(ses, resKids[2]));
  if (!(resolutionValue > 0)) throw std::runtime_error("bad resolution value in the SES");
  const double nmPerUnit = unitNm(atom(ses, resKids[1])) / resolutionValue;

  size_t networkOut = ses.find("(network_out", routes);
  if (networkOut == std::string::npos) throw std::runtime_error("the SES has no network_out section");
  std::vector<SesVia> vias;
  std::vector<SesWire> wires;
  size_t wiresNotEditable = 0, wiresIgnored = 0;
  for (const Node& netNode : childrenOf(ses, networkOut)) {
    if (!netNode.list) continue;
    std::vector<Node> netKids = childrenOf(ses, netNode.start);
    if (headOf(ses, netKids) != "net" || netKids.size() < 2) continue;
    const std::string net = atom(ses, netKids[1]);
    for (size_t i = 2; i < netKids.size(); i++) {
      if (!netKids[i].list) continue;
      std::vector<Node> kids = childrenOf(ses, netKids[i].start);
      std::string head = headOf(ses, kids);
      if (head == "via" && kids.size() >= 4 && !kids[1].list && !kids[2].list && !kids[3].list) {
        SesVia v;
        v.node = netKids[i];
        v.net = net;
        v.padstack = kids[1];
        v.padstackName = atom(ses, kids[1]);
        v.x = toNumber(textOf(ses, kids[2])) * nmPerUnit / 1e6;
        v.y = -toNumber(textOf(ses, kids[3])) * nmPerUnit / 1e6;
        vias.push_back(std::move(v));
      } else if (head == "wire") {
        SesWire w;
        w.node = netKids[i];
        w.net = net;
        int paths = 0;
        for (size_t k = 1; k < kids.size(); k++) {
          if (!kids[k].list) {
            w.editable = false;
            continue;
          }
          std::vector<Node> sub = childrenOf(ses, kids[k].start);
          if (headOf(ses, sub) == "type" && sub.size() >= 2 && !sub[1].list) {
            if (contains(options.ignoredWireTypes, atom(ses, sub[1]))) {
              w.ignored = true;
            } else {
              w.editable = false;
            }
          } else if (headOf(ses, sub) == "path" && sub.size() >= 4 && !sub[1].list && !sub[2].list) {
            paths++;
            w.layerText = textOf(ses, sub[1]);
            w.widthText = textOf(ses, sub[2]);
            for (size_t c = 3; c + 1 < sub.size(); c += 2) {
              w.coordText.emplace_back(textOf(ses, sub[c]), textOf(ses, sub[c + 1]));
              w.pts.push_back({toNumber(w.coordText.back().first) * nmPerUnit / 1e6, -toNumber(w.coordText.back().second) * nmPerUnit / 1e6});
            }
          } else {
            w.editable = false;
          }
        }
        if (w.ignored) {
          wiresIgnored++;
          continue;
        }
        if (paths != 1 || w.pts.size() < 2) w.editable = false;
        if (!w.editable) {
          wiresNotEditable++;
          continue;
        }
        wires.push_back(std::move(w));
      }
    }
  }

  // The violations.
  struct Hit {
    std::string net;
    double x, y;
    std::optional<double> length;
  };
  auto hitsOf = [&](const std::vector<std::string>& types) {
    std::vector<Hit> hits;
    for (const Json& v : drc["violations"].items()) {
      if (!v["type"].isString() || !contains(types, v["type"].asString())) continue;
      for (const Json& item : v["items"].items()) {
        if (!item["pos"].isObject()) continue;
        std::string description = item["description"].isString() ? item["description"].asString() : "";
        hits.push_back({netOfDescription(description), item["pos"]["x"].asNumber(), item["pos"]["y"].asNumber(),
                        lengthOfDescription(description)});
      }
    }
    return hits;
  };
  const std::vector<Hit> annularHits = hitsOf(options.annularTypes);
  const std::vector<Hit> trackHits = hitsOf(options.trackDanglingTypes);
  const std::vector<Hit> viaHits = hitsOf(options.viaDanglingTypes);

  auto nearestVia = [&](const Hit& h) -> int {
    int best = -1;
    double bestDistance = options.matchToleranceMm;
    for (size_t i = 0; i < vias.size(); i++) {
      if (vias[i].net != h.net) continue;
      double d = std::hypot(vias[i].x - h.x, vias[i].y - h.y);
      if (d <= bestDistance) {
        bestDistance = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  };
  auto hitJson = [](const Hit& h) {
    return Json::object({{"net", h.net}, {"xMm", h.x}, {"yMm", h.y}});
  };

  std::vector<Edit> edits;
  std::set<size_t> viaRemoved;
  std::map<size_t, std::set<size_t>> segmentsRemoved;  // wire -> its segments

  // Dangling vias and tracks.
  Json unmatched = Json::array();
  Json ambiguous = Json::array();
  size_t viasRemoved = 0, tracksRemoved = 0;
  for (const Hit& h : viaHits) {
    int v = nearestVia(h);
    if (v < 0) {
      unmatched.push(hitJson(h));
    } else if (viaRemoved.insert(static_cast<size_t>(v)).second) {
      viasRemoved++;
    }
  }
  for (const Hit& h : trackHits) {
    std::vector<std::pair<size_t, size_t>> candidates;
    bool lengthRejected = false;
    for (size_t w = 0; w < wires.size(); w++) {
      if (wires[w].net != h.net) continue;
      for (size_t s = 0; s + 1 < wires[w].pts.size(); s++) {
        if (distanceToSegment(h.x, h.y, wires[w].pts[s], wires[w].pts[s + 1]) > options.matchToleranceMm) continue;
        if (options.lengthToleranceMm >= 0 && h.length) {
          double length = std::hypot(wires[w].pts[s].x - wires[w].pts[s + 1].x, wires[w].pts[s].y - wires[w].pts[s + 1].y);
          if (std::fabs(length - *h.length) > options.lengthToleranceMm) {
            lengthRejected = true;
            continue;
          }
        }
        candidates.emplace_back(w, s);
      }
    }
    if (candidates.empty()) {
      Json row = hitJson(h);
      if (lengthRejected) row.set("reason", "a segment is there but its length differs from the description");
      unmatched.push(row);
    } else if (candidates.size() > 1) {
      Json row = hitJson(h);
      row.set("candidates", candidates.size());
      ambiguous.push(row);
    } else if (segmentsRemoved[candidates[0].first].insert(candidates[0].second).second) {
      tracksRemoved++;
    }
  }

  // Annular rings: a smaller drill, which is a different padstack name.
  Json notFixable = Json::array();
  Json annularUnmatched = Json::array();
  std::map<std::string, std::string> newPadstacks;  // new name -> the one it is cloned from
  std::set<size_t> retuned;
  size_t alreadyOk = 0, substituted = 0;
  for (const Hit& h : annularHits) {
    int v = nearestVia(h);
    if (v < 0) {
      annularUnmatched.push(hitJson(h));
      continue;
    }
    const size_t index = static_cast<size_t>(v);
    if (viaRemoved.count(index) > 0 || retuned.count(index) > 0) continue;
    ViaName name = parseViaName(vias[index].padstackName);
    if (!name.ok) {
      Json row = hitJson(h);
      row.set("padstack", vias[index].padstackName);
      row.set("reason", "the padstack name is not <prefix>_<diameter>:<drill>_um");
      notFixable.push(row);
      continue;
    }
    const double newDrill = std::round(name.diameter - options.drillDeltaMm * 1000.0);
    if (newDrill < options.minDrillMm * 1000.0) {
      Json row = hitJson(h);
      row.set("padstack", vias[index].padstackName);
      row.set("reason", "the new drill would be " + fixed(newDrill / 1000.0, 3) + " mm, below minDrillMm");
      notFixable.push(row);
      continue;
    }
    double wantedDrill = newDrill;
    if (newDrill >= name.drill) {
      // The DRC flags a via that already has the wanted drill in its name: KiCad did not use it.
      if (options.substitutedDrillStepUm <= 0 || newDrill > name.drill) {
        alreadyOk++;
        continue;
      }
      wantedDrill = newDrill - options.substitutedDrillStepUm;
      if (wantedDrill < options.minDrillMm * 1000.0) {
        Json row = hitJson(h);
        row.set("padstack", vias[index].padstackName);
        row.set("reason", "the drill KiCad did not use cannot be lowered by substitutedDrillStepUm without going below minDrillMm");
        notFixable.push(row);
        continue;
      }
      substituted++;
    }
    std::string newName = name.prefix + name.diameterText + ":" + std::to_string(static_cast<long long>(std::llround(wantedDrill))) + "_um";
    const bool quoted = ses[vias[index].padstack.start] == '"';
    edits.push_back({vias[index].padstack.start, vias[index].padstack.end, quoted ? "\"" + newName + "\"" : newName});
    newPadstacks.emplace(newName, vias[index].padstackName);
    retuned.insert(index);
  }

  // Padstacks the library does not have yet: a copy of the original one with the new name.
  Json padstacksAdded = Json::array();
  if (!newPadstacks.empty()) {
    size_t library = ses.find("(library_out", routes);
    std::map<std::string, Node> existing;
    if (library != std::string::npos) {
      for (const Node& n : childrenOf(ses, library)) {
        if (!n.list) continue;
        std::vector<Node> kids = childrenOf(ses, n.start);
        if (headOf(ses, kids) == "padstack" && kids.size() >= 2) existing.emplace(atom(ses, kids[1]), n);
      }
    }
    std::map<size_t, std::string> insertions;  // position -> text
    for (const auto& [newName, from] : newPadstacks) {
      if (existing.count(newName) > 0) continue;
      auto source = existing.find(from);
      if (!options.addPadstacks || source == existing.end()) {
        throw std::runtime_error("the padstack '" + newName + "' is not in the SES library" +
                                 (options.addPadstacks ? " and its source '" + from + "' is missing too" : " (addPadstacks is off)"));
      }
      std::string block = textOf(ses, source->second);
      size_t at = block.find(from);
      if (at != std::string::npos) block.replace(at, from.size(), newName);
      insertions[source->second.end] += "\n" + indentBefore(ses, source->second.start) + block;
      padstacksAdded.push(newName);
    }
    for (const auto& [pos, text] : insertions) edits.push_back({pos, pos, text});
  }

  // Removals.
  for (size_t v : viaRemoved) edits.push_back({removalStart(ses, vias[v].node.start), vias[v].node.end, ""});
  for (const auto& [w, segments] : segmentsRemoved) {
    const SesWire& wire = wires[w];
    const std::string indent = indentBefore(ses, wire.node.start);
    std::vector<std::string> pieces;
    size_t from = 0;
    auto flush = [&](size_t firstPoint, size_t lastPoint) {  // points [firstPoint, lastPoint]
      if (lastPoint <= firstPoint) return;
      std::string text = "(wire\n" + indent + "  (path " + wire.layerText + " " + wire.widthText + "\n";
      for (size_t p = firstPoint; p <= lastPoint; p++) {
        text += indent + "    " + wire.coordText[p].first + " " + wire.coordText[p].second + "\n";
      }
      text += indent + "  )\n" + indent + ")";
      pieces.push_back(std::move(text));
    };
    for (size_t s = 0; s + 1 < wire.pts.size(); s++) {
      if (segments.count(s) > 0) {
        flush(from, s);
        from = s + 1;
      }
    }
    flush(from, wire.pts.size() - 1);
    if (pieces.empty()) {
      edits.push_back({removalStart(ses, wire.node.start), wire.node.end, ""});
    } else {
      std::string joined;
      for (size_t i = 0; i < pieces.size(); i++) joined += (i == 0 ? "" : "\n" + indent) + pieces[i];
      edits.push_back({wire.node.start, wire.node.end, joined});
    }
  }

  Json warnings = Json::array();
  if (wiresNotEditable > 0) {
    warnings.push(std::to_string(wiresNotEditable) + " wire(s) of the SES have a form that is not edited (not a single path).");
  }
  if (ambiguous.items().size() > 0) warnings.push("Ambiguous dangling tracks were left in place: see dangling.ambiguous.");
  RepairSesResult result;
  result.ses = applyEdits(ses, std::move(edits));
  result.report = Json::object(
      {{"nmPerSesUnit", nmPerUnit},
       {"sesVias", vias.size()},
       {"sesWires", wires.size()},
       {"sesWiresIgnored", wiresIgnored},
       {"annular", Json::object({{"violations", annularHits.size()},
                                 {"retuned", retuned.size()},
                                 {"alreadyOk", alreadyOk},
                                 {"drillNotUsedByKiCad", substituted},
                                 {"notFixable", notFixable},
                                 {"unmatched", annularUnmatched}})},
       {"dangling", Json::object({{"tracksRemoved", tracksRemoved},
                                  {"viasRemoved", viasRemoved},
                                  {"ambiguous", ambiguous},
                                  {"unmatched", unmatched}})},
       {"padstacksAdded", padstacksAdded},
       {"warnings", warnings}});
  return result;
}


// ---- Options from the MCP arguments ----------------------------------------------------------------

namespace {

std::vector<std::string> stringList(const Json& v, const char* name) {
  std::vector<std::string> out;
  if (v.isNull()) return out;
  if (v.isString()) {
    std::string item;
    for (char c : v.asString() + ",") {
      if (c == ',') {
        if (!item.empty()) out.push_back(item);
        item.clear();
      } else {
        item += c;
      }
    }
    return out;
  }
  if (!v.isArray()) throw std::runtime_error(std::string(name) + " must be an array of strings");
  for (const Json& e : v.items()) {
    if (!e.isString()) throw std::runtime_error(std::string(name) + " must hold strings only");
    out.push_back(e.asString());
  }
  return out;
}

double numberOr(const Json& v, double fallback, const char* name) {
  if (v.isNull()) return fallback;
  if (!v.isNumber()) throw std::runtime_error(std::string(name) + " must be a number");
  return v.asNumber();
}

bool boolOr(const Json& v, bool fallback, const char* name) {
  if (v.isNull()) return fallback;
  if (!v.isBool()) throw std::runtime_error(std::string(name) + " must be true or false");
  return v.asBool();
}

std::string stringOr(const Json& v, const std::string& fallback, const char* name) {
  if (v.isNull()) return fallback;
  if (!v.isString()) throw std::runtime_error(std::string(name) + " must be a string");
  return v.asString();
}

}  // namespace

ReleaseNetsOptions releaseNetsOptions(const Json& args) {
  ReleaseNetsOptions o;
  o.netPrefixes = stringList(args["netPrefixes"], "netPrefixes");
  o.excludeNets = stringList(args["excludeNets"], "excludeNets");
  o.releasedType = stringOr(args["releasedType"], o.releasedType, "releasedType");
  o.lockedType = stringOr(args["lockedType"], o.lockedType, "lockedType");
  o.lockOthers = boolOr(args["lockOthers"], o.lockOthers, "lockOthers");
  o.keyRoundingUm = numberOr(args["keyRoundingUm"], o.keyRoundingUm, "keyRoundingUm");
  o.topNets = static_cast<int>(numberOr(args["topNets"], o.topNets, "topNets"));
  const Json& layers = args["layerTypes"];
  if (!layers.isNull()) {
    if (!layers.isObject()) throw std::runtime_error("layerTypes must be an object {layerName: type}");
    for (const Json::Member& m : layers.members()) {
      if (!m.second.isString()) throw std::runtime_error("layerTypes values must be strings (signal, power, ...)");
      o.layerTypes[m.first] = m.second.asString();
    }
  }
  return o;
}

PairRatioOptions pairRatioOptions(const Json& args) {
  PairRatioOptions o;
  o.minDistanceMm = numberOr(args["minDistanceMm"], o.minDistanceMm, "minDistanceMm");
  o.padSeparator = stringOr(args["padSeparator"], o.padSeparator, "padSeparator");
  o.netTailChars = static_cast<int>(numberOr(args["netTailChars"], o.netTailChars, "netTailChars"));
  o.table = boolOr(args["table"], o.table, "table");
  o.nameWidth = static_cast<int>(numberOr(args["nameWidth"], o.nameWidth, "nameWidth"));
  return o;
}

std::vector<PairSpec> pairSpecs(const Json& args) {
  const Json& list = args["pairs"];
  if (!list.isArray() || list.items().empty()) throw std::runtime_error("pairs is required: an array of {name, padsP, padsN, lengthP?, lengthN?}");
  std::vector<PairSpec> out;
  for (const Json& p : list.items()) {
    PairSpec s;
    s.name = stringOr(p["name"], "", "pairs[].name");
    std::vector<std::string> a = stringList(p["padsP"], "pairs[].padsP");
    std::vector<std::string> b = stringList(p["padsN"], "pairs[].padsN");
    if (a.size() != 2 || b.size() != 2) throw std::runtime_error("pairs[" + s.name + "]: padsP and padsN need two pads each, like [\"J23.9\", \"U7.30\"]");
    s.padsP = {a[0], a[1]};
    s.padsN = {b[0], b[1]};
    if (!p["lengthP"].isNull()) s.lengthP = numberOr(p["lengthP"], 0, "pairs[].lengthP");
    if (!p["lengthN"].isNull()) s.lengthN = numberOr(p["lengthN"], 0, "pairs[].lengthN");
    out.push_back(std::move(s));
  }
  return out;
}

RepairSesOptions repairSesOptions(const Json& args) {
  RepairSesOptions o;
  o.drillDeltaMm = numberOr(args["drillDeltaMm"], o.drillDeltaMm, "drillDeltaMm");
  o.minDrillMm = numberOr(args["minDrillMm"], o.minDrillMm, "minDrillMm");
  if (!args["annularTypes"].isNull()) o.annularTypes = stringList(args["annularTypes"], "annularTypes");
  if (!args["trackDanglingTypes"].isNull()) o.trackDanglingTypes = stringList(args["trackDanglingTypes"], "trackDanglingTypes");
  if (!args["viaDanglingTypes"].isNull()) o.viaDanglingTypes = stringList(args["viaDanglingTypes"], "viaDanglingTypes");
  o.matchToleranceMm = numberOr(args["matchToleranceMm"], o.matchToleranceMm, "matchToleranceMm");
  o.lengthToleranceMm = numberOr(args["lengthToleranceMm"], o.lengthToleranceMm, "lengthToleranceMm");
  o.addPadstacks = boolOr(args["addPadstacks"], o.addPadstacks, "addPadstacks");
  o.substitutedDrillStepUm = numberOr(args["substitutedDrillStepUm"], o.substitutedDrillStepUm, "substitutedDrillStepUm");
  if (!args["ignoredWireTypes"].isNull()) o.ignoredWireTypes = stringList(args["ignoredWireTypes"], "ignoredWireTypes");
  return o;
}

}  // namespace freerouting::mcp
