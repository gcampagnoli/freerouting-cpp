// Capture of the board for the debug view and its JSON form (see the header).

#include "freerouting/debugview/BoardSnapshot.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cmath>
#include <map>

namespace freerouting::debugview {

using mcp::Json;
namespace items = board::model::items;

namespace {

double round4(double v) { return std::round(v * 10000.0) / 10000.0; }

Json numbers(const std::vector<double>& values) {
  Json array = Json::array();
  for (double v : values) array.push(round4(v));
  return array;
}

std::vector<double> numbersOf(const Json& json) {
  std::vector<double> result;
  result.reserve(json.items().size());
  for (const Json& v : json.items()) result.push_back(v.asNumber());
  return result;
}

double num(const Json& json, const char* key, double fallback = 0) {
  const Json* v = json.find(key);
  return v != nullptr && v->isNumber() ? v->asNumber() : fallback;
}

std::string str(const Json& json, const char* key) {
  const Json* v = json.find(key);
  return v != nullptr && v->isString() ? v->asString() : std::string();
}

Json zoneJson(const SnapZone& z) {
  Json o = Json::object({{"id", z.id}, {"x0", round4(z.x0)}, {"y0", round4(z.y0)}, {"x1", round4(z.x1)},
                         {"y1", round4(z.y1)}});
  if (!z.channel.empty()) o.set("channel", z.channel);
  return o;
}

SnapZone zoneOf(const Json& j) {
  SnapZone z;
  z.id = static_cast<int>(num(j, "id"));
  z.x0 = num(j, "x0");
  z.y0 = num(j, "y0");
  z.x1 = num(j, "x1");
  z.y1 = num(j, "y1");
  z.channel = str(j, "channel");
  return z;
}

const char* categoryName(drc::ClearanceViolation::Category c) {
  switch (c) {
    case drc::ClearanceViolation::Category::PIN_TO_PIN: return "pin_to_pin";
    case drc::ClearanceViolation::Category::PIN_TO_OUTLINE_OR_KEEPOUT: return "pin_to_outline_or_keepout";
    case drc::ClearanceViolation::Category::FIXED_ROUTE: return "fixed_route";
    case drc::ClearanceViolation::Category::OTHER_UNFIXABLE: return "other_unfixable";
    case drc::ClearanceViolation::Category::POTENTIALLY_FIXABLE: return "fixable";
  }
  return "other";
}

}  // namespace

Json BoardSnapshot::toJson(bool withGeometry) const {
  Json o = Json::object({{"format", "freerouting-debug-snapshot/1"},
                         {"channel", channel},
                         {"design", design},
                         {"label", label},
                         {"stage", stage},
                         {"pass", pass},
                         {"seq", seq},
                         {"elapsedSeconds", std::round(elapsedSeconds * 10.0) / 10.0},
                         {"time", time},
                         {"connections", connections},
                         {"unrouted", unrouted},
                         {"violations", violations},
                         {"traces", traces},
                         {"vias", vias},
                         {"traceLengthMm", std::round(traceLengthMm * 10.0) / 10.0}});
  if (score) o.set("score", *score);
  if (!extra.empty()) {
    Json e = Json::object();
    for (const auto& [k, v] : extra) e.set(k, v);
    o.set("extra", e);
  }
  if (zone) o.set("zone", zoneJson(*zone));
  if (!zones.empty()) {
    Json zs = Json::array();
    for (const SnapZone& z : zones) zs.push(zoneJson(z));
    o.set("zones", zs);
  }
  Json ls = Json::array();
  for (size_t i = 0; i < layers.size(); i++) {
    ls.push(Json::object({{"name", layers[i]}, {"signal", i < signal.size() ? static_cast<bool>(signal[i]) : true}}));
  }
  o.set("layers", ls);
  o.set("board", numbers({bx0, by0, bx1, by1}));
  if (!withGeometry) return o;

  Json outlineJson = Json::array();
  for (const auto& poly : outline) outlineJson.push(numbers(poly));
  o.set("outline", outlineJson);
  Json t = Json::array();
  for (const SnapTrace& s : traceList) {
    t.push(Json::array({s.layer, round4(s.halfWidth), s.net, s.fixed ? 1 : 0, numbers(s.xy)}));
  }
  o.set("traceList", t);
  Json v = Json::array();
  for (const SnapVia& s : viaList) {
    v.push(Json::array({round4(s.x), round4(s.y), round4(s.radius), s.firstLayer, s.lastLayer, s.net, s.fixed ? 1 : 0}));
  }
  o.set("viaList", v);
  Json p = Json::array();
  for (const SnapPin& s : pinList) {
    p.push(Json::array({s.layer, round4(s.x), round4(s.y), round4(s.radius), s.net, numbers(s.xy)}));
  }
  o.set("pinList", p);
  Json a = Json::array();
  for (const SnapArea& s : areaList) a.push(Json::array({s.layer, static_cast<int>(s.kind), numbers(s.xy)}));
  o.set("areaList", a);
  Json r = Json::array();
  for (const SnapAirline& s : airlines) {
    r.push(Json::array({round4(s.x0), round4(s.y0), round4(s.x1), round4(s.y1), s.net}));
  }
  o.set("airlines", r);
  Json viol = Json::array();
  for (const SnapViolation& s : violationList) {
    viol.push(Json::object({{"box", numbers({s.x0, s.y0, s.x1, s.y1})},
                            {"layer", s.layer},
                            {"kind", s.kind},
                            {"items", s.items},
                            {"expectedMm", round4(s.expectedMm)},
                            {"actualMm", round4(s.actualMm)}}));
  }
  o.set("violationList", viol);
  Json c = Json::array();
  for (const SnapComponent& s : components) {
    c.push(Json::array({s.name, round4(s.x), round4(s.y), s.front ? 1 : 0}));
  }
  o.set("components", c);
  return o;
}

BoardSnapshot BoardSnapshot::fromJson(const Json& j) {
  BoardSnapshot s;
  s.channel = str(j, "channel");
  s.design = str(j, "design");
  s.label = str(j, "label");
  s.stage = str(j, "stage");
  s.pass = static_cast<int>(num(j, "pass"));
  s.seq = static_cast<long long>(num(j, "seq"));
  s.elapsedSeconds = num(j, "elapsedSeconds");
  s.time = str(j, "time");
  s.connections = static_cast<int>(num(j, "connections"));
  s.unrouted = static_cast<int>(num(j, "unrouted"));
  s.violations = static_cast<int>(num(j, "violations"));
  s.traces = static_cast<int>(num(j, "traces"));
  s.vias = static_cast<int>(num(j, "vias"));
  s.traceLengthMm = num(j, "traceLengthMm");
  if (const Json* score = j.find("score"); score != nullptr && score->isNumber()) s.score = score->asNumber();
  if (const Json* e = j.find("extra"); e != nullptr && e->isObject()) {
    for (const auto& [k, v] : e->members()) {
      if (v.isNumber()) s.extra.emplace_back(k, v.asNumber());
    }
  }
  if (const Json* z = j.find("zone"); z != nullptr && z->isObject()) s.zone = zoneOf(*z);
  for (const Json& z : j["zones"].items()) s.zones.push_back(zoneOf(z));
  for (const Json& l : j["layers"].items()) {
    s.layers.push_back(str(l, "name"));
    const Json* sig = l.find("signal");
    s.signal.push_back(sig == nullptr || !sig->isBool() || sig->asBool());
  }
  std::vector<double> b = numbersOf(j["board"]);
  if (b.size() == 4) {
    s.bx0 = b[0];
    s.by0 = b[1];
    s.bx1 = b[2];
    s.by1 = b[3];
  }
  for (const Json& poly : j["outline"].items()) s.outline.push_back(numbersOf(poly));
  for (const Json& t : j["traceList"].items()) {
    const auto& f = t.items();
    if (f.size() < 5) continue;
    s.traceList.push_back({static_cast<int>(f[0].asNumber()), f[1].asNumber(), static_cast<int>(f[2].asNumber()),
                           f[3].asNumber() != 0, numbersOf(f[4])});
  }
  for (const Json& v : j["viaList"].items()) {
    const auto& f = v.items();
    if (f.size() < 7) continue;
    s.viaList.push_back({f[0].asNumber(), f[1].asNumber(), f[2].asNumber(), static_cast<int>(f[3].asNumber()),
                         static_cast<int>(f[4].asNumber()), static_cast<int>(f[5].asNumber()), f[6].asNumber() != 0});
  }
  for (const Json& p : j["pinList"].items()) {
    const auto& f = p.items();
    if (f.size() < 6) continue;
    s.pinList.push_back({static_cast<int>(f[0].asNumber()), f[1].asNumber(), f[2].asNumber(), f[3].asNumber(),
                         numbersOf(f[5]), static_cast<int>(f[4].asNumber())});
  }
  for (const Json& a : j["areaList"].items()) {
    const auto& f = a.items();
    if (f.size() < 3) continue;
    s.areaList.push_back({static_cast<int>(f[0].asNumber()), static_cast<AreaKind>(static_cast<int>(f[1].asNumber())),
                          numbersOf(f[2])});
  }
  for (const Json& r : j["airlines"].items()) {
    const auto& f = r.items();
    if (f.size() < 5) continue;
    s.airlines.push_back({f[0].asNumber(), f[1].asNumber(), f[2].asNumber(), f[3].asNumber(),
                          f[4].isString() ? f[4].asString() : std::string()});
  }
  for (const Json& v : j["violationList"].items()) {
    SnapViolation sv;
    std::vector<double> box = numbersOf(v["box"]);
    if (box.size() == 4) {
      sv.x0 = box[0];
      sv.y0 = box[1];
      sv.x1 = box[2];
      sv.y1 = box[3];
    }
    sv.layer = static_cast<int>(num(v, "layer"));
    sv.kind = str(v, "kind");
    sv.items = str(v, "items");
    sv.expectedMm = num(v, "expectedMm");
    sv.actualMm = num(v, "actualMm");
    s.violationList.push_back(sv);
  }
  for (const Json& c : j["components"].items()) {
    const auto& f = c.items();
    if (f.size() < 4) continue;
    s.components.push_back({f[0].isString() ? f[0].asString() : std::string(), f[1].asNumber(), f[2].asNumber(),
                            f[3].asNumber() != 0});
  }
  return s;
}

BoardSnapshot captureBoard(board::facade::BasicBoard& board, const CaptureOptions& options) {
  using geometry::planar::FloatPoint;
  BoardSnapshot s;
  const double unitsPerMm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  const double k = unitsPerMm > 0 ? 1.0 / unitsPerMm : 1.0;
  auto flat = [&](const std::vector<FloatPoint>& corners) {
    std::vector<double> xy;
    xy.reserve(corners.size() * 2);
    for (const FloatPoint& p : corners) {
      xy.push_back(p.x * k);
      xy.push_back(p.y * k);
    }
    return xy;
  };
  auto netName = [&](int net) -> std::string {
    rules::Net* n = board.rules->nets.get(net);
    return n != nullptr ? n->name : std::string("#") + std::to_string(net);
  };

  for (int i = 0; i < board.getLayerCount(); i++) {
    const auto& layer = board.layerStructure->layers[static_cast<size_t>(i)];
    s.layers.push_back(layer.name);
    s.signal.push_back(layer.isSignal);
  }
  if (const auto& box = board.getBoundingBox(); box != nullptr) {
    s.bx0 = box->ll->x * k;
    s.by0 = box->ll->y * k;
    s.bx1 = box->ur->x * k;
    s.by1 = box->ur->y * k;
  }

  // Counts (always) and ratsnest.
  const int firstNet = options.firstNet;
  auto counted = [&](const items::Item* item) {
    if (firstNet <= 0) return true;
    for (int i = 0; i < item->netCount(); i++) {
      if (item->getNetNumber(i) >= firstNet) return true;
    }
    return false;
  };
  drc::DesignRulesChecker checker(board);
  std::vector<drc::AirLine> airlines = checker.getAllAirlines();
  if (firstNet > 0) {
    airlines.erase(std::remove_if(airlines.begin(), airlines.end(),
                                  [&](const drc::AirLine& a) { return a.net == nullptr || a.net->netNumber < firstNet; }),
                   airlines.end());
    // Connections of the zone nets: pins and conduction areas per net, minus one.
    std::map<int, int> endpoints;
    for (items::Item* item : board.getItems()) {
      if (dynamic_cast<items::Pin*>(item) == nullptr && dynamic_cast<items::ConductionArea*>(item) == nullptr) continue;
      for (int i = 0; i < item->netCount(); i++) {
        if (item->getNetNumber(i) >= firstNet) endpoints[item->getNetNumber(i)]++;
      }
    }
    for (const auto& [net, count] : endpoints) s.connections += std::max(0, count - 1);
  } else {
    s.connections = checker.maxConnections;
  }
  s.unrouted = static_cast<int>(airlines.size());
  for (items::Trace* trace : board.getTraces()) {
    auto* polylineTrace = dynamic_cast<board::model::trace::PolylineTrace*>(trace);
    if (polylineTrace == nullptr) continue;
    const bool countIt = counted(trace);
    if (countIt) s.traces++;
    const auto& corners = polylineTrace->polyline()->cornerApproxArr();
    for (size_t i = 1; i < corners.size() && countIt; i++) {
      s.traceLengthMm += std::hypot(corners[i].x - corners[i - 1].x, corners[i].y - corners[i - 1].y) * k;
    }
    if (options.geometry) {
      s.traceList.push_back({trace->getLayer(), trace->getHalfWidth() * k,
                             trace->netCount() > 0 ? trace->getNetNumber(0) : 0,
                             trace->getFixedState() != board::model::structure::FixedState::UNFIXED, flat(corners)});
    }
  }
  std::vector<items::Via*> vias = board.getVias();
  for (items::Via* via : vias) {
    if (counted(via)) s.vias++;
  }
  if (options.violations) {
    std::vector<drc::ClearanceViolation> violations = checker.getAllClearanceViolations();
    if (firstNet > 0) {
      violations.erase(std::remove_if(violations.begin(), violations.end(),
                                      [&](const drc::ClearanceViolation& v) {
                                        return !counted(v.firstItem) && !counted(v.secondItem);
                                      }),
                       violations.end());
    }
    s.violations = static_cast<int>(violations.size());
    if (options.geometry) {
      auto describe = [&](items::Item* item) {
        std::string text = item->className();
        if (auto* pin = dynamic_cast<items::Pin*>(item)) {
          std::string component;
          if (pin->getComponentId() > 0 && pin->getComponentId() <= board.components.count()) {
            component = board.components.get(pin->getComponentId())->name;
          }
          text = "pin " + component + "-" + pin->name().value_or("?");
        }
        if (item->netCount() > 0) text += " " + netName(item->getNetNumber(0));
        return text;
      };
      for (const drc::ClearanceViolation& v : violations) {
        if (s.violationList.size() >= options.maxViolations) break;
        SnapViolation sv;
        if (v.shape != nullptr) {
          auto box = v.shape->boundingBox();
          if (box != nullptr) {
            sv.x0 = box->ll->x * k;
            sv.y0 = box->ll->y * k;
            sv.x1 = box->ur->x * k;
            sv.y1 = box->ur->y * k;
          }
        }
        sv.layer = v.layer;
        sv.kind = categoryName(v.getCategory());
        sv.items = describe(v.firstItem) + " / " + describe(v.secondItem);
        sv.expectedMm = v.expectedClearance * k;
        sv.actualMm = v.actualClearance * k;
        s.violationList.push_back(std::move(sv));
      }
    }
  }
  if (!options.geometry) return s;

  for (const drc::AirLine& a : airlines) {
    if (s.airlines.size() >= options.maxAirlines) break;
    s.airlines.push_back({a.fromCorner.x * k, a.fromCorner.y * k, a.toCorner.x * k, a.toCorner.y * k,
                          a.net != nullptr ? a.net->name : std::string()});
  }

  if (auto* outline = board.getOutline(); outline != nullptr) {
    for (int i = 0; i < outline->shapeCount(); i++) {
      auto shape = outline->getShape(i);
      if (shape != nullptr) s.outline.push_back(flat(shape->cornerApproxArr()));
    }
  }

  auto addDrillShape = [&](items::DrillItem& item, int layer, int net, double& radiusOut,
                           std::vector<double>& xyOut, double& cx, double& cy) {
    auto shape = item.getShapeOnLayer(layer);
    if (shape == nullptr) return false;
    if (const auto* circle = dynamic_cast<const geometry::planar::Circle*>(shape.get())) {
      FloatPoint c = circle->center->toFloat();
      cx = c.x * k;
      cy = c.y * k;
      radiusOut = circle->radius * k;
    } else {
      xyOut = flat(shape->cornerApproxArr());
      auto box = shape->boundingBox();
      if (box != nullptr) {
        cx = (box->ll->x + box->ur->x) * 0.5 * k;
        cy = (box->ll->y + box->ur->y) * 0.5 * k;
      }
    }
    (void)net;
    return true;
  };

  for (items::Via* via : vias) {
    SnapVia sv;
    sv.firstLayer = via->firstLayer();
    sv.lastLayer = via->lastLayer();
    sv.net = via->netCount() > 0 ? via->getNetNumber(0) : 0;
    sv.fixed = via->getFixedState() != board::model::structure::FixedState::UNFIXED;
    FloatPoint c = via->getCenter()->toFloat();
    sv.x = c.x * k;
    sv.y = c.y * k;
    auto shape = via->getShapeOnLayer(sv.firstLayer);
    if (shape != nullptr) {
      auto box = shape->boundingBox();
      if (box != nullptr) sv.radius = 0.5 * std::max(box->ur->x - box->ll->x, box->ur->y - box->ll->y) * k;
    }
    s.viaList.push_back(sv);
  }
  for (items::Pin* pin : board.getPins()) {
    int net = pin->netCount() > 0 ? pin->getNetNumber(0) : 0;
    for (int layer = pin->firstLayer(); layer <= pin->lastLayer(); layer++) {
      SnapPin sp;
      sp.layer = layer;
      sp.net = net;
      if (addDrillShape(*pin, layer, net, sp.radius, sp.xy, sp.x, sp.y)) s.pinList.push_back(std::move(sp));
    }
  }
  for (items::Item* item : board.getItems()) {
    auto* area = dynamic_cast<items::ObstacleArea*>(item);
    if (area == nullptr) continue;
    SnapArea sa;
    sa.layer = area->getLayer();
    if (dynamic_cast<items::ConductionArea*>(area) != nullptr) sa.kind = AreaKind::CONDUCTION;
    else if (dynamic_cast<items::ViaObstacleArea*>(area) != nullptr) sa.kind = AreaKind::VIA_KEEPOUT;
    else if (dynamic_cast<items::ComponentObstacleArea*>(area) != nullptr) sa.kind = AreaKind::PLACE_KEEPOUT;
    else sa.kind = AreaKind::KEEPOUT;
    auto shape = area->getArea();
    if (shape == nullptr) continue;
    sa.xy = flat(shape->cornerApproxArr());
    if (sa.xy.size() >= 6) s.areaList.push_back(std::move(sa));
  }
  for (auto* component : board.components.getAll()) {
    if (component == nullptr || !component->isPlaced()) continue;
    std::optional<FloatPoint> at = component->getExactLocation();
    if (!at && component->getLocation() != nullptr) at = component->getLocation()->toFloat();
    if (!at) continue;
    s.components.push_back({component->name, at->x * k, at->y * k, component->placedOnFront()});
  }
  return s;
}

}  // namespace freerouting::debugview
