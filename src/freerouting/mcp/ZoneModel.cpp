#include "freerouting/mcp/ZoneModel.hpp"

#include "freerouting/autoroute/zoned/ZonedRouter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/Package.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/PlacementTransform.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace freerouting::mcp {

namespace {

using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::Pin;
using board::model::structure::Component;
using geometry::planar::FloatPoint;

constexpr double kNmPerMm = 1e6;

struct Rect {
  double x1 = std::numeric_limits<double>::max();
  double y1 = std::numeric_limits<double>::max();
  double x2 = std::numeric_limits<double>::lowest();
  double y2 = std::numeric_limits<double>::lowest();
  bool empty() const { return x1 > x2; }
  void add(double x, double y) {
    x1 = std::min(x1, x);
    y1 = std::min(y1, y);
    x2 = std::max(x2, x);
    y2 = std::max(y2, y);
  }
  void add(const Rect& r) {
    if (r.empty()) return;
    add(r.x1, r.y1);
    add(r.x2, r.y2);
  }
  double width() const { return empty() ? 0 : x2 - x1; }
  double height() const { return empty() ? 0 : y2 - y1; }
  bool overlaps(const Rect& o) const { return !empty() && !o.empty() && x1 < o.x2 && o.x1 < x2 && y1 < o.y2 && o.y1 < y2; }
};

/// Board units to KiCad nanometres (y down).
struct Frame {
  double unitsPerMm;
  double x(double boardX) const { return boardX / unitsPerMm * kNmPerMm; }
  double y(double boardY) const { return -boardY / unitsPerMm * kNmPerMm; }
};

double normalizeDegrees(double a) {
  a = std::fmod(a, 360.0);
  if (a < 0) a += 360.0;
  if (std::abs(a - 360.0) < 1e-9) a = 0;
  return a;
}

/// World (KiCad) to the footprint frame at 0 degrees, the inverse of CadMust's
/// world = origin + R(-angle) * local.
FloatPoint toLocal(double wx, double wy, double ox, double oy, double angleDeg) {
  double rad = angleDeg * std::numbers::pi / 180.0;
  double c = std::cos(rad);
  double s = std::sin(rad);
  double dx = wx - ox;
  double dy = wy - oy;
  return FloatPoint(dx * c - dy * s, dx * s + dy * c);
}

Rect localRect(const Rect& world, double ox, double oy, double angleDeg) {
  Rect r;
  const double xs[2] = {world.x1, world.x2};
  const double ys[2] = {world.y1, world.y2};
  for (double x : xs) {
    for (double y : ys) {
      FloatPoint p = toLocal(x, y, ox, oy, angleDeg);
      r.add(p.x, p.y);
    }
  }
  return r;
}

Rect worldRectOf(const geometry::planar::IntBox& box, const Frame& f) {
  Rect r;
  r.add(f.x(box.ll->x), f.y(box.ll->y));
  r.add(f.x(box.ur->x), f.y(box.ur->y));
  return r;
}

long long nm(double v) { return std::llround(v); }

Json rectJson(const Rect& r) { return Json::array({Json(nm(r.x1)), Json(nm(r.y1)), Json(nm(r.x2)), Json(nm(r.y2))}); }

Json rectMm(const Rect& r) {
  return Json::object({{"xMinMm", r.x1 / kNmPerMm},
                       {"yMinMm", r.y1 / kNmPerMm},
                       {"xMaxMm", r.x2 / kNmPerMm},
                       {"yMaxMm", r.y2 / kNmPerMm},
                       {"widthMm", r.width() / kNmPerMm},
                       {"heightMm", r.height() / kNmPerMm}});
}

struct PadInfo {
  int net = 0;
  std::string netName;
  FloatPoint offset;
  Rect rect;  // local
  std::string side;
};

struct FootprintInfo {
  const Component* component = nullptr;
  double x = 0, y = 0;  // KiCad nm
  double angle = 0;     // KiCad degrees
  bool front = true;
  bool locked = false;
  Rect local;  // body + pads, footprint frame
  Rect world;  // KiCad nm
  std::vector<PadInfo> pads;
  std::vector<Rect> thRects;  // local
};

/// The footprints of the board in KiCad terms, by component id.
std::map<int, FootprintInfo> footprintsOf(RoutingBoard& board, const Frame& f) {
  std::map<int, FootprintInfo> result;
  const bool rotateFirst = board.components.getFlipStyleRotateFirst();
  const int layerCount = board.getLayerCount();
  for (Component* component : board.components.getAll()) {
    if (component == nullptr || !component->isPlaced()) continue;
    FootprintInfo info;
    info.component = component;
    FloatPoint location = component->getExactLocation().value_or(FloatPoint::ZERO());
    info.x = f.x(location.x);
    info.y = f.y(location.y);
    info.front = component->placedOnFront();
    // KiCad's Specctra import: back side orientation = place rotation + 180.
    info.angle = normalizeDegrees(component->getRotationInDegree() + (info.front ? 0.0 : 180.0));
    info.locked = component->positionFixed;
    // Body: the closed outlines of the image (KiCad exports the courtyard as a closed polygon).
    const core::library::Package* package = component->getPackage();
    if (package != nullptr) {
      geometry::planar::PlacementTransform transform = component->placementTransform(rotateFirst);
      bool anyClosed = false;
      for (size_t k = 0; k < package->outline.size(); k++) {
        if (k < package->outlineIsClosed.size() && package->outlineIsClosed[k]) anyClosed = true;
      }
      for (size_t k = 0; k < package->outline.size(); k++) {
        if (anyClosed && !(k < package->outlineIsClosed.size() && package->outlineIsClosed[k])) continue;
        const geometry::planar::ShapePtr& shape = package->outline[k];
        if (shape == nullptr) continue;
        geometry::planar::IntBoxPtr box = shape->boundingBox();
        if (box == nullptr) continue;
        const double xs[2] = {static_cast<double>(box->ll->x), static_cast<double>(box->ur->x)};
        const double ys[2] = {static_cast<double>(box->ll->y), static_cast<double>(box->ur->y)};
        for (double x : xs) {
          for (double y : ys) {
            FloatPoint p = transform.point(FloatPoint(x, y));
            FloatPoint l = toLocal(f.x(p.x), f.y(p.y), info.x, info.y, info.angle);
            info.local.add(l.x, l.y);
          }
        }
      }
    }
    result.emplace(component->id, std::move(info));
  }
  for (Item* item : board.getItems()) {
    auto* pin = dynamic_cast<Pin*>(item);
    if (pin == nullptr) continue;
    auto it = result.find(pin->getComponentId());
    if (it == result.end()) continue;
    FootprintInfo& info = it->second;
    PadInfo pad;
    if (pin->netCount() > 0) {
      pad.net = pin->getNetNumber(0);
      const rules::Net* net = board.rules->nets.get(pad.net);
      if (net != nullptr) pad.netName = net->name;
    }
    geometry::planar::PointPtr centre = pin->getCenter();
    FloatPoint c = centre->toFloat();
    pad.offset = toLocal(f.x(c.x), f.y(c.y), info.x, info.y, info.angle);
    geometry::planar::IntBoxPtr box = pin->boundingBox();
    if (box != nullptr) pad.rect = localRect(worldRectOf(*box, f), info.x, info.y, info.angle);
    if (pin->firstLayer() == 0 && pin->lastLayer() == layerCount - 1 && layerCount > 1) {
      pad.side = "TH";
      if (!pad.rect.empty()) info.thRects.push_back(pad.rect);
    } else if (pin->firstLayer() == 0) {
      pad.side = "F";
    } else if (pin->lastLayer() == layerCount - 1) {
      pad.side = "B";
    } else {
      pad.side = "";
    }
    info.local.add(pad.rect);
    info.pads.push_back(std::move(pad));
  }
  for (auto& [id, info] : result) {
    if (info.local.empty()) info.local.add(0, 0);
    // World box: the local box placed (exact for multiples of 90 degrees).
    double rad = -info.angle * std::numbers::pi / 180.0;
    double c = std::cos(rad);
    double s = std::sin(rad);
    const double xs[2] = {info.local.x1, info.local.x2};
    const double ys[2] = {info.local.y1, info.local.y2};
    for (double x : xs) {
      for (double y : ys) info.world.add(info.x + x * c - y * s, info.y + x * s + y * c);
    }
  }
  return result;
}

/// Merges rectangles closer than gap into their union, until stable (CadMust's TH clusters).
std::vector<Rect> mergeRects(std::vector<Rect> rects, double gap) {
  bool merged = true;
  while (merged) {
    merged = false;
    for (size_t i = 0; i < rects.size() && !merged; i++) {
      for (size_t j = i + 1; j < rects.size() && !merged; j++) {
        const Rect& a = rects[i];
        const Rect& b = rects[j];
        if (a.x1 - gap <= b.x2 && b.x1 - gap <= a.x2 && a.y1 - gap <= b.y2 && b.y1 - gap <= a.y2) {
          Rect u = a;
          u.add(b);
          rects[i] = u;
          rects.erase(rects.begin() + static_cast<long>(j));
          merged = true;
        }
      }
    }
  }
  return rects;
}

Json footprintJson(const std::string& reference, int index, double x, double y, double angle, const Rect& local,
                   bool locked, bool front, const std::vector<PadInfo>& pads, const std::vector<Rect>& thRects,
                   bool overhangOk, double clearance = 0) {
  Json padList = Json::array();
  std::vector<long long> netCodes;
  for (const PadInfo& pad : pads) {
    padList.push(Json::object({{"net_code", pad.net},
                               {"net_name", pad.netName},
                               {"offset_x", nm(pad.offset.x)},
                               {"offset_y", nm(pad.offset.y)},
                               {"rect", pad.rect.empty() ? Json() : rectJson(pad.rect)},
                               {"side", pad.side},
                               {"clearance", 0}}));
    if (pad.net > 0 && std::find(netCodes.begin(), netCodes.end(), pad.net) == netCodes.end()) {
      netCodes.push_back(pad.net);
    }
  }
  Json codes = Json::array();
  for (long long code : netCodes) codes.push(code);
  Json th = Json::array();
  for (const Rect& r : thRects) th.push(rectJson(r));
  double width = local.width();
  double height = local.height();
  return Json::object({{"reference", reference},
                       {"index", index},
                       {"x", nm(x)},
                       {"y", nm(y)},
                       {"angle_deg", angle},
                       {"width", nm(width)},
                       {"height", nm(height)},
                       {"locked", locked},
                       {"pads", padList},
                       {"net_codes", codes},
                       {"cx_offset", nm(local.empty() ? 0 : (local.x1 + local.x2) / 2)},
                       {"cy_offset", nm(local.empty() ? 0 : (local.y1 + local.y2) / 2)},
                       {"uuid_str", ""},
                       {"is_front", front},
                       {"th_rects", th},
                       {"edge_lock", Json()},
                       {"clearance", nm(clearance)},
                       // A ring of an SMD part only keeps parts of its own side away.
                       {"clearance_side", clearance > 0 && thRects.empty() ? Json(front) : Json()},
                       {"keepout_rects", Json::array()},
                       {"drawing_rect", Json()},
                       {"drawing_rects", Json()},
                       {"side_flipped", false},
                       {"overhang_ok", overhangOk},
                       {"antenna_side", Json()},
                       {"edge_anchor_offset_nm", 0}});
}

/// Where the ray from c towards p leaves the rectangle r (c inside r).
bool exitPoint(double cx, double cy, double px, double py, const Rect& r, double& ex, double& ey) {
  double dx = px - cx;
  double dy = py - cy;
  if (dx == 0 && dy == 0) return false;
  double t = std::numeric_limits<double>::max();
  if (dx > 0) t = std::min(t, (r.x2 - cx) / dx);
  if (dx < 0) t = std::min(t, (r.x1 - cx) / dx);
  if (dy > 0) t = std::min(t, (r.y2 - cy) / dy);
  if (dy < 0) t = std::min(t, (r.y1 - cy) / dy);
  ex = std::clamp(cx + t * dx, r.x1, r.x2);
  ey = std::clamp(cy + t * dy, r.y1, r.y2);
  return true;
}

double cadmustDegreesMod180(double angle) {
  long long a = static_cast<long long>(std::trunc(angle));
  long long m = a % 180;
  if (m < 0) m += 180;
  return static_cast<double>(m);
}

/// CadMust's Footprint::bbox of a model footprint.
Rect modelBox(const Json& fp) {
  double x = fp["x"].asNumber();
  double y = fp["y"].asNumber();
  double angle = fp["angle_deg"].asNumber();
  double rad = -angle * std::numbers::pi / 180.0;
  double c = std::cos(rad);
  double s = std::sin(rad);
  double cxo = fp["cx_offset"].asNumber();
  double cyo = fp["cy_offset"].asNumber();
  double cx = x + std::trunc(cxo * c - cyo * s);
  double cy = y + std::trunc(cxo * s + cyo * c);
  double w = fp["width"].asNumber();
  double h = fp["height"].asNumber();
  bool swap = cadmustDegreesMod180(angle) == 90;
  double hw = std::floor((swap ? h : w) / 2);
  double hh = std::floor((swap ? w : h) / 2);
  Rect r;
  r.add(cx - hw, cy - hh);
  r.add(cx + hw, cy + hh);
  return r;
}

}  // namespace

Json buildZoneModel(RoutingBoard& board, const autoroute::zoned::ZoneDetail& zone, int zoneId, double fill,
                    double routingHalo, Json& summary) {
  if (!(fill > 0 && fill <= 1)) throw std::runtime_error("fill must be in (0, 1]");
  if (routingHalo < 0) throw std::runtime_error("routingHalo must be at least 0");
  const Frame f{board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM)};
  std::map<int, FootprintInfo> footprints = footprintsOf(board, f);

  // Routing rules: the default trace width and clearance, the signal layers.
  const int defaultClass = board.rules->clearanceMatrix.getClassCount() > 1 ? 1 : 0;
  const double trackWidth = 2.0 * board.rules->getDefaultTraceHalfWidth(0) / f.unitsPerMm * kNmPerMm;
  const double trackClearance =
      board.rules->clearanceMatrix.getValue(defaultClass, defaultClass, 0, false) / f.unitsPerMm * kNmPerMm;
  const double pitch = trackWidth + trackClearance;
  int signalLayers = 0;
  for (const auto& layer : board.layerStructure->layers) signalLayers += layer.isSignal ? 1 : 0;
  signalLayers = std::max(1, signalLayers);
  // Pins per net, for the signal pads (a net reaching another pin, not a plane).
  std::map<int, int> pinsOfNet;
  for (Item* item : board.getItems()) {
    if (dynamic_cast<Pin*>(item) == nullptr) continue;
    for (int k = 0; k < item->netCount(); k++) pinsOfNet[item->getNetNumber(k)]++;
  }
  // Escape halo of a footprint: routingHalo x pitch x the signal pads of its busiest side (each pad
  // counts for the side of its body nearest to it) / the signal layers.
  auto haloOf = [&](const FootprintInfo& info) {
    if (routingHalo <= 0 || info.local.empty()) return 0.0;
    int count[4] = {0, 0, 0, 0};
    for (const PadInfo& pad : info.pads) {
      const rules::Net* net = board.rules->nets.get(pad.net);
      if (pad.net <= 0 || net == nullptr || net->containsPlane() || pinsOfNet[pad.net] < 2) continue;
      double px = pad.rect.empty() ? pad.offset.x : (pad.rect.x1 + pad.rect.x2) / 2;
      double py = pad.rect.empty() ? pad.offset.y : (pad.rect.y1 + pad.rect.y2) / 2;
      double d[4] = {px - info.local.x1, info.local.x2 - px, py - info.local.y1, info.local.y2 - py};
      count[std::min_element(d, d + 4) - d]++;
    }
    int busiest = *std::max_element(count, count + 4);
    return routingHalo * pitch * busiest / signalLayers;
  };

  // The zone rectangle in KiCad nm.
  Rect zoneRect;
  zoneRect.add(f.x(zone.x0), f.y(zone.y0));
  zoneRect.add(f.x(zone.x1), f.y(zone.y1));

  // The components of the zone: those whose origin lies in the rectangle.
  std::vector<const FootprintInfo*> members;
  for (const auto& [id, info] : footprints) {
    if (info.x >= zoneRect.x1 && info.x <= zoneRect.x2 && info.y >= zoneRect.y1 && info.y <= zoneRect.y2) {
      members.push_back(&info);
    }
  }
  if (members.empty()) throw std::runtime_error("zone " + std::to_string(zoneId) + " has no component");

  // Outline: the rectangle and the footprints, grown about its centre until they fill at most `fill`.
  Rect used = zoneRect;
  double componentArea = 0;
  for (const FootprintInfo* info : members) {
    used.add(info->world);
    componentArea += info->local.width() * info->local.height();
  }
  Rect outline = used;
  double usedArea = used.width() * used.height();
  if (usedArea > 0 && componentArea / usedArea > fill) {
    double scale = std::sqrt(componentArea / (fill * usedArea));
    double cx = (used.x1 + used.x2) / 2;
    double cy = (used.y1 + used.y2) / 2;
    double hw = used.width() / 2 * scale;
    double hh = used.height() / 2 * scale;
    outline = Rect();
    outline.add(cx - hw, cy - hh);
    outline.add(cx + hw, cy + hh);
  }

  Json fpList = Json::array();
  Json moveable = Json::array();
  std::map<int, std::vector<std::pair<int, int>>> padRefs;  // net -> (footprint, pad)
  int index = 0;
  int locked = 0;
  std::set<int> memberIds;
  double haloMax = 0;
  double haloSum = 0;
  for (const FootprintInfo* info : members) {
    memberIds.insert(info->component->id);
    double halo = haloOf(*info);
    haloMax = std::max(haloMax, halo);
    haloSum += halo;
    fpList.push(footprintJson(info->component->name, index, info->x, info->y, info->angle, info->local, info->locked,
                              info->front, info->pads, mergeRects(info->thRects, 2.0 * kNmPerMm), false, halo));
    for (size_t p = 0; p < info->pads.size(); p++) {
      if (info->pads[p].net > 0) padRefs[info->pads[p].net].emplace_back(index, static_cast<int>(p));
    }
    if (info->locked) {
      locked++;
    } else {
      moveable.push(index);
    }
    index++;
  }

  // One locked edge pad per remote end whose net reaches a member, on the outline towards it.
  std::set<int> memberPinIds;
  for (Item* item : board.getItems()) {
    auto* pin = dynamic_cast<Pin*>(item);
    if (pin != nullptr && memberIds.count(pin->getComponentId()) > 0) memberPinIds.insert(pin->getId());
  }
  const double centreX = (zoneRect.x1 + zoneRect.x2) / 2;
  const double centreY = (zoneRect.y1 + zoneRect.y2) / 2;
  std::set<int> seenRemote;
  int edgePads = 0;
  for (const autoroute::zoned::ZoneRemoteEnd& end : zone.remoteEnds) {
    if (memberPinIds.count(end.outsideItemId) > 0) continue;  // the remote end is a member after all
    if (!seenRemote.insert(end.outsideItemId).second) continue;
    double ex = 0;
    double ey = 0;
    if (!exitPoint(centreX, centreY, f.x(end.outsideX), f.y(end.outsideY), outline, ex, ey)) continue;
    PadInfo pad;
    pad.net = end.net;
    const rules::Net* net = board.rules->nets.get(end.net);
    if (net != nullptr) pad.netName = net->name;
    pad.offset = FloatPoint(0, 0);
    pad.side = "";
    Rect body;
    body.add(0, 0);
    edgePads++;
    fpList.push(footprintJson(std::string(kZoneEdgePrefix) + std::to_string(edgePads), index, ex, ey, 0, body, true,
                              true, {pad}, {}, true));
    padRefs[end.net].emplace_back(index, 0);
    index++;
  }

  // Nets: the planes are excluded (their pads connect through the plane).
  Json nets = Json::array();
  int excluded = 0;
  for (const auto& [netNo, refs] : padRefs) {
    const rules::Net* net = board.rules->nets.get(netNo);
    bool isExcluded = net == nullptr || net->containsPlane();
    if (isExcluded) excluded++;
    Json refList = Json::array();
    for (const auto& [fp, pad] : refs) refList.push(Json::array({Json(fp), Json(pad)}));
    nets.push(Json::object({{"net_code", netNo},
                            {"net_name", net != nullptr ? net->name : std::string()},
                            {"pad_refs", refList},
                            {"is_excluded", isExcluded},
                            {"weight", 1.0}}));
  }

  Json model = Json::object({{"format", "cadmust-model/1"},
                             {"footprints", fpList},
                             {"nets", nets},
                             {"outline_xmin", nm(outline.x1)},
                             {"outline_ymin", nm(outline.y1)},
                             {"outline_xmax", nm(outline.x2)},
                             {"outline_ymax", nm(outline.y2)},
                             {"keepouts", Json::array()},
                             {"moveable_indices", moveable},
                             {"outline_polygon", Json()},
                             {"component_groups", Json::array()},
                             {"fp_to_group", Json::array()},
                             {"edge_locked_indices", Json()},
                             {"soft_groups", Json()},
                             {"zone_prefs", Json()},
                             {"outline_hole_count", 0}});
  if (routingHalo > 0) {
    model.set("routing", Json::object({{"track_width_nm", nm(trackWidth)},
                                       {"clearance_nm", nm(trackClearance)},
                                       {"pitch_nm", nm(pitch)},
                                       {"signal_layers", signalLayers},
                                       {"halo_scale", routingHalo}}));
  }

  double outlineArea = outline.width() * outline.height();
  summary = Json::object({{"zone", zoneId},
                          {"coordinates", "KiCad (mm, y down)"},
                          {"footprints", static_cast<int>(members.size())},
                          {"moveable", static_cast<int>(members.size()) - locked},
                          {"locked", locked},
                          {"edgePads", edgePads},
                          {"nets", static_cast<int>(padRefs.size())},
                          {"excludedNets", excluded},
                          {"zoneRect", rectMm(zoneRect)},
                          {"usedRect", rectMm(used)},
                          {"outline", rectMm(outline)},
                          {"componentAreaMm2", componentArea / (kNmPerMm * kNmPerMm)},
                          {"fill", outlineArea > 0 ? componentArea / outlineArea : 0.0}});
  if (routingHalo > 0) {
    summary.set("routingHalo", Json::object({{"scale", routingHalo},
                                             {"pitchMm", pitch / kNmPerMm},
                                             {"signalLayers", signalLayers},
                                             {"maxMm", haloMax / kNmPerMm},
                                             {"meanMm", members.empty() ? 0.0 : haloSum / members.size() / kNmPerMm}}));
  }
  return model;
}

Json checkZonePlacement(RoutingBoard& board, const Json& model) {
  const Json* fpList = model.find("footprints");
  if (fpList == nullptr || !fpList->isArray()) throw std::runtime_error("the model has no footprints");
  const Frame f{board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM)};
  std::map<int, FootprintInfo> footprints = footprintsOf(board, f);
  std::map<std::string, const FootprintInfo*> byName;
  for (const auto& [id, info] : footprints) byName[info.component->name] = &info;

  Json placements = Json::array();
  Rect before;  // the same footprints on the board
  Rect after;   // as placed by the model: the cropped zone
  std::set<std::string> members;
  struct Placed {
    std::string reference;
    Rect box;
    bool front;
    bool throughHole;
  };
  std::vector<Placed> placed;
  Json unknown = Json::array();
  int moved = 0;
  for (const Json& fp : fpList->items()) {
    std::string reference = fp["reference"].asString();
    if (reference.rfind(kZoneEdgePrefix, 0) == 0) continue;
    auto it = byName.find(reference);
    if (it == byName.end()) {
      unknown.push(reference);
      continue;
    }
    const FootprintInfo& original = *it->second;
    members.insert(reference);
    Rect box = modelBox(fp);
    before.add(original.world);
    after.add(box);
    double x = fp["x"].asNumber();
    double y = fp["y"].asNumber();
    double angle = normalizeDegrees(fp["angle_deg"].asNumber());
    bool front = fp["is_front"].asBool();
    placed.push_back(Placed{reference, box, front, !original.thRects.empty()});
    double dx = x - original.x;
    double dy = y - original.y;
    double turn = normalizeDegrees(angle - original.angle);
    bool changed = std::abs(dx) >= 1 || std::abs(dy) >= 1 || (turn > 1e-6 && turn < 360 - 1e-6) ||
                   front != original.front;
    if (changed) moved++;
    placements.push(Json::object({{"reference", reference},
                                  {"xMm", x / kNmPerMm},
                                  {"yMm", y / kNmPerMm},
                                  {"angleDeg", angle},
                                  {"side", front ? "front" : "back"},
                                  {"moved", changed},
                                  {"dxMm", dx / kNmPerMm},
                                  {"dyMm", dy / kNmPerMm},
                                  {"rotatedByDeg", turn},
                                  {"sideChanged", front != original.front}}));
  }
  if (placed.empty()) throw std::runtime_error("no footprint of the model is on the board");

  auto grow = [](const Rect& from, const Rect& to) {
    return Json::object({{"leftMm", std::max(0.0, from.x1 - to.x1) / kNmPerMm},
                         {"rightMm", std::max(0.0, to.x2 - from.x2) / kNmPerMm},
                         {"topMm", std::max(0.0, from.y1 - to.y1) / kNmPerMm},
                         {"bottomMm", std::max(0.0, to.y2 - from.y2) / kNmPerMm}});
  };

  // Components outside the zone that a new footprint box overlaps on the same side (or through hole).
  Json collisions = Json::array();
  for (const auto& [id, info] : footprints) {
    if (members.count(info.component->name) > 0) continue;
    if (!info.world.overlaps(after)) continue;
    const bool otherThroughHole = !info.thRects.empty();
    for (const Placed& p : placed) {
      if (p.front != info.front && !p.throughHole && !otherThroughHole) continue;
      if (p.box.overlaps(info.world)) {
        collisions.push(Json::object({{"reference", p.reference},
                                      {"collidesWith", info.component->name},
                                      {"side", p.front ? "front" : "back"}}));
      }
    }
  }

  Rect boardRect;
  if (board.getOutline() != nullptr && board.getOutline()->boundingBox() != nullptr) {
    boardRect = worldRectOf(*board.getOutline()->boundingBox(), f);
  } else if (board.getBoundingBox() != nullptr) {
    boardRect = worldRectOf(*board.getBoundingBox(), f);
  }
  Json boardGrowth = boardRect.empty() ? Json() : grow(boardRect, after);
  bool fitsBoard = boardRect.empty() || (after.x1 >= boardRect.x1 && after.x2 <= boardRect.x2 &&
                                         after.y1 >= boardRect.y1 && after.y2 <= boardRect.y2);
  bool fitsArea = after.x1 >= before.x1 && after.x2 <= before.x2 && after.y1 >= before.y1 && after.y2 <= before.y2;

  return Json::object({{"coordinates", "KiCad (mm, y down)"},
                       {"footprints", static_cast<int>(placed.size())},
                       {"moved", moved},
                       {"placements", placements},
                       {"croppedArea", rectMm(after)},
                       {"originalArea", rectMm(before)},
                       {"fitsOriginalArea", fitsArea},
                       {"areaGrowth", grow(before, after)},
                       {"collisions", collisions},
                       {"fitsBoard", fitsBoard},
                       {"boardRect", boardRect.empty() ? Json() : rectMm(boardRect)},
                       {"boardGrowth", boardGrowth},
                       {"unknownReferences", unknown}});
}

namespace {

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

/// End (exclusive) of the parenthesized list starting at open (a '('), quotes respected.
size_t listEnd(const std::string& text, size_t open) {
  int depth = 0;
  bool quoted = false;
  for (size_t k = open; k < text.size(); k++) {
    char c = text[k];
    if (c == '"') quoted = !quoted;
    if (quoted) continue;
    if (c == '(') depth++;
    if (c == ')' && --depth == 0) return k + 1;
  }
  return text.size();
}

/// The token at pos (after blanks): [start, end), quotes kept.
std::pair<size_t, size_t> token(const std::string& text, size_t pos) {
  while (pos < text.size() && isSpace(text[pos])) pos++;
  size_t start = pos;
  if (pos < text.size() && text[pos] == '"') {
    pos = text.find('"', pos + 1);
    pos = pos == std::string::npos ? text.size() : pos + 1;
  } else {
    while (pos < text.size() && !isSpace(text[pos]) && text[pos] != '(' && text[pos] != ')') pos++;
  }
  return {start, pos};
}

/// Nanometres per DSN unit.
double nmPerUnit(const std::string& unit) {
  if (unit == "um") return 1e3;
  if (unit == "mm") return 1e6;
  if (unit == "cm") return 1e7;
  if (unit == "mil") return 25400;
  if (unit == "inch") return 25.4e6;
  throw std::runtime_error("unknown DSN unit '" + unit + "'");
}

/// The unit named by the first "(unit X)" in [from, to), or "" without one.
std::string unitIn(const std::string& text, size_t from, size_t to) {
  size_t k = text.find("(unit ", from);
  if (k == std::string::npos || k >= to) return "";
  auto [a, b] = token(text, k + 6);
  return text.substr(a, b - a);
}

std::string number(double v) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.4f", v);
  std::string out = buffer;
  while (!out.empty() && out.back() == '0') out.pop_back();
  if (!out.empty() && out.back() == '.') out.pop_back();
  return out == "-0" ? "0" : out;
}

}  // namespace

std::string applyZonePlacement(const std::string& dsn, const Json& model, Json& report) {
  std::map<std::string, const Json*> placed;
  for (const Json& fp : model["footprints"].items()) {
    const std::string& reference = fp["reference"].asString();
    if (reference.rfind(kZoneEdgePrefix, 0) == 0) continue;
    placed[reference] = &fp;
  }
  size_t section = dsn.find("(placement");
  if (section == std::string::npos) throw std::runtime_error("the design has no placement section");
  size_t sectionEnd = listEnd(dsn, section);
  std::string unit = unitIn(dsn, section, sectionEnd);
  if (unit.empty()) unit = unitIn(dsn, 0, section);
  if (unit.empty()) unit = "inch";  // the Specctra default
  const double scale = nmPerUnit(unit);

  std::string out;
  out.reserve(dsn.size());
  out.append(dsn, 0, section);
  int applied = 0;
  std::set<std::string> seen;
  size_t pos = section;
  for (;;) {
    size_t place = dsn.find("(place ", pos);
    if (place == std::string::npos || place >= sectionEnd) break;
    auto [refStart, refEnd] = token(dsn, place + 7);
    std::string reference = dsn.substr(refStart, refEnd - refStart);
    if (reference.size() >= 2 && reference.front() == '"') reference = reference.substr(1, reference.size() - 2);
    auto [xStart, xEnd] = token(dsn, refEnd);
    auto [yStart, yEnd] = token(dsn, xEnd);
    auto [sideStart, sideEnd] = token(dsn, yEnd);
    auto [rotStart, rotEnd] = token(dsn, sideEnd);
    auto it = placed.find(reference);
    if (it == placed.end() || xStart == xEnd || yStart == yEnd || sideStart == sideEnd || rotStart == rotEnd) {
      out.append(dsn, pos, refEnd - pos);
      pos = refEnd;
      continue;
    }
    const Json& fp = *it->second;
    bool front = fp["is_front"].asBool();
    double angle = fp["angle_deg"].asNumber();
    double rotation = std::fmod(front ? angle : angle - 180.0, 360.0);
    if (rotation < 0) rotation += 360.0;
    out.append(dsn, pos, xStart - pos);
    out += number(fp["x"].asNumber() / scale) + " " + number(-fp["y"].asNumber() / scale) + " " +
           (front ? "front" : "back") + " " + number(rotation);
    pos = rotEnd;
    applied++;
    seen.insert(reference);
  }
  out.append(dsn, pos, std::string::npos);
  Json unknown = Json::array();
  for (const auto& [reference, fp] : placed) {
    if (seen.count(reference) == 0) unknown.push(reference);
  }
  report = Json::object({{"applied", applied}, {"unit", unit}, {"unknownReferences", unknown}});
  return out;
}

ZoneRect zoneModelRect(RoutingBoard& board, const Json& model) {
  const double upm = board.communication->physicalToBoard(1.0, board::model::structure::Unit::MM);
  auto toBoard = [&](const char* key) { return model[key].asNumber() / kNmPerMm * upm; };
  return ZoneRect{toBoard("outline_xmin"), -toBoard("outline_ymax"), toBoard("outline_xmax"),
                  -toBoard("outline_ymin")};
}

}  // namespace freerouting::mcp
