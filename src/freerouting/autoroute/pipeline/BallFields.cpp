#include "freerouting/autoroute/pipeline/BallFields.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace freerouting::autoroute::pipeline {

using board::model::items::Item;
using board::model::items::Pin;
using geometry::planar::FloatPoint;

namespace {

double minimumPitch(const std::vector<FloatPoint>& centres) {
  double pitch = DBL_MAX;
  for (size_t i = 0; i < centres.size(); i++) {
    for (size_t j = i + 1; j < centres.size(); j++) {
      double d = centres[i].distance(centres[j]);
      if (d > 0 && d < pitch) {
        pitch = d;
      }
    }
  }
  return pitch;
}

}  // namespace

// --- BallFields --------------------------------------------------------------------------------

std::optional<BallFields> BallFields::of(board::facade::BasicBoard& board, double cost) {
  if (!(cost > 0)) {
    return std::nullopt;
  }
  std::vector<Field> found;
  for (int id = 1; id <= board.components.count(); id++) {
    std::optional<Field> field = fieldOf(board.getComponentPins(id));
    if (field) {
      found.push_back(*field);
    }
  }
  if (found.empty()) return std::nullopt;
  return BallFields(std::move(found), cost);
}

std::optional<BallFields::Field> BallFields::fieldOf(const std::vector<Pin*>& pins) {
  if (static_cast<int>(pins.size()) < MIN_BALLS) {
    return std::nullopt;
  }
  int layer = pins[0]->firstLayer();
  std::vector<FloatPoint> centres;
  centres.reserve(pins.size());
  for (Pin* pin : pins) {
    if (pin->firstLayer() != layer || pin->lastLayer() != layer) {
      return std::nullopt;
    }
    centres.push_back(pin->getCenter()->toFloat());
  }
  return fieldOf(centres, layer);
}

std::optional<BallFields::Field> BallFields::fieldOf(const std::vector<FloatPoint>& centres, int layer) {
  if (static_cast<int>(centres.size()) < MIN_BALLS) {
    return std::nullopt;
  }
  double pitch = minimumPitch(centres);
  if (pitch == DBL_MAX) {
    return std::nullopt;
  }
  std::vector<double> ys;
  std::vector<double> xs;
  double minX = DBL_MAX;
  double maxX = -DBL_MAX;
  double minY = DBL_MAX;
  double maxY = -DBL_MAX;
  for (const FloatPoint& c : centres) {
    ys.push_back(c.y);
    xs.push_back(c.x);
    if (c.x < minX) minX = c.x;
    if (c.x > maxX) maxX = c.x;
    if (c.y < minY) minY = c.y;
    if (c.y > maxY) maxY = c.y;
  }
  int rows = distinct(ys, pitch / 4.0);
  int columns = distinct(xs, pitch / 4.0);
  if (rows < 3 || columns < 3 || static_cast<int>(centres.size()) * 2 < rows * columns) {
    return std::nullopt;
  }
  return Field{layer, minX - pitch, minY - pitch, maxX + pitch, maxY + pitch};
}

int BallFields::distinct(std::vector<double> values, double tolerance) {
  int count = 0;
  double last = -std::numeric_limits<double>::infinity();
  std::stable_sort(values.begin(), values.end(), [](double a, double b) { return javaDoubleCompare(a, b) < 0; });
  for (double v : values) {
    if (v - last > tolerance) {
      count++;
    }
    last = v;
  }
  return count;
}

double BallFields::pathCost(int layer, double fromX, double fromY, double toX, double toY) const {
  double inside = 0;
  for (const Field& field : fields_) {
    if (field.layer == layer) {
      inside += insideLength(field, fromX, fromY, toX, toY);
    }
  }
  return inside * cost_;
}

double BallFields::insideLength(const Field& field, double fromX, double fromY, double toX, double toY) {
  double dx = toX - fromX;
  double dy = toY - fromY;
  double t[2] = {0.0, 1.0};
  if (!clip(-dx, fromX - field.x0, t) || !clip(dx, field.x1 - fromX, t) || !clip(-dy, fromY - field.y0, t) ||
      !clip(dy, field.y1 - fromY, t)) {
    return 0.0;
  }
  return t[1] > t[0] ? (t[1] - t[0]) * std::sqrt(dx * dx + dy * dy) : 0.0;
}

bool BallFields::clip(double p, double q, double t[2]) {
  if (p == 0) {
    return q >= 0;
  }
  double r = q / p;
  if (p < 0) {
    if (r > t[1]) return false;
    if (r > t[0]) t[0] = r;
  } else {
    if (r < t[0]) return false;
    if (r < t[1]) t[1] = r;
  }
  return true;
}

// --- TwoLayerBga -------------------------------------------------------------------------------

std::string TwoLayerBga::mode(const settings::RouterSettings& settings) {
  std::string mode = settings.fanout && settings.fanout->twoLayerBga ? *settings.fanout->twoLayerBga : "off";
  if (mode != "off" && mode != "no_fanout" && mode != "direct_first") {
    throw std::invalid_argument("router.fanout.two_layer_bga must be off, no_fanout or direct_first");
  }
  return mode;
}

bool TwoLayerBga::isBallGrid(const std::vector<Pin*>& pins) {
  std::optional<BallFields::Field> field = BallFields::fieldOf(pins);
  if (!field) {
    return false;
  }
  int round = 0;
  for (Pin* p : pins) {
    if (p->getPadstack() != nullptr &&
        dynamic_cast<const geometry::planar::Circle*>(p->getPadstack()->getShape(field->layer).get()) != nullptr) {
      round++;
    }
  }
  return round >= BallFields::MIN_BALLS && round * 4 >= static_cast<int>(pins.size()) * 3;
}

std::vector<std::string> TwoLayerBga::ballGridParts(board::facade::BasicBoard& board) {
  std::vector<std::string> parts;
  for (int id = 1; id <= board.components.count(); id++) {
    if (isBallGrid(board.getComponentPins(id))) {
      auto* component = board.components.get(id);
      parts.push_back(component != nullptr ? component->name : std::to_string(id));
    }
  }
  return parts;
}

std::optional<std::string> TwoLayerBga::apply(settings::RouterSettings& settings, board::facade::BasicBoard& board) {
  std::string currentMode = mode(settings);
  if (currentMode == "off" || !settings.fanout || settings.fanout->enabled != std::optional<bool>(true) ||
      settings.fanout->strategy.value_or("eager") != "eager" || board.layerStructure->signalLayerCount() != 2) {
    return std::nullopt;
  }
  std::vector<std::string> parts = ballGridParts(board);
  if (parts.empty()) {
    return std::nullopt;
  }
  if (currentMode == "no_fanout") {
    settings.fanout->enabled = false;
  } else {
    settings.fanout->strategy = "direct_first";
  }
  std::string sb = "Two signal layers and a ball grid array (";
  for (size_t i = 0; i < std::min<size_t>(5, parts.size()); i++) {
    if (i > 0) sb += ", ";
    sb += parts[i];
  }
  if (parts.size() > 5) sb += ", ...";
  sb += "): the main attempt starts ";
  sb += currentMode == "no_fanout" ? "without the fanout" : "with the direct-first fanout";
  sb += " (router.fanout.two_layer_bga=" + currentMode + ").";
  return sb;
}

// --- BallEscapeOrder ---------------------------------------------------------------------------

std::optional<int> BallEscapeOrder::getRing(int pinId) const {
  auto it = ringByPin_.find(pinId);
  return it != ringByPin_.end() ? std::optional<int>(it->second) : std::nullopt;
}

std::string BallEscapeOrder::checkMode(const std::optional<std::string>& modeArg) {
  std::string mode = modeArg.value_or("auto");
  if (mode != "auto" && mode != "off" && mode != "outer_first" && mode != "inner_first") {
    throw std::invalid_argument("router.autorouter.ball_escape_order must be auto, off, outer_first or inner_first");
  }
  return mode;
}

std::unique_ptr<BallEscapeOrder> BallEscapeOrder::of(board::facade::BasicBoard* board,
                                                     const std::optional<std::string>& modeArg) {
  std::string mode = checkMode(modeArg);
  if (mode == "auto") {
    if (board == nullptr) {
      return nullptr;
    }
    mode = board->layerStructure->signalLayerCount() == 2 ? "inner_first" : "off";
  }
  if (mode == "off" || board == nullptr) {
    return nullptr;
  }
  std::map<int, std::vector<Pin*>> byPart;
  for (Pin* pin : board->getPins()) {
    int part = pin->getComponentId();
    if (part <= 0) {
      continue;
    }
    byPart[part].push_back(pin);
  }
  std::map<int, int> rings;
  for (const auto& [part, pins] : byPart) {
    if (static_cast<int>(pins.size()) < BallFields::MIN_BALLS || !TwoLayerBga::isBallGrid(pins)) {
      continue;
    }
    std::vector<FloatPoint> centres;
    centres.reserve(pins.size());
    for (Pin* p : pins) centres.push_back(p->getCenter()->toFloat());
    std::vector<int> ring = BallEscapeOrder::rings(centres);
    for (size_t i = 0; i < pins.size(); i++) {
      rings.insert_or_assign(pins[i]->getId(), ring[i]);
    }
  }
  if (rings.empty()) return nullptr;
  return std::unique_ptr<BallEscapeOrder>(new BallEscapeOrder(std::move(rings), mode == "outer_first"));
}

std::vector<int> BallEscapeOrder::rings(const std::vector<FloatPoint>& centres) {
  double pitch = minimumPitch(centres);
  double x0 = DBL_MAX;
  double x1 = -DBL_MAX;
  double y0 = DBL_MAX;
  double y1 = -DBL_MAX;
  for (const FloatPoint& c : centres) {
    if (c.x < x0) x0 = c.x;
    if (c.x > x1) x1 = c.x;
    if (c.y < y0) y0 = c.y;
    if (c.y > y1) y1 = c.y;
  }
  std::vector<int> result(centres.size());
  for (size_t i = 0; i < centres.size(); i++) {
    const FloatPoint& c = centres[i];
    double edge = std::min(std::min(c.x - x0, x1 - c.x), std::min(c.y - y0, y1 - c.y));
    result[i] = pitch == DBL_MAX ? 0 : static_cast<int>(javaRound(edge / pitch));
  }
  return result;
}

int BallEscapeOrder::moveToFront(std::vector<Item*>& items) const {
  struct Entry {
    int ringKey;
    int position;
    Item* item;
  };
  std::vector<Entry> front;
  std::vector<Item*> rest;
  for (size_t i = 0; i < items.size(); i++) {
    Item* item = items[i];
    auto* pin = dynamic_cast<Pin*>(item);
    std::optional<int> ring = pin != nullptr ? getRing(pin->getId()) : std::nullopt;
    if (ring) {
      front.push_back(Entry{outerFirst_ ? *ring : -*ring, static_cast<int>(i), item});
    } else {
      rest.push_back(item);
    }
  }
  if (front.empty()) {
    return 0;
  }
  std::stable_sort(front.begin(), front.end(), [](const Entry& a, const Entry& b) {
    return a.ringKey != b.ringKey ? a.ringKey < b.ringKey : a.position < b.position;
  });
  items.clear();
  for (const Entry& e : front) items.push_back(e.item);
  items.insert(items.end(), rest.begin(), rest.end());
  return static_cast<int>(front.size());
}

}  // namespace freerouting::autoroute::pipeline
