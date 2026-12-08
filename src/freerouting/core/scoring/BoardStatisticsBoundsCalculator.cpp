// Port of app.freerouting.core.scoring.BoardStatisticsBoundsCalculator.
//
// Java HashSet<Integer> / HashMap<Integer, Integer> of small layer numbers iterate in ascending
// order; std::set / std::map keep that order.

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <vector>

namespace freerouting::core::scoring {

using board::facade::BasicBoard;
using board::model::items::ConductionArea;
using board::model::items::Item;
using board::model::items::Pin;
using board::model::structure::AngleRestriction;
using board::model::structure::Unit;
using geometry::planar::AreaPtr;
using geometry::planar::FloatPoint;

namespace {

struct Terminal {
  double x;
  double y;
  std::set<int> signalLayers;
  AreaPtr area;  // nullptr for pins
};

struct MstResult {
  double length;
  int bendCount;
};

struct ViaSpan {
  int firstLayer;
  int lastLayer;
};

class LayerGroups {
 public:
  void addLayers(const std::set<int>& layers) {
    std::optional<int> firstLayer;
    for (int layer : layers) {
      parent_.emplace(layer, layer);
      if (!firstLayer) {
        firstLayer = layer;
      } else {
        unite(*firstLayer, layer);
      }
    }
  }
  int count() { return static_cast<int>(roots().size()); }
  std::set<int> roots() {
    std::set<int> result;
    std::vector<int> keys;
    for (const auto& [layer, p] : parent_) keys.push_back(layer);
    for (int layer : keys) result.insert(find(layer));
    return result;
  }
  std::set<int> groupsCoveredBy(const ViaSpan& span) {
    std::set<int> result;
    std::vector<int> keys;
    for (const auto& [layer, p] : parent_) keys.push_back(layer);
    for (int layer : keys) {
      if (layer >= span.firstLayer && layer <= span.lastLayer) {
        result.insert(find(layer));
      }
    }
    return result;
  }

 private:
  int find(int layer) {
    int currentParent = parent_.at(layer);
    if (currentParent != layer) {
      currentParent = find(currentParent);
      parent_[layer] = currentParent;
    }
    return currentParent;
  }
  void unite(int firstLayer, int secondLayer) {
    int firstRoot = find(firstLayer);
    int secondRoot = find(secondLayer);
    if (firstRoot != secondRoot) {
      parent_[secondRoot] = firstRoot;
    }
  }
  std::map<int, int> parent_;
};

void addSignalLayer(BasicBoard& board, int layer, std::set<int>& signalLayers) {
  if (layer >= 0 && layer < board.layerStructure->count() &&
      board.layerStructure->layers[static_cast<size_t>(layer)].isSignal) {
    signalLayers.insert(layer);
  }
}

std::optional<Terminal> toTerminal(BasicBoard& board, Item* item) {
  std::set<int> signalLayers;
  if (auto* pin = dynamic_cast<Pin*>(item); pin != nullptr) {
    FloatPoint center = pin->getCenter()->toFloat();
    for (int layer = pin->firstLayer(); layer <= pin->lastLayer(); layer++) {
      if (pin->getShape(layer - pin->firstLayer()) != nullptr) {
        addSignalLayer(board, layer, signalLayers);
      }
    }
    return Terminal{center.x, center.y, std::move(signalLayers), nullptr};
  }
  if (auto* area = dynamic_cast<ConductionArea*>(item); area != nullptr) {
    AreaPtr areaShape = area->getArea();
    FloatPoint center = areaShape->getBorder()->centreOfGravity();
    addSignalLayer(board, area->getLayer(), signalLayers);
    return Terminal{center.x, center.y, std::move(signalLayers), areaShape};
  }
  return std::nullopt;
}

std::vector<Terminal> getTerminals(BasicBoard& board, const rules::Net& net) {
  std::vector<Terminal> result;
  for (Item* item : net.getTerminalItems()) {
    std::optional<Terminal> terminal = toTerminal(board, item);
    if (terminal && !terminal->signalLayers.empty()) {
      result.push_back(std::move(*terminal));
    }
  }
  return result;
}

double distance(const Terminal& first, const Terminal& second, AngleRestriction angleRestriction) {
  double dx = std::abs(first.x - second.x);
  double dy = std::abs(first.y - second.y);
  switch (angleRestriction) {
    case AngleRestriction::NINETY_DEGREE:
      return dx + dy;
    case AngleRestriction::FORTYFIVE_DEGREE:
      return std::max(dx, dy) + (std::sqrt(2.0) - 1) * std::min(dx, dy);
    default:
      return std::hypot(dx, dy);
  }
}

double distanceToAreas(const Terminal& pin, const std::vector<AreaPtr>& areas) {
  FloatPoint point(pin.x, pin.y);
  double result = std::numeric_limits<double>::infinity();
  for (const AreaPtr& area : areas) {
    const auto* circle = dynamic_cast<const geometry::planar::Circle*>(area.get());
    if (circle == nullptr && area->splitToConvex().empty()) {
      return 0.0;
    }
    if (area->contains(point)) {
      return 0.0;
    }
    if (circle != nullptr) {
      result = std::min(result, std::max(0.0, point.distance(circle->center->toFloat()) - circle->radius));
    } else {
      // Java checks nearestPointApprox for null; the C++ area always returns a point.
      FloatPoint nearestPoint = area->nearestPointApprox(point);
      result = std::min(result, point.distance(nearestPoint));
    }
  }
  return result;
}

MstResult calculateMst(const std::vector<Terminal>& terminals, AngleRestriction angleRestriction) {
  std::vector<const Terminal*> pins;
  std::vector<AreaPtr> areas;
  for (const Terminal& terminal : terminals) {
    if (terminal.area == nullptr) {
      pins.push_back(&terminal);
    } else {
      areas.push_back(terminal.area);
    }
  }
  int pinCount = static_cast<int>(pins.size());
  int nodeCount = pinCount + (areas.empty() ? 0 : 1);
  std::vector<bool> used(static_cast<size_t>(nodeCount), false);
  std::vector<double> distances(static_cast<size_t>(nodeCount), std::numeric_limits<double>::infinity());
  std::vector<int> parents(static_cast<size_t>(nodeCount), -1);
  distances[0] = 0.0;
  double length = 0.0;
  int bendCount = 0;
  for (int edge = 0; edge < nodeCount; edge++) {
    int current = -1;
    for (int index = 0; index < nodeCount; index++) {
      if (!used[static_cast<size_t>(index)] &&
          (current < 0 || distances[static_cast<size_t>(index)] < distances[static_cast<size_t>(current)])) {
        current = index;
      }
    }
    if (current < 0) {
      break;
    }
    used[static_cast<size_t>(current)] = true;
    int parent = parents[static_cast<size_t>(current)];
    if (parent >= 0) {
      length += distances[static_cast<size_t>(current)];
      if (current < pinCount && parent < pinCount) {
        const Terminal& from = *pins[static_cast<size_t>(parent)];
        const Terminal& to = *pins[static_cast<size_t>(current)];
        if (from.x != to.x && from.y != to.y) {
          bendCount++;
        }
      }
    }
    for (int index = 0; index < nodeCount; index++) {
      if (!used[static_cast<size_t>(index)]) {
        double d;
        if (current < pinCount && index < pinCount) {
          d = distance(*pins[static_cast<size_t>(current)], *pins[static_cast<size_t>(index)], angleRestriction);
        } else {
          // Java pins.get(Math.min(current, index)): throws if no pin exists (areas only).
          d = distanceToAreas(*pins.at(static_cast<size_t>(std::min(current, index))), areas);
        }
        if (d < distances[static_cast<size_t>(index)]) {
          distances[static_cast<size_t>(index)] = d;
          parents[static_cast<size_t>(index)] = current;
        }
      }
    }
  }
  return MstResult{length, bendCount};
}

int calculateMinimumViaCount(const rules::Net& net, const std::vector<Terminal>& terminals) {
  LayerGroups groups;
  for (const Terminal& terminal : terminals) {
    groups.addLayers(terminal.signalLayers);
  }
  if (groups.count() <= 1) {
    return 0;
  }
  const rules::ViaRule* viaRule = net.getNetClass() != nullptr ? net.getNetClass()->getViaRule().get() : nullptr;
  if (viaRule == nullptr) {
    return 0;
  }
  std::set<int> remainingGroups = groups.roots();
  std::vector<ViaSpan> spans;
  for (int index = 0; index < viaRule->viaCount(); index++) {
    const auto& viaInfo = viaRule->getVia(index);
    int firstLayer = viaInfo->getPadstack()->fromLayer();
    int lastLayer = viaInfo->getPadstack()->toLayer();
    spans.push_back(ViaSpan{std::min(firstLayer, lastLayer), std::max(firstLayer, lastLayer)});
  }
  int viaCount = 0;
  while (!remainingGroups.empty()) {
    const ViaSpan* bestSpan = nullptr;
    std::set<int> bestCoveredGroups;
    for (const ViaSpan& span : spans) {
      std::set<int> coveredGroups = groups.groupsCoveredBy(span);
      for (auto it = coveredGroups.begin(); it != coveredGroups.end();) {
        it = remainingGroups.count(*it) == 0 ? coveredGroups.erase(it) : std::next(it);
      }
      if (coveredGroups.size() > bestCoveredGroups.size()) {
        bestSpan = &span;
        bestCoveredGroups = std::move(coveredGroups);
      }
    }
    if (bestSpan == nullptr || bestCoveredGroups.empty()) {
      break;
    }
    for (int group : bestCoveredGroups) {
      remainingGroups.erase(group);
    }
    viaCount++;
  }
  return viaCount;
}

}  // namespace

BoardStatisticsBounds calculateBoardStatisticsBounds(BasicBoard& board) {
  AngleRestriction angleRestriction = board.rules->getTraceAngleRestriction();
  BoardStatisticsBounds result;
  double minTraceLength = 0.0;
  int minViaCount = 0;
  int minBendCount = 0;
  const board::state::Communication& communication = *board.communication;
  double boardUnitToMmFactor = board::model::structure::scale(1.0, communication.unit, Unit::MM) /
                               (communication.resolution > 0 ? communication.resolution : 1);
  for (int netNumber = 1; netNumber <= board.rules->nets.maxNetNumber(); netNumber++) {
    const rules::Net* net = board.rules->nets.get(netNumber);
    if (net == nullptr) {
      continue;
    }
    std::vector<Terminal> terminals = getTerminals(board, *net);
    if (terminals.size() < 2) {
      continue;
    }
    MstResult mst = calculateMst(terminals, angleRestriction);
    minTraceLength += mst.length * boardUnitToMmFactor;
    minBendCount += mst.bendCount;
    minViaCount += calculateMinimumViaCount(*net, terminals);
  }
  result.minTraceLengthMm = static_cast<float>(minTraceLength);
  result.minViaCount = minViaCount;
  result.minBendCount = minBendCount;
  return result;
}

}  // namespace freerouting::core::scoring
