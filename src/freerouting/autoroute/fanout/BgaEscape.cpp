#include "freerouting/autoroute/fanout/BgaEscape.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/Component.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Shape.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/HoleSpacing.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/ViaInfo.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numbers>
#include <tuple>

namespace freerouting::autoroute::fanout {

using board::facade::RoutingBoard;
using board::model::items::ConductionArea;
using board::model::items::Item;
using board::model::items::Pin;
using board::model::items::Via;
using board::model::structure::FixedState;
using board::model::structure::Unit;
using geometry::planar::FloatPoint;
using geometry::planar::IntBox;
using geometry::planar::IntPoint;
using geometry::planar::IntPointPtr;
using geometry::planar::PointPtr;
using logger::FRLogger;
using PinDisposition = BgaEscapeDescriptor::PinDisposition;
using BgaPinDescriptor = BgaEscapeDescriptor::BgaPinDescriptor;
using PinEscapeProposal = BgaEscapeSolver::PinEscapeProposal;

namespace {

int roundToInt(double value) { return static_cast<int>(javaRound(value)); }

double toRadians(double degrees) { return degrees / 180.0 * std::numbers::pi; }

int floorDiv(int x, int y) {
  int q = x / y;
  if ((x % y != 0) && ((x < 0) != (y < 0))) q--;
  return q;
}

}  // namespace

const char* BgaEscapeDescriptor::toString(LatticeClass latticeClass) {
  return latticeClass == LatticeClass::ORTHOGONAL_GRID ? "ORTHOGONAL_GRID" : "DEPOPULATED_CAVITY_GRID";
}

// ---------------------------------------------------------------- BgaEscapeSolver

int BgaEscapeSolver::computeGridStep(RoutingBoard& board, double pitchUm, double pitchBoardUnits) {
  double res = board.communication->getResolution(Unit::UM);
  int p = roundToInt(pitchBoardUnits);
  int minWidth = board.rules->getMinAllowedTraceHalfWidth() * 2;
  int minClearance = board.rules->clearanceMatrix.getValue(0, 0, 0, false);
  if (minClearance <= 0) minClearance = roundToInt(100.0 * res);
  int candidate = std::min(p / 8, (minWidth + minClearance) / 2);
  int deltaMin;
  if (pitchUm <= 500.0) {
    int fiveUm = static_cast<int>(std::max<int64_t>(1, javaRound(5.0 * res)));
    deltaMin = std::max(fiveUm, p / 32);
  } else {
    int tenUm = static_cast<int>(std::max<int64_t>(1, javaRound(10.0 * res)));
    deltaMin = std::max(tenUm, p / 16);
  }
  deltaMin = std::max(1, deltaMin);
  int deltaMax = std::max(deltaMin, p / 4);
  return std::clamp(candidate, deltaMin, deltaMax);
}

std::vector<PinEscapeProposal> BgaEscapeSolver::solve(RoutingBoard& board, const BgaEscapeDescriptor& bga,
                                                      const InfoLogger& infoLogger) {
  if (bga.pins.empty()) return {};
  int gridStep = computeGridStep(board, bga.pitchUm, bga.pitchBoardUnits);
  std::vector<PinEscapeProposal> proposals = executeDeterministicWavefront(bga, gridStep);
  int escapedCount = 0;
  for (const auto& proposal : proposals) {
    if (proposal.escaped) escapedCount++;
  }
  std::string msg = "BGA escape solver: generated " + std::to_string(escapedCount) + "/" +
                    std::to_string(proposals.size()) + " CPU escape proposal(s) for " + bga.component->name + ".";
  FRLogger::info(msg);
  if (infoLogger) infoLogger(msg);
  return proposals;
}

std::vector<PinEscapeProposal> BgaEscapeSolver::executeDeterministicWavefront(const BgaEscapeDescriptor& bga,
                                                                              int gridStepBoardUnits) {
  if (bga.pins.empty()) return {};
  const auto& pins = bga.pins;
  int maxRing = bga.maxRing;
  int pitch = roundToInt(bga.pitchBoardUnits);
  int pinLayer = pins[0].pin->firstLayer();
  int halfPitch = pitch / 2;
  double centerU = (bga.minX + bga.maxX) / 2.0;
  double centerV = (bga.minY + bga.maxY) / 2.0;
  std::vector<PinEscapeProposal> proposals;
  std::map<int64_t, int> cellWinners;
  for (int r = 0; r <= maxRing; r++) {
    for (size_t i = 0; i < pins.size(); i++) {
      const BgaPinDescriptor& pd = pins[i];
      if (pd.ring != r || pd.disposition == PinDisposition::PASSIVE_OBSTACLE) continue;
      if (pd.targetLayer == pinLayer && pd.disposition == PinDisposition::SIGNAL_ESCAPE) {
        proposals.push_back(PinEscapeProposal{pd, nullptr, pd.targetLayer, 0, true});
        continue;
      }
      int pinU = roundToInt(pd.localU);
      int pinV = roundToInt(pd.localV);
      int bestCost = 999999;
      IntPointPtr bestVia;
      int64_t bestCell = -1;
      int qU = pd.localU >= centerU ? 1 : -1;
      int qV = pd.localV >= centerV ? 1 : -1;
      int dX[4];
      int dY[4];
      if (pd.breakoutSector == 0 || pd.breakoutSector == 2) {
        int xs[4] = {qU * halfPitch, qU * halfPitch, -qU * halfPitch, -qU * halfPitch};
        int ys[4] = {qV * halfPitch, -qV * halfPitch, qV * halfPitch, -qV * halfPitch};
        std::copy(xs, xs + 4, dX);
        std::copy(ys, ys + 4, dY);
      } else {
        int xs[4] = {qU * halfPitch, -qU * halfPitch, qU * halfPitch, -qU * halfPitch};
        int ys[4] = {qV * halfPitch, qV * halfPitch, -qV * halfPitch, -qV * halfPitch};
        std::copy(xs, xs + 4, dX);
        std::copy(ys, ys + 4, dY);
      }
      const int siteCosts[4] = {1000, 1500, 1500, 2500};
      int cellStep = std::max(1, gridStepBoardUnits * 2);
      for (int s = 0; s < 4; s++) {
        int vx = pinU + dX[s];
        int vy = pinV + dY[s];
        int scost = siteCosts[s];
        if (pd.disposition == PinDisposition::PLANE_DROP) scost /= 2;
        int64_t cellKey = (static_cast<int64_t>(floorDiv(vx, cellStep)) << 32) |
                          (static_cast<int64_t>(floorDiv(vy, cellStep)) & 0xFFFFFFFFLL);
        if (cellWinners.count(cellKey) == 0 && scost < bestCost) {
          bestCost = scost;
          bestVia = IntPoint::make(vx, vy);
          bestCell = cellKey;
        }
      }
      if (bestVia != nullptr && bestCell != -1) {
        cellWinners[bestCell] = static_cast<int>(i);
        proposals.push_back(PinEscapeProposal{pd, bestVia, pd.targetLayer, bestCost, true});
      } else {
        proposals.push_back(PinEscapeProposal{pd, nullptr, pd.targetLayer, 999999, false});
      }
    }
  }
  return proposals;
}

// ---------------------------------------------------------------- BgaFootprintDetector

namespace {

int countDistinct(std::vector<double> values, double tolerance) {
  if (values.empty()) return 0;
  std::sort(values.begin(), values.end());
  int count = 1;
  double current = values[0];
  for (size_t i = 1; i < values.size(); i++) {
    if (values[i] - current > tolerance) {
      count++;
      current = values[i];
    }
  }
  return count;
}

std::string pinNameWithoutPadSuffix(const std::optional<std::string>& padName) {
  if (!padName) return "";
  size_t suffix = padName->find('@');
  return suffix != std::string::npos && suffix > 0 ? padName->substr(0, suffix) : *padName;
}

}  // namespace

std::vector<BgaEscapeDescriptor> BgaFootprintDetector::detect(RoutingBoard& board,
                                                              const settings::RouterSettings* settings,
                                                              const InfoLogger& infoLogger) {
  int minPins = 9;
  if (settings != nullptr && settings->fanout && settings->fanout->bgaEscapeMinPins) {
    minPins = std::max(9, *settings->fanout->bgaEscapeMinPins);
  }
  std::map<int, std::vector<Pin*>> smdPinsByComp;
  for (Pin* pin : board.getSmdPins()) {
    int compId = pin->getComponentId();
    if (compId <= 0) continue;
    smdPinsByComp[compId].push_back(pin);
  }
  std::vector<BgaEscapeDescriptor> result;
  for (int compId = 1; compId <= board.components.count(); compId++) {
    auto* comp = board.components.get(compId);
    if (comp == nullptr) continue;
    auto found = smdPinsByComp.find(compId);
    std::vector<Pin*> pins = onePadPerPin(found != smdPinsByComp.end() ? &found->second : nullptr);
    if (static_cast<int>(pins.size()) < minPins) continue;
    int unescapedCount = 0;
    for (Pin* p : pins) {
      if (p->netCount() > 0 && !p->hasIgnoredNets() && p->getNormalContacts().empty()) unescapedCount++;
    }
    if (unescapedCount == 0) continue;  // already fully fanned out / escaped
    auto descriptor = analyzeComponent(board, *comp, pins, settings);
    if (descriptor) {
      char pitch[64];
      std::snprintf(pitch, sizeof(pitch), "%.2f", descriptor->pitchUm);
      std::string msg = "BGA detector: identified component '" + comp->name + "' (" + std::to_string(pins.size()) +
                        " pins, pitch=" + pitch + " um, lattice=" +
                        BgaEscapeDescriptor::toString(descriptor->latticeClass) +
                        ", rings=" + std::to_string(descriptor->maxRing + 1) + ")";
      result.push_back(std::move(*descriptor));
      FRLogger::info(msg);
      if (infoLogger) infoLogger(msg);
    }
  }
  if (result.empty() && !smdPinsByComp.empty()) {
    std::string msg = "BGA detector: evaluated " + std::to_string(smdPinsByComp.size()) +
                      " SMD component(s); none met the BGA area-array threshold (minPins=" + std::to_string(minPins) +
                      ").";
    FRLogger::info(msg);
    if (infoLogger) infoLogger(msg);
  }
  return result;
}

std::optional<BgaEscapeDescriptor> BgaFootprintDetector::analyzeComponent(RoutingBoard& board,
                                                                          board::model::structure::Component& comp,
                                                                          const std::vector<Pin*>& pins,
                                                                          const settings::RouterSettings* settings) {
  if (pins.empty() || !hasUniformBallPads(pins)) return std::nullopt;
  double sumX = 0;
  double sumY = 0;
  for (Pin* p : pins) {
    FloatPoint c = p->getCenter()->toFloat();
    sumX += c.x;
    sumY += c.y;
  }
  double centroidX = sumX / static_cast<double>(pins.size());
  double centroidY = sumY / static_cast<double>(pins.size());
  double rotDeg = comp.getRotationInDegree();
  double rad = toRadians(-rotDeg);
  double cos = std::cos(rad);
  double sin = std::sin(rad);
  struct LocalPoint {
    Pin* pin;
    double u;
    double v;
  };
  std::vector<LocalPoint> localPoints;
  double minU = std::numeric_limits<double>::max();
  double maxU = -std::numeric_limits<double>::max();
  double minV = std::numeric_limits<double>::max();
  double maxV = -std::numeric_limits<double>::max();
  for (Pin* p : pins) {
    FloatPoint c = p->getCenter()->toFloat();
    double dx = c.x - centroidX;
    double dy = c.y - centroidY;
    double u = dx * cos - dy * sin;
    double v = dx * sin + dy * cos;
    minU = std::min(minU, u);
    maxU = std::max(maxU, u);
    minV = std::min(minV, v);
    maxV = std::max(maxV, v);
    localPoints.push_back({p, u, v});
  }
  double minPitch = std::numeric_limits<double>::max();
  for (size_t i = 0; i < localPoints.size(); i++) {
    for (size_t j = i + 1; j < localPoints.size(); j++) {
      double du = std::abs(localPoints[i].u - localPoints[j].u);
      double dv = std::abs(localPoints[i].v - localPoints[j].v);
      double dist = std::hypot(du, dv);
      if (dist > 1.0 && dist < minPitch) minPitch = dist;
    }
  }
  if (minPitch == std::numeric_limits<double>::max() || minPitch <= 0) return std::nullopt;
  double resolution = board.communication->getResolution(Unit::UM);
  double pitchUm = minPitch / resolution;
  if (pitchUm > 1270.0) return std::nullopt;
  double pitchTol = minPitch * 0.35;
  std::vector<double> uCoords;
  std::vector<double> vCoords;
  for (const auto& lp : localPoints) {
    uCoords.push_back(lp.u);
    vCoords.push_back(lp.v);
  }
  int cols = countDistinct(uCoords, pitchTol);
  int rows = countDistinct(vCoords, pitchTol);
  if (rows < 3 || cols < 3) return std::nullopt;
  int pinCount = static_cast<int>(pins.size());
  int perimeterSlots = std::max(1, 2 * (rows + cols - 2));
  int interiorCount = std::max(0, pinCount - perimeterSlots);
  double interiorRatio = static_cast<double>(interiorCount) / static_cast<double>(pinCount);
  if (interiorRatio < 0.20 && pinCount < rows * cols * 0.5) return std::nullopt;
  auto lattice = BgaEscapeDescriptor::LatticeClass::ORTHOGONAL_GRID;
  if (pinCount < rows * cols * 0.85) lattice = BgaEscapeDescriptor::LatticeClass::DEPOPULATED_CAVITY_GRID;
  int pinLayer = pins[0]->firstLayer();
  int minBx = INT_MAX;
  int maxBx = INT_MIN;
  int minBy = INT_MAX;
  int maxBy = INT_MIN;
  for (Pin* p : pins) {
    PointPtr pt = p->getCenter();
    if (pt != nullptr) {
      IntPointPtr ip = pt->toFloat().round();
      minBx = std::min(minBx, ip->x);
      maxBx = std::max(maxBx, ip->x);
      minBy = std::min(minBy, ip->y);
      maxBy = std::max(maxBy, ip->y);
    }
  }
  IntBox bgaBox(minBx, minBy, maxBx, maxBy);
  std::set<int> pouredLayers;
  std::vector<ConductionArea*> conductionAreas = board.getConductionAreas();
  for (ConductionArea* ca : conductionAreas) {
    int l = ca->getLayer();
    if (l != pinLayer && ca->getArea() != nullptr) {
      auto caBox = ca->boundingBox();
      if (caBox != nullptr && caBox->intersects(bgaBox)) {
        auto intersection = caBox->intersection(bgaBox);
        double interArea = static_cast<double>(intersection->ur->x - intersection->ll->x) *
                           (intersection->ur->y - intersection->ll->y);
        double bgaArea = static_cast<double>(bgaBox.ur->x - bgaBox.ll->x) * (bgaBox.ur->y - bgaBox.ll->y);
        if (caBox->contains(bgaBox) || (bgaArea > 0 && interArea / bgaArea >= 0.5)) pouredLayers.insert(l);
      }
    }
  }
  std::vector<int> signalLayers;
  auto considerLayer = [&](int l) {
    bool layerActive = settings == nullptr || l >= settings->getLayerCount() || settings->getLayerActive(l);
    if (board.layerStructure->layers[static_cast<size_t>(l)].isSignal && layerActive && pouredLayers.count(l) == 0) {
      signalLayers.push_back(l);
    }
  };
  if (pinLayer == 0) {
    for (int l = 0; l < board.getLayerCount(); l++) considerLayer(l);
  } else {
    for (int l = board.getLayerCount() - 1; l >= 0; l--) considerLayer(l);
  }
  if (signalLayers.empty()) signalLayers.push_back(pinLayer);
  auto sampleShape = pins[0]->getShape(0);
  double padRadius = sampleShape != nullptr ? sampleShape->smallestRadius() : minPitch * 0.25;
  double padDiameter = 2.0 * padRadius;
  double padGap = minPitch - padDiameter;
  rules::NetClass* defaultNc = board.rules->getDefaultNetClass();
  int traceWidth = defaultNc != nullptr ? defaultNc->getTraceHalfWidth(pinLayer) * 2
                                        : board.rules->getMinAllowedTraceHalfWidth() * 2;
  int clearance = board.rules->clearanceMatrix.getValue(0, 0, pinLayer, false);
  bool surfaceChannelsFit = padGap >= traceWidth + 2 * clearance;
  std::map<int, std::vector<ConductionArea*>> conductionAreasByNet;
  for (ConductionArea* ca : conductionAreas) {
    if (ca->getArea() != nullptr) {
      auto caBox = ca->boundingBox();
      if (caBox != nullptr && caBox->intersects(bgaBox)) {
        for (int n = 0; n < ca->netCount(); n++) {
          int netNum = ca->getNetNumber(n);
          if (netNum > 0) conductionAreasByNet[netNum].push_back(ca);
        }
      }
    }
  }
  int maxRing = 0;
  std::vector<BgaPinDescriptor> pinDescriptors;
  std::stable_sort(localPoints.begin(), localPoints.end(), [](const LocalPoint& a, const LocalPoint& b) {
    int byV = javaDoubleCompare(a.v, b.v);
    if (byV != 0) return byV < 0;
    return javaDoubleCompare(a.u, b.u) < 0;
  });
  double centerU = (minU + maxU) / 2.0;
  double centerV = (minV + maxV) / 2.0;
  for (size_t i = 0; i < localPoints.size(); i++) {
    const LocalPoint& lp = localPoints[i];
    Pin* pin = lp.pin;
    double distLeft = std::abs(lp.u - minU);
    double distRight = std::abs(maxU - lp.u);
    double distBottom = std::abs(lp.v - minV);
    double distTop = std::abs(maxV - lp.v);
    double minEdgeDist = std::min(std::min(distLeft, distRight), std::min(distBottom, distTop));
    int ring = roundToInt(minEdgeDist / minPitch);
    maxRing = std::max(maxRing, ring);
    PinDisposition disposition = PinDisposition::SIGNAL_ESCAPE;
    int planeTargetLayer = -1;
    int netNo = pin->netCount() > 0 ? pin->getNetNumber(0) : 0;
    if (netNo <= 0 || pin->hasIgnoredNets()) {
      disposition = PinDisposition::PASSIVE_OBSTACLE;
    } else {
      auto netAreas = conductionAreasByNet.find(netNo);
      PointPtr pinCenter = pin->getCenter();
      if (netAreas != conductionAreasByNet.end() && pinCenter != nullptr) {
        FloatPoint fp = pinCenter->toFloat();
        int bestDist = INT_MAX;
        for (ConductionArea* ca : netAreas->second) {
          if (ca->getArea()->contains(fp)) {
            int caLayer = ca->getLayer();
            int layerDist = caLayer == pinLayer ? INT_MAX - 1 : std::abs(caLayer - pinLayer);
            if (layerDist < bestDist) {
              bestDist = layerDist;
              planeTargetLayer = caLayer;
            }
          }
        }
      }
      if (planeTargetLayer >= 0) disposition = PinDisposition::PLANE_DROP;
    }
    double deltaU = lp.u - centerU;
    double deltaV = lp.v - centerV;
    int sector;
    if (std::abs(deltaU) > std::abs(deltaV)) {
      sector = deltaU >= 0 ? 0 : 2;  // East (0), West (2)
    } else {
      sector = deltaV >= 0 ? 1 : 3;  // North (1), South (3)
    }
    int signalLayerCount = static_cast<int>(signalLayers.size());
    int targetLayer;
    if (disposition == PinDisposition::PLANE_DROP) {
      targetLayer = planeTargetLayer;
    } else if (surfaceChannelsFit) {
      targetLayer = (ring == 0 || ring == 1)
                        ? pinLayer
                        : signalLayers[static_cast<size_t>(std::min(ring - 1, signalLayerCount - 1))];
    } else {
      targetLayer =
          ring == 0 ? pinLayer : signalLayers[static_cast<size_t>(std::min(ring, signalLayerCount - 1))];
    }
    pinDescriptors.push_back(BgaPinDescriptor{pin, lp.u, lp.v, ring, static_cast<int>(i), disposition, netNo,
                                              pin->clearanceClassIndex(), targetLayer, sector});
  }
  return BgaEscapeDescriptor{&comp, rotDeg, pitchUm, minPitch, lattice, std::move(pinDescriptors),
                             minU,  maxU,   minV,    maxV,     maxRing};
}

std::vector<Pin*> BgaFootprintDetector::onePadPerPin(const std::vector<Pin*>* pads) {
  if (pads == nullptr) return {};
  // LinkedHashMap by pin name: first insertion order, the pad with the smallest pin index kept.
  std::vector<std::pair<std::string, Pin*>> firstPadOfPin;
  for (Pin* pad : *pads) {
    std::string key = pinNameWithoutPadSuffix(pad->name());
    auto it = std::find_if(firstPadOfPin.begin(), firstPadOfPin.end(),
                           [&key](const auto& entry) { return entry.first == key; });
    if (it == firstPadOfPin.end()) {
      firstPadOfPin.emplace_back(key, pad);
    } else if (pad->getPinIndex() < it->second->getPinIndex()) {
      it->second = pad;
    }
  }
  std::vector<Pin*> result;
  for (const auto& entry : firstPadOfPin) result.push_back(entry.second);
  return result;
}

bool BgaFootprintDetector::hasUniformBallPads(const std::vector<Pin*>& pins) {
  std::vector<std::pair<core::library::Padstack*, int>> pinsByPadstack;  // LinkedHashMap order
  std::map<core::library::Padstack*, Pin*> samplePin;
  for (Pin* pin : pins) {
    core::library::Padstack* padstack = pin->getPadstack();
    if (padstack == nullptr) return false;
    auto it = std::find_if(pinsByPadstack.begin(), pinsByPadstack.end(),
                           [padstack](const auto& entry) { return entry.first == padstack; });
    if (it == pinsByPadstack.end()) {
      pinsByPadstack.emplace_back(padstack, 1);
    } else {
      it->second++;
    }
    samplePin.emplace(padstack, pin);
  }
  core::library::Padstack* common = nullptr;
  int commonCount = 0;
  for (const auto& [padstack, count] : pinsByPadstack) {
    if (count > commonCount) {
      common = padstack;
      commonCount = count;
    }
  }
  if (common == nullptr || commonCount < MIN_COMMON_PADSTACK_SHARE * static_cast<double>(pins.size())) return false;
  auto padShape = common->getShape(samplePin[common]->firstLayer());
  if (padShape == nullptr) return false;
  auto box = padShape->boundingBox();
  double shortSide = std::min(box->width(), box->height());
  double longSide = std::max(box->width(), box->height());
  return shortSide > 0 && longSide <= MAX_BALL_PAD_ASPECT_RATIO * shortSide;
}

// ---------------------------------------------------------------- BgaEscapeCommitter

namespace {

IntPointPtr toGlobalPoint(const PointPtr& pinCenter, double localPinU, double localPinV, double targetU,
                          double targetV, double cos, double sin) {
  double dLocalU = targetU - localPinU;
  double dLocalV = targetV - localPinV;
  double dGlobalX = dLocalU * cos - dLocalV * sin;
  double dGlobalY = dLocalU * sin + dLocalV * cos;
  FloatPoint center = pinCenter->toFloat();
  return IntPoint::make(roundToInt(center.x + dGlobalX), roundToInt(center.y + dGlobalY));
}

IntPointPtr interpolatePoint(const PointPtr& from, const PointPtr& to, double ratio) {
  FloatPoint f1 = from->toFloat();
  FloatPoint f2 = to->toFloat();
  double clampedRatio = std::clamp(ratio, 0.0, 1.0);
  double rx = f1.x + (f2.x - f1.x) * clampedRatio;
  double ry = f1.y + (f2.y - f1.y) * clampedRatio;
  return IntPoint::make(roundToInt(rx), roundToInt(ry));
}

double getDistToPerimeter(const BgaPinDescriptor& pd, int sector, const BgaEscapeDescriptor& bga) {
  if (sector == 0) return std::max(0.0, bga.maxX - pd.localU);
  if (sector == 1) return std::max(0.0, bga.maxY - pd.localV);
  if (sector == 2) return std::max(0.0, pd.localU - bga.minX);
  return std::max(0.0, pd.localV - bga.minY);
}

double distance(const PointPtr& a, const PointPtr& b) { return a->toFloat().distance(b->toFloat()); }

bool checkViaClearance(RoutingBoard& board, core::library::Padstack* viaPadstack, const IntPointPtr& globalViaCenter,
                       int netNo, const std::vector<int>& netNumbers, int viaClClass) {
  if (!rules::HoleSpacing::clear(&board, viaPadstack, *globalViaCenter)) return false;
  for (int l = viaPadstack->fromLayer(); l <= viaPadstack->toLayer(); l++) {
    auto shape = viaPadstack->getShape(l);
    if (shape == nullptr) continue;
    auto translated = geometry::planar::as<geometry::planar::ConvexShape>(
        shape->translateBy(*globalViaCenter->differenceBy(*geometry::planar::Point::ZERO())));
    geometry::planar::TileShapePtr viaTile = geometry::planar::as<geometry::planar::TileShape>(translated);
    if (viaTile == nullptr) viaTile = translated->boundingOctagon();
    for (Item* it : board.overlappingItems(*viaTile, l)) {
      if (dynamic_cast<Pin*>(it) != nullptr) return false;
    }
    for (Item* obs : board.overlappingItemsWithClearance(*viaTile, l, netNumbers, viaClClass)) {
      if (dynamic_cast<Pin*>(obs) != nullptr) return false;
      if (!obs->isDrillable(netNo)) return false;
    }
  }
  return true;
}

struct ResolvedVia {
  core::library::Padstack* padstack;
  int clearanceClassIdx;
};

bool coversSpan(const core::library::Padstack* ps, int lowL, int highL) {
  return ps != nullptr && ps->fromLayer() <= lowL && ps->toLayer() >= highL;
}

std::optional<ResolvedVia> resolveVia(RoutingBoard& board, int fromLayer, int toLayer, rules::NetClass* nc,
                                      int defaultViaClClass) {
  int lowL = std::min(fromLayer, toLayer);
  int highL = std::max(fromLayer, toLayer);
  auto exactSpan = [lowL, highL](const core::library::Padstack* ps) {
    return ps != nullptr && ps->fromLayer() == lowL && ps->toLayer() == highL;
  };
  if (nc != nullptr && nc->getViaRule() != nullptr) {
    const auto& vr = nc->getViaRule();
    for (int i = 0; i < vr->viaCount(); i++) {
      const auto& vi = vr->getVia(i);
      if (vi != nullptr && exactSpan(vi->getPadstack())) return ResolvedVia{vi->getPadstack(), vi->getClearanceClassIndex()};
    }
  }
  auto& viaInfos = board.rules->viaInfos;
  for (int i = 0; i < viaInfos.count(); i++) {
    const auto& vi = viaInfos.get(i);
    if (vi != nullptr && exactSpan(vi->getPadstack())) return ResolvedVia{vi->getPadstack(), vi->getClearanceClassIndex()};
  }
  rules::NetClass* defaultNc = board.rules->getDefaultNetClass();
  if (defaultNc != nullptr && defaultNc->getViaRule() != nullptr) {
    const auto& vr = defaultNc->getViaRule();
    for (int i = 0; i < vr->viaCount(); i++) {
      const auto& vi = vr->getVia(i);
      if (vi != nullptr && coversSpan(vi->getPadstack(), lowL, highL)) {
        return ResolvedVia{vi->getPadstack(), vi->getClearanceClassIndex()};
      }
    }
  }
  for (int i = 0; i < viaInfos.count(); i++) {
    const auto& vi = viaInfos.get(i);
    if (vi != nullptr && coversSpan(vi->getPadstack(), lowL, highL)) {
      return ResolvedVia{vi->getPadstack(), vi->getClearanceClassIndex()};
    }
  }
  if (board.library != nullptr && board.library->padstacks != nullptr && board.library->padstacks->count() > 0) {
    core::library::Padstack* ps = board.library->padstacks->get(1);
    if (coversSpan(ps, lowL, highL)) return ResolvedVia{ps, defaultViaClClass};
  }
  return std::nullopt;
}

PointPtr asPoint(const IntPointPtr& p) { return p; }

}  // namespace

BgaEscapeCommitter::CommitResult BgaEscapeCommitter::commit(RoutingBoard& board, const BgaEscapeDescriptor& bga,
                                                            const std::vector<PinEscapeProposal>& proposals) {
  if (proposals.empty()) return {};
  int attempted = 0;
  int committed = 0;
  int viasInserted = 0;
  int tracesInserted = 0;
  int drcRejections = 0;
  double rad = toRadians(bga.rotationDeg);
  double cos = std::cos(rad);
  double sin = std::sin(rad);
  std::map<std::tuple<int, int, int>, Via*> placedPlaneVias;
  std::set<std::pair<int, int>> committedViaLocations;
  std::set<Pin*> committedPins;
  std::set<Pin*> connectedBefore;
  std::vector<Pin*> needingEscape;  // LinkedHashSet
  for (const auto& proposal : proposals) {
    Pin* pin = proposal.pinDescriptor.pin;
    if (pin == nullptr) continue;
    if (pin->getNormalContacts().empty()) {
      if (std::find(needingEscape.begin(), needingEscape.end(), pin) == needingEscape.end()) {
        needingEscape.push_back(pin);
      }
    } else {
      connectedBefore.insert(pin);
    }
  }
  board.generateSnapshot();
  const auto userFixed = FixedState::USER_FIXED;
  for (const auto& proposal : proposals) {
    if (!proposal.escaped) continue;
    const BgaPinDescriptor& pd = proposal.pinDescriptor;
    Pin* pin = pd.pin;
    if (pin == nullptr || committedPins.count(pin) > 0) continue;
    if (connectedBefore.count(pin) > 0) continue;  // connected before the escapes: no escape
    if (!pin->getNormalContacts().empty()) {
      committedPins.insert(pin);
      continue;  // connected by the escape of another pin
    }
    attempted++;
    PointPtr pinCenter = pin->getCenter();
    if (pinCenter == nullptr) {
      drcRejections++;
      continue;
    }
    int netNo = pd.netNo;
    std::vector<int> netNumbers = netNo > 0 ? std::vector<int>{netNo} : std::vector<int>{};
    int pinLayer = pin->firstLayer();
    int targetLayer = pd.targetLayer;
    int sector = pd.breakoutSector;
    int ring = pd.ring;
    rules::Net* net = netNo > 0 ? board.rules->nets.get(netNo) : nullptr;
    rules::NetClass* nc = net != nullptr ? net->getNetClass() : nullptr;
    int traceHalfWidthPin = nc != nullptr ? nc->getTraceHalfWidth(pinLayer) : board.rules->getMinAllowedTraceHalfWidth();
    int traceHalfWidthTarget =
        nc != nullptr ? nc->getTraceHalfWidth(targetLayer) : board.rules->getMinAllowedTraceHalfWidth();
    using ItemClass = rules::DefaultItemClearanceClasses::ItemClass;
    int traceClClass = nc != nullptr ? nc->defaultItemClearanceClasses.get(ItemClass::TRACE) : pd.clearanceClassIdx;
    int viaClClass = nc != nullptr ? nc->defaultItemClearanceClasses.get(ItemClass::VIA) : pd.clearanceClassIdx;
    double exitMargin = bga.pitchBoardUnits * 1.5;
    double p = bga.pitchBoardUnits;
    double minPerimeterClearance = p * 0.25;
    double safetyMargin = std::max(1.0, std::min(10.0, traceHalfWidthPin * 0.1));
    if (ring == 0 && targetLayer == pinLayer && pd.disposition == PinDisposition::SIGNAL_ESCAPE) {
      double localExitU = pd.localU;
      double localExitV = pd.localV;
      if (sector == 0) {
        localExitU = bga.maxX + exitMargin;
      } else if (sector == 1) {
        localExitV = bga.maxY + exitMargin;
      } else if (sector == 2) {
        localExitU = bga.minX - exitMargin;
      } else {
        localExitV = bga.minY - exitMargin;
      }
      IntPointPtr globalExit = toGlobalPoint(pinCenter, pd.localU, pd.localV, localExitU, localExitV, cos, sin);
      double maxAllowed = board.checkTraceSegment(pinCenter, globalExit, pinLayer, netNumbers, traceHalfWidthPin,
                                                  traceClClass, false);
      double fullDist = distance(pinCenter, globalExit);
      if (maxAllowed < fullDist) {
        double distToPerimeter = getDistToPerimeter(pd, sector, bga);
        if (maxAllowed >= distToPerimeter + minPerimeterClearance) {
          double safeLen = std::max(distToPerimeter + minPerimeterClearance, maxAllowed - safetyMargin);
          globalExit = interpolatePoint(pinCenter, globalExit, safeLen / fullDist);
        } else {
          drcRejections++;
          continue;
        }
      }
      board.insertTrace(std::vector<PointPtr>{pinCenter, asPoint(globalExit)}, pinLayer, traceHalfWidthPin,
                        netNumbers, traceClClass, userFixed);
      if (pin->getNormalContacts().empty()) {
        drcRejections++;
        continue;
      }
      tracesInserted++;
      committed++;
      committedPins.insert(pin);
      continue;
    }
    if (ring == 1 && targetLayer == pinLayer && pd.disposition == PinDisposition::SIGNAL_ESCAPE) {
      double centerU = (bga.minX + bga.maxX) / 2.0;
      double centerV = (bga.minY + bga.maxY) / 2.0;
      double sgnU = pd.localU >= centerU ? 1.0 : -1.0;
      double sgnV = pd.localV >= centerV ? 1.0 : -1.0;
      double localJogU;
      double localJogV;
      double localExitU;
      double localExitV;
      if (sector == 0) {  // East
        localJogU = pd.localU + p / 2.0;
        localJogV = pd.localV + sgnV * (p / 2.0);
        localExitU = bga.maxX + exitMargin;
        localExitV = localJogV;
      } else if (sector == 1) {  // North
        localJogU = pd.localU + sgnU * (p / 2.0);
        localJogV = pd.localV + p / 2.0;
        localExitU = localJogU;
        localExitV = bga.maxY + exitMargin;
      } else if (sector == 2) {  // West
        localJogU = pd.localU - p / 2.0;
        localJogV = pd.localV + sgnV * (p / 2.0);
        localExitU = bga.minX - exitMargin;
        localExitV = localJogV;
      } else {  // South
        localJogU = pd.localU + sgnU * (p / 2.0);
        localJogV = pd.localV - p / 2.0;
        localExitU = localJogU;
        localExitV = bga.minY - exitMargin;
      }
      IntPointPtr globalJog = toGlobalPoint(pinCenter, pd.localU, pd.localV, localJogU, localJogV, cos, sin);
      IntPointPtr globalExit = toGlobalPoint(pinCenter, pd.localU, pd.localV, localExitU, localExitV, cos, sin);
      double maxAllowed1 =
          board.checkTraceSegment(pinCenter, globalJog, pinLayer, netNumbers, traceHalfWidthPin, traceClClass, false);
      if (maxAllowed1 < distance(pinCenter, globalJog)) {
        drcRejections++;
        continue;
      }
      double maxAllowed2 =
          board.checkTraceSegment(globalJog, globalExit, pinLayer, netNumbers, traceHalfWidthPin, traceClClass, false);
      double dist2 = distance(globalJog, globalExit);
      if (maxAllowed2 < dist2) {
        double distToPerimeter = std::max(0.0, getDistToPerimeter(pd, sector, bga) - p / 2.0);
        if (maxAllowed2 >= distToPerimeter + minPerimeterClearance) {
          double safeLen = std::max(distToPerimeter + minPerimeterClearance, maxAllowed2 - safetyMargin);
          globalExit = interpolatePoint(globalJog, globalExit, safeLen / dist2);
        } else {
          drcRejections++;
          continue;
        }
      }
      board.insertTrace(std::vector<PointPtr>{pinCenter, asPoint(globalJog), asPoint(globalExit)}, pinLayer,
                        traceHalfWidthPin, netNumbers, traceClClass, userFixed);
      if (pin->getNormalContacts().empty()) {
        drcRejections++;
        continue;
      }
      tracesInserted++;
      committed++;
      committedPins.insert(pin);
      continue;
    }
    auto resolvedVia = resolveVia(board, pinLayer, targetLayer, nc, viaClClass);
    if (!resolvedVia) {
      FRLogger::warn("BGA escape committer: no suitable via padstack configured on board for net " +
                     std::to_string(netNo) + " (pinLayer " + std::to_string(pinLayer) + " to targetLayer " +
                     std::to_string(targetLayer) + ")");
      drcRejections++;
      continue;
    }
    core::library::Padstack* viaPadstack = resolvedVia->padstack;
    int effectiveViaClClass = resolvedVia->clearanceClassIdx;
    int pinU = roundToInt(pd.localU);
    int pinV = roundToInt(pd.localV);
    int halfPitch = roundToInt(p / 2.0);
    double centerU = (bga.minX + bga.maxX) / 2.0;
    double centerV = (bga.minY + bga.maxY) / 2.0;
    int qU = pd.localU >= centerU ? 1 : -1;
    int qV = pd.localV >= centerV ? 1 : -1;
    int dX[4];
    int dY[4];
    if (sector == 0 || sector == 2) {
      int xs[4] = {qU * halfPitch, qU * halfPitch, -qU * halfPitch, -qU * halfPitch};
      int ys[4] = {qV * halfPitch, -qV * halfPitch, qV * halfPitch, -qV * halfPitch};
      std::copy(xs, xs + 4, dX);
      std::copy(ys, ys + 4, dY);
    } else {
      int xs[4] = {qU * halfPitch, -qU * halfPitch, qU * halfPitch, -qU * halfPitch};
      int ys[4] = {qV * halfPitch, qV * halfPitch, -qV * halfPitch, -qV * halfPitch};
      std::copy(xs, xs + 4, dX);
      std::copy(ys, ys + 4, dY);
    }
    bool candidateCommitted = false;
    for (int s = 0; s < 4; s++) {
      int viaU = pinU + dX[s];
      int viaV = pinV + dY[s];
      IntPointPtr globalViaCenter = toGlobalPoint(pinCenter, pd.localU, pd.localV, viaU, viaV, cos, sin);
      auto viaKey = std::make_tuple(globalViaCenter->x, globalViaCenter->y, netNo);
      std::pair<int, int> viaLocation{globalViaCenter->x, globalViaCenter->y};
      bool isPlaneDrop = pd.disposition == PinDisposition::PLANE_DROP;
      bool viaAlreadyPlaced = isPlaneDrop && placedPlaneVias.count(viaKey) > 0;
      if (!viaAlreadyPlaced) {
        if (committedViaLocations.count(viaLocation) > 0) continue;  // collides with a committed via site
        if (!checkViaClearance(board, viaPadstack, globalViaCenter, netNo, netNumbers, effectiveViaClClass)) {
          continue;  // clearance or hole spacing violation
        }
      }
      double maxAllowedDogbone = board.checkTraceSegment(pinCenter, globalViaCenter, pinLayer, netNumbers,
                                                         traceHalfWidthPin, traceClClass, false);
      if (maxAllowedDogbone < distance(pinCenter, globalViaCenter)) continue;  // dogbone obstructed
      IntPointPtr globalCorridor;
      IntPointPtr globalBreakoutExit;
      if (!isPlaneDrop) {
        int corridorU;
        int corridorV;
        int exitU;
        int exitV;
        if (sector == 0) {
          int step = std::abs(pinV - viaV);
          corridorU = viaU + step;
          corridorV = pinV;
          exitU = roundToInt(bga.maxX + exitMargin);
          exitV = pinV;
        } else if (sector == 2) {
          int step = std::abs(pinV - viaV);
          corridorU = viaU - step;
          corridorV = pinV;
          exitU = roundToInt(bga.minX - exitMargin);
          exitV = pinV;
        } else if (sector == 1) {
          int step = std::abs(pinU - viaU);
          corridorU = pinU;
          corridorV = viaV + step;
          exitU = pinU;
          exitV = roundToInt(bga.maxY + exitMargin);
        } else {
          int step = std::abs(pinU - viaU);
          corridorU = pinU;
          corridorV = viaV - step;
          exitU = pinU;
          exitV = roundToInt(bga.minY - exitMargin);
        }
        globalCorridor = toGlobalPoint(pinCenter, pd.localU, pd.localV, corridorU, corridorV, cos, sin);
        globalBreakoutExit = toGlobalPoint(pinCenter, pd.localU, pd.localV, exitU, exitV, cos, sin);
        double maxAllowedJog = board.checkTraceSegment(globalViaCenter, globalCorridor, targetLayer, netNumbers,
                                                       traceHalfWidthTarget, traceClClass, false);
        if (maxAllowedJog < distance(globalViaCenter, globalCorridor)) continue;  // jog obstructed
        double maxAllowedCorridor = board.checkTraceSegment(globalCorridor, globalBreakoutExit, targetLayer,
                                                            netNumbers, traceHalfWidthTarget, traceClClass, false);
        double corridorDist = distance(globalCorridor, globalBreakoutExit);
        if (maxAllowedCorridor < corridorDist) {
          double distToPerimeter = getDistToPerimeter(pd, sector, bga);
          if (maxAllowedCorridor >= distToPerimeter + minPerimeterClearance) {
            double safeLen = std::max(distToPerimeter + minPerimeterClearance, maxAllowedCorridor - safetyMargin);
            globalBreakoutExit = interpolatePoint(globalCorridor, globalBreakoutExit, safeLen / corridorDist);
          } else {
            continue;  // corridor blocked before leaving the perimeter
          }
        }
      }
      Via* insertedVia = nullptr;
      if (!viaAlreadyPlaced) {
        insertedVia =
            board.insertVia(viaPadstack, globalViaCenter, netNumbers, effectiveViaClClass, userFixed, true);
        if (insertedVia == nullptr) continue;
      }
      board.insertTrace(std::vector<PointPtr>{pinCenter, asPoint(globalViaCenter)}, pinLayer, traceHalfWidthPin,
                        netNumbers, traceClClass, userFixed);
      if (pin->getNormalContacts().empty()) {
        if (insertedVia != nullptr) board.removeItem(*insertedVia);
        continue;
      }
      bool breakoutInserted = false;
      if (!isPlaneDrop && globalCorridor != nullptr && globalBreakoutExit != nullptr) {
        size_t tracesBeforeBreakout = board.getTraces().size();
        board.insertTrace(
            std::vector<PointPtr>{asPoint(globalViaCenter), asPoint(globalCorridor), asPoint(globalBreakoutExit)},
            targetLayer, traceHalfWidthTarget, netNumbers, traceClClass, userFixed);
        if (board.getTraces().size() <= tracesBeforeBreakout) {
          auto contacts = pin->getNormalContacts();
          std::vector<Item*> contactList(contacts.begin(), contacts.end());
          for (Item* contact : contactList) board.removeItem(*contact);
          if (insertedVia != nullptr) board.removeItem(*insertedVia);
          continue;
        }
        breakoutInserted = true;
      }
      tracesInserted++;
      if (breakoutInserted) tracesInserted++;
      if (insertedVia != nullptr) {
        viasInserted++;
        committedViaLocations.insert(viaLocation);
        if (isPlaneDrop) placedPlaneVias[viaKey] = insertedVia;
      }
      committed++;
      committedPins.insert(pin);
      candidateCommitted = true;
      break;
    }
    if (!candidateCommitted) drcRejections++;
  }
  FRLogger::info("BGA escape committer: committed " + std::to_string(committed) + "/" + std::to_string(attempted) +
                 " escapes (" + std::to_string(drcRejections) + " rejected by DRC)");
  if (static_cast<double>(committedPins.size()) < MIN_ESCAPED_PIN_SHARE * static_cast<double>(needingEscape.size())) {
    board.undo(nullptr);
    board.clearTransientAutorouteState();
    FRLogger::info("BGA escape committer: only " + std::to_string(committedPins.size()) + "/" +
                   std::to_string(needingEscape.size()) + " pins of " + bga.component->name +
                   " escaped; escapes removed, the package is left to the normal fanout");
    CommitResult rejected;
    rejected.pinsAttempted = attempted;
    rejected.drcRejections = drcRejections;
    return rejected;
  }
  board.popSnapshot();
  return CommitResult{attempted, committed, viasInserted, tracesInserted, drcRejections, std::move(committedPins)};
}

}  // namespace freerouting::autoroute::fanout
