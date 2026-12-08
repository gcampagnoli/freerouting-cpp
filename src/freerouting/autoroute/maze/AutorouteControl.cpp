#include "freerouting/autoroute/maze/AutorouteControl.hpp"

#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/actions/ForcedViaInserter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <climits>
#include <cmath>

namespace freerouting::autoroute::maze {

using logger = freerouting::logger::FRLogger;
using board::facade::RoutingBoard;
using board::model::items::Item;
using board::model::items::Pin;

namespace {

bool autorouterFlag(const settings::RouterSettings* settings,
                    std::optional<bool> settings::AutorouterSettings::*field) {
  return settings != nullptr && settings->autorouter && ((*settings->autorouter).*field).value_or(false);
}

}  // namespace

AutorouteControl::AutorouteControl(RoutingBoard& board, int netNumber, settings::RouterSettings* settings)
    : AutorouteControl(board, settings, settings->getTraceCosts()) {
  initNet(netNumber, board, settings->getViaCosts());
}

AutorouteControl::AutorouteControl(RoutingBoard& board, int netNumber, settings::RouterSettings* settings,
                                   int viaCosts, std::vector<ExpansionCostFactor> traceCosts)
    : AutorouteControl(board, settings, std::move(traceCosts)) {
  initNet(netNumber, board, viaCosts);
}

AutorouteControl::AutorouteControl(RoutingBoard& board, settings::RouterSettings* settings,
                                   std::vector<ExpansionCostFactor> traceCosts)
    : settings(settings),
      traceCosts(std::move(traceCosts)),
      withNeckdown(settings->getAutomaticNeckdown()),
      layerCount(board.getLayerCount()),
      viasAllowed(settings->getViasAllowed()),
      viaInPad(autorouterFlag(settings, &settings::AutorouterSettings::viaInPad)),
      viaTouchingPad(autorouterFlag(settings, &settings::AutorouterSettings::viaTouchingPad)),
      centreOfGravityViaCandidate(settings != nullptr && settings->autorouter &&
                                          settings->autorouter->viaCentreOfGravity
                                      ? *settings->autorouter->viaCentreOfGravity
                                      : !autorouterFlag(settings, &settings::AutorouterSettings::viaInPad)),
      fanoutViaPadGap(settings != nullptr && settings->autorouter && settings->autorouter->fanoutViaPadGap
                          ? std::max(0.0, *settings->autorouter->fanoutViaPadGap)
                          : 0),
      tidyRegionWidth(INT_MAX) {
  traceHalfWidth.assign(static_cast<size_t>(layerCount), 0);
  compensatedTraceHalfWidth.assign(static_cast<size_t>(layerCount), 0);
  traceClearanceOffset.assign(static_cast<size_t>(layerCount), 0);
  layerActive.assign(static_cast<size_t>(layerCount), false);
  viaRadii.assign(static_cast<size_t>(layerCount), 0.0);
  bendCosts.assign(static_cast<size_t>(layerCount), 0.0);
  for (int i = 0; i < layerCount; i++) {
    bendCosts[static_cast<size_t>(i)] = settings->getBendCost(i);
  }
  for (int i = 0; i < layerCount; i++) {
    addViaCosts.emplace_back(layerCount);
    bool activeSetting = settings->getLayerActive(i);
    const auto& layer = board.layerStructure->layers[static_cast<size_t>(i)];
    if (!layer.isSignal && activeSetting) {
      logger::warn("Layer '" + layer.name +
                   "' is a dedicated power plane and cannot be routed. Forcing active state to false.");
      layerActive[static_cast<size_t>(i)] = false;
    } else {
      layerActive[static_cast<size_t>(i)] = activeSetting;
    }
  }
  viaUpperBound = layerCount;
}

bool AutorouteControl::viaAttachAllowed(const rules::ViaInfo& viaInfo) const {
  return viaInfo.attachSmdAllowed() || ((viaInPad || viaTouchingPad) && this->attachSmdAllowed);
}

bool AutorouteControl::viaHoleAllowed(RoutingBoard& board, const rules::ViaInfo& viaInfo,
                                      const geometry::planar::PointPtr& location,
                                      const std::vector<int>& netNumbers) const {
  return !viaTouchingPad || viaInPad || viaInfo.attachSmdAllowed() ||
         !board::actions::ForcedViaInserter::holeInSmdPad(board, *viaInfo.getPadstack(), location,
                                                         netNumbers);
}

bool AutorouteControl::isPureSmdNet(RoutingBoard& board, int netNumber) {
  std::vector<Item*> netItems = board.getConnectableItems(netNumber);
  if (netItems.empty()) {
    return false;
  }
  for (Item* item : netItems) {
    auto* pin = dynamic_cast<Pin*>(item);
    if (pin == nullptr || pin->firstLayer() != pin->lastLayer()) {
      return false;
    }
  }
  return true;
}

bool AutorouteControl::hasSmdPin(RoutingBoard& board, int netNumber) {
  for (Item* item : board.getConnectableItems(netNumber)) {
    auto* pin = dynamic_cast<Pin*>(item);
    if (pin != nullptr && pin->firstLayer() == pin->lastLayer()) {
      return true;
    }
  }
  return false;
}

void AutorouteControl::initNet(int netNumber, RoutingBoard& board, int viaCosts) {
  this->netNumber = netNumber;
  rules::Net* currentNet = board.rules->nets.get(netNumber);
  rules::NetClass* currentNetClass = nullptr;
  if (currentNet != nullptr) {
    currentNetClass = currentNet->getNetClass();
    if (currentNetClass == nullptr) throwJavaNullPointer("AutorouteControl.initNet: net class");
    traceClearanceClassIndex = currentNetClass->getTraceClearanceClass();
    viaRule = currentNetClass->getViaRule();
  } else {
    traceClearanceClassIndex = 1;
    if (board.rules->viaRules.empty()) throw std::out_of_range("NoSuchElementException: viaRules");
    viaRule = board.rules->viaRules.front();
  }
  const rules::ClearanceMatrix& clearanceMatrix = board.rules->clearanceMatrix;
  for (int i = 0; i < layerCount; i++) {
    size_t index = static_cast<size_t>(i);
    traceHalfWidth[index] = netNumber > 0 ? board.rules->getTraceHalfWidth(netNumber, i)
                                          : board.rules->getTraceHalfWidth(1, i);
    compensatedTraceHalfWidth[index] =
        traceHalfWidth[index] + clearanceMatrix.clearanceCompensationValue(traceClearanceClassIndex, i);
    int safetyMargin =
        clearanceMatrix.getValue(traceClearanceClassIndex, traceClearanceClassIndex, i, true) -
        clearanceMatrix.getValue(traceClearanceClassIndex, traceClearanceClassIndex, i, false);
    traceClearanceOffset[index] =
        compensatedTraceHalfWidth[index] + AutorouteEngine::TRACE_WIDTH_TOLERANCE + safetyMargin;
    if (currentNetClass != nullptr && !currentNetClass->isActiveRoutingLayer(i)) {
      layerActive[index] = false;
    }
  }
  rebuildViaInfo(board, viaCosts, netNumber);
}

int AutorouteControl::getTraceClearanceOffset(int layer) const {
  if (layer < 0 || layer >= layerCount) {
    return 0;
  }
  return traceClearanceOffset[static_cast<size_t>(layer)];
}

void AutorouteControl::updateTraceClearanceOffset(int layer, RoutingBoard* board) {
  if (layer >= 0 && layer < layerCount && board != nullptr && board->rules != nullptr) {
    const rules::ClearanceMatrix& clearanceMatrix = board->rules->clearanceMatrix;
    int safetyMargin =
        clearanceMatrix.getValue(traceClearanceClassIndex, traceClearanceClassIndex, layer, true) -
        clearanceMatrix.getValue(traceClearanceClassIndex, traceClearanceClassIndex, layer, false);
    traceClearanceOffset[static_cast<size_t>(layer)] =
        compensatedTraceHalfWidth[static_cast<size_t>(layer)] + AutorouteEngine::TRACE_WIDTH_TOLERANCE +
        safetyMargin;
  }
}

void AutorouteControl::rebuildViaInfo(RoutingBoard& board, int viaCosts, int netNumber) {
  if (viaRule == nullptr) throwJavaNullPointer("AutorouteControl.rebuildViaInfo: via rule");
  if (viaRule->viaCount() > 0) {
    this->viaClearanceClass = viaRule->getVia(0)->getClearanceClassIndex();
  } else {
    this->viaClearanceClass = 1;
  }
  this->viaInfos.clear();
  this->attachSmdAllowed = false;
  for (int i = 0; i < viaRule->viaCount(); i++) {
    const rules::ViaInfoPtr& currentVia = viaRule->getVia(i);
    if (currentVia->attachSmdAllowed()) {
      this->attachSmdAllowed = true;
    }
    core::library::Padstack* currentViaPadstack = currentVia->getPadstack();
    int fromLayer = currentViaPadstack->fromLayer();
    int toLayer = currentViaPadstack->toLayer();
    for (int j = fromLayer; j <= toLayer; j++) {
      geometry::planar::ConvexShapePtr currentShape = currentViaPadstack->getShape(j);
      double currentRadius = currentShape != nullptr ? 0.5 * currentShape->maxWidth() : 0;
      viaRadii[static_cast<size_t>(j)] = std::max(viaRadii[static_cast<size_t>(j)], currentRadius);
    }
    viaInfos.push_back(ViaMask{fromLayer, toLayer, currentVia->attachSmdAllowed()});
  }
  bool pureSmdNet = isPureSmdNet(board, netNumber);
  bool hasSmd = hasSmdPin(board, netNumber);
  if (!this->attachSmdAllowed && layerCount > 1 && hasSmd) {
    this->attachSmdAllowed = true;
    for (ViaMask& mask : viaInfos) {
      mask.attachSmdAllowed = true;
    }
  }
  for (int j = 0; j < layerCount; j++) {
    size_t index = static_cast<size_t>(j);
    viaRadii[index] = std::max(viaRadii[index], static_cast<double>(traceHalfWidth[index]));
    maxViaRadius = std::max(maxViaRadius, viaRadii[index]);
  }
  double viaCostFactor = this->maxViaRadius;
  viaCostFactor = std::max(viaCostFactor, 1.0);
  if (pureSmdNet) {
    double factor = settings != nullptr && settings->autorouter && settings->autorouter->smdNetViaCostFactor
                        ? *settings->autorouter->smdNetViaCostFactor
                        : 0.1;
    viaCostFactor *= factor;
  }
  minNormalViaCost = viaCosts * viaCostFactor;
  minCheapViaCost = 0.8 * minNormalViaCost;
  applySignalLayerViaSurcharge(board, viaCosts, netNumber, viaCostFactor);
}

void AutorouteControl::applySignalLayerViaSurcharge(RoutingBoard& board, int /*viaCosts*/, int netNumber,
                                                    double viaCostFactor) {
  for (ViaCost& cost : addViaCosts) {
    std::fill(cost.toLayer.begin(), cost.toLayer.end(), 0);
  }
  if (settings == nullptr || netNumber <= 0) {
    return;
  }
  std::vector<bool> planeLayer(static_cast<size_t>(layerCount), false);
  bool anyPlane = false;
  for (board::model::items::ConductionArea* area : board.getConductionAreas()) {
    int layer = area->getLayer();
    if (layer >= 0 && layer < layerCount && !board.layerStructure->layers[static_cast<size_t>(layer)].isSignal &&
        area->containsNet(netNumber)) {
      planeLayer[static_cast<size_t>(layer)] = true;
      anyPlane = true;
    }
  }
  if (!anyPlane) {
    return;
  }
  rules::Net* net = board.rules != nullptr ? board.rules->nets.get(netNumber) : nullptr;
  bool routedFirst = net != nullptr && net->isRoutedFirst();
  int signalCost = routedFirst ? settings->getPriorityViaCosts() : settings->getViaCosts();
  int planeCost = settings->getPlaneViaCosts();
  int baseCost = std::min(signalCost, planeCost);
  minNormalViaCost = baseCost * viaCostFactor;
  minCheapViaCost = 0.8 * minNormalViaCost;
  int signalSurcharge = static_cast<int>(javaRound((signalCost - baseCost) * viaCostFactor));
  int planeSurcharge = static_cast<int>(javaRound((planeCost - baseCost) * viaCostFactor));
  for (int i = 0; i < layerCount; i++) {
    for (int j = 0; j < layerCount; j++) {
      if (i != j) {
        bool touchesPlane = planeLayer[static_cast<size_t>(i)] || planeLayer[static_cast<size_t>(j)];
        addViaCosts[static_cast<size_t>(i)].toLayer[static_cast<size_t>(j)] =
            touchesPlane ? planeSurcharge : signalSurcharge;
      }
    }
  }
}

int AutorouteControl::neckHalfWidth(RoutingBoard& board, const settings::RouterSettings& settings) {
  double neckWidthUm = settings.getNeckWidthUm();
  if (neckWidthUm <= 0) {
    return board.rules->getMinAllowedTraceHalfWidth();
  }
  int boardResolution = std::max(1, board.communication->resolution);
  int neckWidth = static_cast<int>(javaRound(board::model::structure::scale(
      neckWidthUm * boardResolution, board::model::structure::Unit::UM, board.communication->unit)));
  return std::max(std::max(1, neckWidth / 2), board.rules->getMinAllowedTraceHalfWidth());
}

}  // namespace freerouting::autoroute::maze
