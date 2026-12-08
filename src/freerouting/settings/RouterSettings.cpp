#include "freerouting/settings/RouterSettings.hpp"

#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <stdexcept>
#include <thread>

namespace freerouting::settings {

using logger = freerouting::logger::FRLogger;

const OptimizerPatienceInfo& optimizerPatienceInfo(OptimizerPatience value) {
  static const OptimizerPatienceInfo infos[] = {
      {"Balanced (Fast)", 2.50f, 12, 50},
      {"Patient (Congested)", 0.50f, 100, 250},
      {"Exhaustive (All Items)", 0.00f, 0, 0},
  };
  return infos[static_cast<int>(value)];
}

namespace {

int availableProcessors() {
  unsigned n = std::thread::hardware_concurrency();
  return n == 0 ? 1 : static_cast<int>(n);
}

int defaultMaxThreads() { return std::max(1, availableProcessors() - 1); }

int normalizeMaxThreads(std::optional<int> value) {
  int processors = availableProcessors();
  if (!value || *value < 0) {
    return defaultMaxThreads();
  }
  if (*value == 0) {
    return processors;
  }
  return std::min(*value, processors);
}

std::string layerRangeMessage(const char* method, int layer, int layerCount) {
  return std::string("AutorouteSettings.") + method + ": layer=" + std::to_string(layer) +
         " out of range [0.." + std::to_string(layerCount - 1) + "]";
}

}  // namespace

RouterSettings::RouterSettings() {
  optimizer.emplace();
  scoring.emplace();
  routerScoring.emplace();
  optimizerScoring.emplace();
  fanout.emplace();
  autorouter.emplace();
}

void RouterSettings::setMaxThreads(std::optional<int> value) {
  maxThreads = normalizeMaxThreads(value);
  if (autorouter) autorouter->maxThreads = maxThreads;
  if (optimizer) optimizer->maxThreads = maxThreads;
}

int RouterSettings::getAutorouterMaxThreads() const {
  int globalCap = maxThreads ? normalizeMaxThreads(maxThreads) : defaultMaxThreads();
  if (autorouter && autorouter->maxThreads) {
    int stageThreads = normalizeMaxThreads(autorouter->maxThreads);
    return maxThreads ? std::min(stageThreads, globalCap) : stageThreads;
  }
  return globalCap;
}

int RouterSettings::getOptimizerMaxThreads() const {
  int globalCap = maxThreads ? normalizeMaxThreads(maxThreads) : defaultMaxThreads();
  if (optimizer && optimizer->maxThreads) {
    int stageThreads = normalizeMaxThreads(optimizer->maxThreads);
    return maxThreads ? std::min(stageThreads, globalCap) : stageThreads;
  }
  return globalCap;
}

void RouterSettings::populateEffectiveLayerCosts() {
  if (!layers || !scoring) {
    return;
  }
  for (int i = 0; i < static_cast<int>(layers->size()); i++) {
    if ((*layers)[i]) {
      (*layers)[i]->preferredDirectionTraceCost = getPreferredDirectionTraceCosts(i);
      (*layers)[i]->undesiredDirectionTraceCost = getAgainstPreferredDirectionTraceCosts(i);
    }
  }
}

void RouterSettings::setLayerCount(int layerCount) {
  if (!layers || static_cast<int>(layers->size()) != layerCount) {
    boardSpecificTraceCostsApplied = false;
    layers.emplace(layerCount);
    for (int i = 0; i < layerCount; i++) {
      LayerSettings layer;
      layer.routable = true;
      (*layers)[i] = layer;
    }
    RoutingCostSettings& costs = scoringRef();
    costs.preferredDirectionTraceCost = std::vector<double>(layerCount, 1.0);
    costs.undesiredDirectionTraceCost = std::vector<double>(layerCount, 1.0);
  }
}

RouterSettings RouterSettings::clone() const {
  RouterSettings result = *this;
  result.fixKicadFootprints.reset();
  result.resultJsonPath.reset();
  if (!result.optimizer) result.optimizer.emplace();
  if (!result.scoring) result.scoring.emplace();
  if (!result.routerScoring) result.routerScoring.emplace();
  if (!result.optimizerScoring) result.optimizerScoring.emplace();
  if (!result.fanout) result.fanout.emplace();
  if (!result.autorouter) result.autorouter.emplace();
  if (!layers && getLayerCount() == 0) {
    result.layers.reset();
  }
  return result;
}

bool RouterSettings::usesDirectPinRouting() const {
  const std::optional<std::string>& strategy = fanout ? fanout->strategy : std::nullopt;
  if (!strategy || strategy->empty() || javaEqualsIgnoreCase("eager", *strategy)) {
    return false;
  }
  if (!javaEqualsIgnoreCase("direct_first", *strategy)) {
    throw std::invalid_argument("router.fanout.strategy must be eager or direct_first");
  }
  return true;
}

void RouterSettings::setStartRipupCosts(int value) { scoringRef().startRipupCosts = std::max(value, 1); }

void RouterSettings::setRunOptimizer(bool value) { optimizerRef().enabled = value; }

void RouterSettings::setOptimizerMaxPasses(std::optional<int> value) { optimizerRef().maxPasses = value; }

void RouterSettings::setOptimizerPatience(std::optional<OptimizerPatience> value) {
  optimizerRef().patience = value;
}

void RouterSettings::setFanoutEnabled(std::optional<bool> value) {
  if (!fanout) fanout.emplace();
  fanout->enabled = value;
}

void RouterSettings::setViaCosts(int value) { scoringRef().viaCosts = std::max(value, 1); }

void RouterSettings::setPlaneViaCosts(int value) { scoringRef().planeViaCosts = std::max(value, 1); }

void RouterSettings::setLayerActive(int layer, bool value) {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn(layerRangeMessage("set_layer_active", layer, getLayerCount()));
    return;
  }
  auto& entry = (*layers)[layer];
  if (!entry) entry.emplace();
  entry->routable = value;
}

bool RouterSettings::getLayerActive(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn(layerRangeMessage("get_layer_active", layer, getLayerCount()));
    return false;
  }
  const auto& entry = (*layers)[layer];
  if (!entry) {
    return true;
  }
  return entry->routable.value_or(true);
}

void RouterSettings::setBendCost(int layer, double value) {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("RouterSettings.set_bend_cost: layer out of range");
    return;
  }
  auto& entry = (*layers)[layer];
  if (!entry) entry.emplace();
  entry->bendCost = std::max(MIN_BEND_COST, std::min(MAX_BEND_COST, value));
}

double RouterSettings::getBendCost(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("RouterSettings.get_bend_cost: layer out of range");
    return 0.0;
  }
  const auto& entry = (*layers)[layer];
  if (!entry || !entry->bendCost) {
    return scoring && scoring->defaultBendCost
               ? std::max(MIN_BEND_COST, std::min(MAX_BEND_COST, *scoring->defaultBendCost))
               : 0.0;
  }
  return *entry->bendCost;
}

void RouterSettings::setPreferredDirectionIsHorizontal(int layer, bool value) {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn(layerRangeMessage("set_preferred_direction_is_horizontal", layer, getLayerCount()));
    return;
  }
  auto& entry = (*layers)[layer];
  if (!entry) entry.emplace();
  entry->preferredDirectionHorizontal = value;
}

bool RouterSettings::getPreferredDirectionIsHorizontal(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn(layerRangeMessage("get_preferred_direction_is_horizontal", layer, getLayerCount()));
    return false;
  }
  const auto& entry = (*layers)[layer];
  if (!entry) {
    return layer % 2 == 1;
  }
  return entry->preferredDirectionHorizontal ? *entry->preferredDirectionHorizontal : (layer % 2 == 1);
}

void RouterSettings::setPreferredDirectionTraceCosts(int layer, double value) {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("AutorouteSettings.set_preferred_direction_trace_costs: layer out of range");
    return;
  }
  RoutingCostSettings& costs = scoringRef();
  if (!costs.preferredDirectionTraceCost ||
      static_cast<int>(costs.preferredDirectionTraceCost->size()) != getLayerCount()) {
    costs.preferredDirectionTraceCost = std::vector<double>(getLayerCount(), 0.0);
  }
  (*costs.preferredDirectionTraceCost)[layer] = std::max(value, 0.1);
  if (layers && layer < static_cast<int>(layers->size()) && (*layers)[layer]) {
    (*layers)[layer]->preferredDirectionTraceCost = (*costs.preferredDirectionTraceCost)[layer];
  }
  boardSpecificTraceCostsApplied = true;
}

double RouterSettings::getPreferredDirectionTraceCosts(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("AutorouteSettings.get_preferred_direction_trace_costs: layer out of range");
    return 0;
  }
  if (layers && layer < static_cast<int>(layers->size()) && (*layers)[layer] &&
      (*layers)[layer]->preferredDirectionTraceCost) {
    return *(*layers)[layer]->preferredDirectionTraceCost;
  }
  if (!scoring || !scoring->preferredDirectionTraceCost ||
      layer >= static_cast<int>(scoring->preferredDirectionTraceCost->size())) {
    return 1.0;
  }
  return (*scoring->preferredDirectionTraceCost)[layer];
}

double RouterSettings::getAgainstPreferredDirectionTraceCosts(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("AutorouteSettings.get_against_preferred_direction_trace_costs: layer out of range");
    return 0;
  }
  if (layers && layer < static_cast<int>(layers->size()) && (*layers)[layer] &&
      (*layers)[layer]->undesiredDirectionTraceCost) {
    return *(*layers)[layer]->undesiredDirectionTraceCost;
  }
  if (!scoring || !scoring->undesiredDirectionTraceCost ||
      layer >= static_cast<int>(scoring->undesiredDirectionTraceCost->size())) {
    return 1.0;
  }
  return (*scoring->undesiredDirectionTraceCost)[layer];
}

double RouterSettings::getHorizontalTraceCosts(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("AutorouteSettings.get_preferred_direction_trace_costs: layer out of range");
    return 0;
  }
  return getPreferredDirectionIsHorizontal(layer) ? getPreferredDirectionTraceCosts(layer)
                                                  : getAgainstPreferredDirectionTraceCosts(layer);
}

void RouterSettings::setAgainstPreferredDirectionTraceCosts(int layer, double value) {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("AutorouteSettings.set_against_preferred_direction_trace_costs: layer out of range");
    return;
  }
  RoutingCostSettings& costs = scoringRef();
  if (!costs.undesiredDirectionTraceCost ||
      static_cast<int>(costs.undesiredDirectionTraceCost->size()) != getLayerCount()) {
    costs.undesiredDirectionTraceCost = std::vector<double>(getLayerCount(), 0.0);
  }
  (*costs.undesiredDirectionTraceCost)[layer] = std::max(value, 0.1);
  if (layers && layer < static_cast<int>(layers->size()) && (*layers)[layer]) {
    (*layers)[layer]->undesiredDirectionTraceCost = (*costs.undesiredDirectionTraceCost)[layer];
  }
  boardSpecificTraceCostsApplied = true;
}

double RouterSettings::getVerticalTraceCosts(int layer) const {
  if (layer < 0 || layer >= getLayerCount()) {
    logger::warn("AutorouteSettings.get_against_preferred_direction_trace_costs: layer out of range");
    return 0;
  }
  return getPreferredDirectionIsHorizontal(layer) ? getAgainstPreferredDirectionTraceCosts(layer)
                                                  : getPreferredDirectionTraceCosts(layer);
}

std::vector<autoroute::maze::ExpansionCostFactor> RouterSettings::getTraceCosts() const {
  if (!scoring || !scoring->preferredDirectionTraceCost) {
    return {};
  }
  std::vector<autoroute::maze::ExpansionCostFactor> result;
  for (size_t i = 0; i < scoring->preferredDirectionTraceCost->size(); i++) {
    int layer = static_cast<int>(i);
    result.push_back({getHorizontalTraceCosts(layer), getVerticalTraceCosts(layer)});
  }
  return result;
}

}  // namespace freerouting::settings
