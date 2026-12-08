#include "freerouting/core/BoardSettingsApplier.hpp"

#include "freerouting/board/actions/ForcedViaInserter.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/CornerStyle.hpp"
#include "freerouting/rules/MeanderPatternType.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/NetMeanderConstraint.hpp"
#include "freerouting/settings/sources/DefaultSettings.hpp"

#include <algorithm>
#include <cmath>
#include <typeinfo>

namespace freerouting::core {

using logger = freerouting::logger::FRLogger;
using board::facade::RoutingBoard;
using board::model::structure::Unit;
using settings::sources::DefaultSettings;

namespace {

std::string javaTrimmed(const std::string& s) {
  size_t b = 0;
  size_t e = s.size();
  while (b < e && static_cast<unsigned char>(s[b]) <= ' ') b++;
  while (e > b && static_cast<unsigned char>(s[e - 1]) <= ' ') e--;
  return s.substr(b, e - b);
}

bool javaBlank(const std::string& s) {
  return std::all_of(s.begin(), s.end(), [](char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v' || (c >= 0x1C && c <= 0x1F);
  });
}

int defaultAreaClass(RoutingBoard& board) {
  return board.rules->getDefaultNetClass()->defaultItemClearanceClasses.get(
      rules::DefaultItemClearanceClasses::ItemClass::AREA);
}

}  // namespace

void BoardSettingsApplier::reset() {
  edgeClearanceAppliedByOverride_ = false;
  derivedHoleClearanceSources_.clear();
}

void BoardSettingsApplier::applyAll(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr) {
    return;
  }
  applyCopperToEdgeClearanceOverride(board, routingJob);
  applyHoleClearanceOverride(board, routingJob);
  applyHoleToHole(board, routingJob);
  applyExactCopperOverride(board, routingJob);
  applyViaInPadAutoDetection(board, routingJob);
  applyPlaneNetsOverride(board, routingJob);
  applyPlaneAsObstacleOverride(board, routingJob);
  applyClearanceToleranceOverride(board, routingJob);
  applyMeanderSettingsOverride(board, routingJob);
}

void BoardSettingsApplier::applyHoleToHole(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || board->rules == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->holeToHoleUm) {
    return;
  }
  double um = *routingJob->routerSettings->holeToHoleUm;
  if (um < 0 || !std::isfinite(um)) {
    logger::warn("Ignoring router.hole_to_hole_um because it is negative: " + javaDoubleToString(um));
    return;
  }
  board->rules->setMinHoleToHole(javaDoubleToInt(std::floor(board->communication->physicalToBoard(um, Unit::UM) + 0.5)));
}

void BoardSettingsApplier::applyExactCopperOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || board->rules == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->exactCopper) {
    return;
  }
  board->rules->setExactCopper(*routingJob->routerSettings->exactCopper);
}

void BoardSettingsApplier::applyViaInPadAutoDetection(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr) {
    return;
  }
  settings::RouterSettings& rs = *routingJob->routerSettings;
  if (!rs.autorouter) {
    rs.autorouter.emplace();
  }
  auto& ar = *rs.autorouter;
  std::optional<bool> viaInPad = ar.viaInPad;
  std::optional<bool> viaTouchingPad = ar.viaTouchingPad;
  if (!viaInPad || !viaTouchingPad) {
    bool inPadDetected = false;
    bool touchingDetected = false;
    for (board::model::items::Via* via : board->getVias()) {
      if (!inPadDetected &&
          board::actions::ForcedViaInserter::holeInSmdPad(*board, *via->getPadstack(), via->getCenter(),
                                                           via->netNumbers)) {
        inPadDetected = true;
        touchingDetected = true;
        break;
      }
      if (!touchingDetected &&
          board::actions::ForcedViaInserter::crowdsOwnPad(*board, *via->getPadstack(), via->clearanceClassIndex(),
                                                           via->getCenter(),
                                                           via->netNumbers.empty() ? 0 : via->netNumbers[0])) {
        touchingDetected = true;
      }
    }
    if (!viaInPad) {
      if (inPadDetected && viaTouchingPad != std::optional<bool>(false)) {
        ar.viaInPad = true;
        if (!viaTouchingPad) {
          ar.viaTouchingPad = true;
        }
        logger::info("The board's own vias decide: router.autorouter.via_in_pad = true.");
      } else if (touchingDetected && !viaTouchingPad) {
        ar.viaInPad = false;
        ar.viaTouchingPad = true;
        logger::info("The board's own vias decide: router.autorouter.via_touching_pad = true.");
      } else {
        ar.viaInPad = false;
      }
    }
    if (!ar.viaTouchingPad) {
      ar.viaTouchingPad = touchingDetected;
    }
  }
  board->rules->setViaInPad(ar.viaInPad.value_or(false), ar.viaTouchingPad.value_or(false));
}

void BoardSettingsApplier::applyHoleClearanceOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->holeClearanceUm) {
    return;
  }
  double configuredClearanceUm = *routingJob->routerSettings->holeClearanceUm;
  if (configuredClearanceUm < 0) {
    logger::warn("Ignoring router.hole_clearance_um because it is negative: " +
                 javaDoubleToString(configuredClearanceUm));
    return;
  }
  if (board->rules == nullptr) {
    logger::warn("Ignoring router.hole_clearance_um because board rules are unavailable.");
    return;
  }
  int configuredClearanceBoardUnits =
      static_cast<int>(javaRound(board->communication->physicalToBoard(configuredClearanceUm, Unit::UM)));
  bool changed = configuredClearanceBoardUnits != board->rules->getHoleClearance();
  board->rules->setHoleClearance(configuredClearanceBoardUnits);
  int holeKeepouts = 0;
  if (configuredClearanceBoardUnits > 0) {
    holeKeepouts = assignHoleKeepoutClearanceClass(*board, configuredClearanceBoardUnits);
  }
  if (changed || holeKeepouts > 0) {
    board->searchTreeManager->reinsertTreeItems();
  }
  if (configuredClearanceBoardUnits > 0) {
    logger::info("Applied drill-hole clearance override: " + javaDoubleToString(configuredClearanceUm) + " um (" +
                 std::to_string(configuredClearanceBoardUnits) + " board units)" +
                 (holeKeepouts > 0 ? ", " + std::to_string(holeKeepouts) + " hole keepouts reclassified." : "."));
  }
}

bool BoardSettingsApplier::hasDerivedSource(int classNo) const {
  for (const auto& e : derivedHoleClearanceSources_) {
    if (e.first == classNo) return true;
  }
  return false;
}

int BoardSettingsApplier::derivedSource(int classNo) const {
  for (const auto& e : derivedHoleClearanceSources_) {
    if (e.first == classNo) return e.second;
  }
  return -1;
}

int BoardSettingsApplier::findDerivedHoleClassForSource(int sourceClassNo) const {
  for (const auto& e : derivedHoleClearanceSources_) {
    if (e.second == sourceClassNo) {
      return e.first;
    }
  }
  return -1;
}

int BoardSettingsApplier::assignHoleKeepoutClearanceClass(RoutingBoard& board, int holeClearanceBoardUnits) {
  rules::ClearanceMatrix* matrix = &board.rules->clearanceMatrix;
  if (matrix == nullptr) {
    return 0;
  }
  using board::model::items::ObstacleArea;
  std::vector<ObstacleArea*> holeKeepouts;
  for (board::model::items::Item* item : board.getItems()) {
    if (typeid(*item) != typeid(ObstacleArea)) {
      continue;
    }
    auto* keepout = static_cast<ObstacleArea*>(item);
    if (keepout->getComponentId() > 0 && dynamic_cast<const geometry::planar::Circle*>(keepout->getArea().get()) != nullptr) {
      holeKeepouts.push_back(keepout);
    }
  }
  if (holeKeepouts.empty()) {
    return 0;
  }
  int holeEdgeClassNo = matrix->getNo(HOLE_EDGE_CLEARANCE_CLASS_NAME);
  if (holeEdgeClassNo < 0) {
    matrix->appendClass(HOLE_EDGE_CLEARANCE_CLASS_NAME);
    holeEdgeClassNo = matrix->getNo(HOLE_EDGE_CLEARANCE_CLASS_NAME);
  }
  if (holeEdgeClassNo < 0) {
    logger::warn("Unable to create/find the hole_edge clearance class for the hole clearance override.");
    return 0;
  }
  int defaultAreaClassNo = defaultAreaClass(board);
  std::vector<std::pair<int, int>> sourceOfHoleClass;  // LinkedHashMap
  auto putIfAbsent = [&sourceOfHoleClass](int key, int value) {
    for (const auto& e : sourceOfHoleClass) {
      if (e.first == key) return;
    }
    sourceOfHoleClass.emplace_back(key, value);
  };
  auto getOrDefault = [&sourceOfHoleClass](int key, int def) {
    for (const auto& e : sourceOfHoleClass) {
      if (e.first == key) return e.second;
    }
    return def;
  };
  putIfAbsent(holeEdgeClassNo, defaultAreaClassNo);
  std::vector<std::pair<ObstacleArea*, int>> targetOfKeepout;
  for (ObstacleArea* keepout : holeKeepouts) {
    int current = keepout->clearanceClassIndex();
    int target;
    if (current == holeEdgeClassNo || current <= 0 || current == defaultAreaClassNo) {
      target = holeEdgeClassNo;
    } else if (hasDerivedSource(current)) {
      target = current;
      putIfAbsent(current, derivedSource(current));
    } else {
      int existingDerived = findDerivedHoleClassForSource(current);
      if (existingDerived >= 0) {
        target = existingDerived;
        putIfAbsent(target, current);
      } else {
        std::string currentName = matrix->getName(current);
        if (currentName.empty()) {
          target = holeEdgeClassNo;
        } else {
          std::string baseName = currentName + HOLE_CLASS_SUFFIX;
          std::string name = baseName;
          int disambiguator = 2;
          while (matrix->getNo(name) >= 0) {
            name = baseName + "_" + std::to_string(disambiguator++);
          }
          matrix->appendClass(name);
          target = matrix->getNo(name);
          if (target < 0) {
            logger::warn("Unable to create the " + name + " clearance class: keepout left as is.");
            continue;
          }
          derivedHoleClearanceSources_.emplace_back(target, current);
          putIfAbsent(target, current);
        }
      }
    }
    targetOfKeepout.emplace_back(keepout, target);
  }
  for (const auto& holeClass : sourceOfHoleClass) {
    int classNo = holeClass.first;
    int source = holeClass.second;
    for (int layer = 0; layer < matrix->getLayerCount(); layer++) {
      for (int other = 1; other < matrix->getClassCount(); other++) {
        int otherSource = getOrDefault(other, other);
        int value = std::max(holeClearanceBoardUnits, matrix->getValue(source, otherSource, layer, false));
        matrix->setValue(classNo, other, layer, value);
        matrix->setValue(other, classNo, layer, value);
      }
    }
  }
  int reclassified = 0;
  for (const auto& entry : targetOfKeepout) {
    ObstacleArea* keepout = entry.first;
    if (keepout->clearanceClassIndex() != entry.second) {
      keepout->setClearanceClassIndex(entry.second);
      keepout->clearDerivedData();
      reclassified++;
    }
  }
  return reclassified;
}

void BoardSettingsApplier::applyCopperToEdgeClearanceOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->copperToEdgeClearanceUm) {
    return;
  }
  double configuredClearanceUm = *routingJob->routerSettings->copperToEdgeClearanceUm;
  if (configuredClearanceUm < 0) {
    logger::warn("Ignoring router.copper_to_edge_clearance_um because it is negative: " +
                 javaDoubleToString(configuredClearanceUm));
    return;
  }
  if (board->rules == nullptr) {
    logger::warn("Ignoring router.copper_to_edge_clearance_um because board rules are unavailable.");
    return;
  }
  auto* outline = board->getOutline();
  if (outline == nullptr) {
    logger::warn("Ignoring router.copper_to_edge_clearance_um because the board outline is unavailable.");
    return;
  }
  int defaultAreaClassNo = defaultAreaClass(*board);
  bool usesFallbackOutlineClass = outline->clearanceClassIndex() == defaultAreaClassNo;
  bool usesDefaultEdgeClearanceValue =
      std::abs(configuredClearanceUm - DefaultSettings::DEFAULT_COPPER_TO_EDGE_CLEARANCE_UM) < 1e-9;
  if (usesDefaultEdgeClearanceValue && !usesFallbackOutlineClass && !edgeClearanceAppliedByOverride_) {
    return;
  }
  int configuredClearanceBoardUnits =
      static_cast<int>(javaRound(board->communication->physicalToBoard(configuredClearanceUm, Unit::UM)));
  if (usesDefaultEdgeClearanceValue) {
    double minimumPinGap = outline->minimumPinGap();
    if (minimumPinGap < configuredClearanceBoardUnits) {
      int cappedClearanceBoardUnits = javaDoubleToInt(std::max(0.0, std::floor(minimumPinGap)));
      logger::debug("Copper-to-edge clearance capped from " + std::to_string(configuredClearanceBoardUnits) + " to " +
                    std::to_string(cappedClearanceBoardUnits) +
                    " board units because a pin is closer to the board outline.");
      configuredClearanceBoardUnits = cappedClearanceBoardUnits;
    }
  }
  rules::ClearanceMatrix& matrix = board->rules->clearanceMatrix;
  int boardEdgeClassNo = matrix.getNo(BOARD_EDGE_CLEARANCE_CLASS_NAME);
  if (boardEdgeClassNo < 0) {
    matrix.appendClass(BOARD_EDGE_CLEARANCE_CLASS_NAME);
    boardEdgeClassNo = matrix.getNo(BOARD_EDGE_CLEARANCE_CLASS_NAME);
  }
  if (boardEdgeClassNo < 0) {
    logger::warn("Unable to create/find the board_edge clearance class for copper-to-edge override.");
    return;
  }
  for (int layer = 0; layer < matrix.getLayerCount(); layer++) {
    for (int classNo = 1; classNo < matrix.getClassCount(); classNo++) {
      matrix.setValue(boardEdgeClassNo, classNo, layer, configuredClearanceBoardUnits);
      matrix.setValue(classNo, boardEdgeClassNo, layer, configuredClearanceBoardUnits);
    }
  }
  if (board->searchTreeManager != nullptr) {
    board->searchTreeManager->remove(*outline);
  }
  outline->setClearanceClassIndex(boardEdgeClassNo);
  edgeClearanceAppliedByOverride_ = true;
  outline->clearDerivedData();
  if (board->searchTreeManager != nullptr) {
    board->searchTreeManager->insert(*outline);
  }
  outline->updateSlicesToTraceWidths();
  logger::debug("Applied copper-to-edge clearance override: " + javaDoubleToString(configuredClearanceUm) + " um (" +
                std::to_string(configuredClearanceBoardUnits) + " board units).");
}

void BoardSettingsApplier::applyPlaneNetsOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || board->rules == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->planeNets) {
    return;
  }
  for (const std::string& netName : *routingJob->routerSettings->planeNets) {
    if (javaBlank(netName)) {
      continue;
    }
    for (rules::Net* net : board->rules->nets.get(javaTrimmed(netName))) {
      if (!net->containsPlane()) {
        net->setContainsPlane(true);
        logger::info("Configured net '" + net->name + "' as a power plane net via router.plane_nets.");
      }
    }
  }
}

void BoardSettingsApplier::applyPlaneAsObstacleOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->planeAsObstacle) {
    return;
  }
  bool asObstacle = *routingJob->routerSettings->planeAsObstacle;
  board->changePlaneAsObstacle(asObstacle);
  logger::debug(std::string("Applied plane_as_obstacle override: ") + (asObstacle ? "true" : "false"));
}

void BoardSettingsApplier::applyClearanceToleranceOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || board->rules == nullptr || routingJob == nullptr || routingJob->routerSettings == nullptr ||
      !routingJob->routerSettings->clearanceToleranceUm) {
    return;
  }
  double toleranceUm = *routingJob->routerSettings->clearanceToleranceUm;
  if (!std::isfinite(toleranceUm) || toleranceUm < 0) {
    logger::warn("Ignoring router.clearance_tolerance_um because it is invalid (must be finite and >= 0): " +
                 javaDoubleToString(toleranceUm));
    return;
  }
  board->rules->clearanceToleranceUm = toleranceUm;
  logger::debug("Applied clearance tolerance: " + javaDoubleToString(toleranceUm) + " um.");
}

void BoardSettingsApplier::applyMeanderSettingsOverride(RoutingBoard* board, RoutingJob* routingJob) {
  if (board == nullptr || board->rules == nullptr || board->communication == nullptr || routingJob == nullptr ||
      routingJob->routerSettings == nullptr) {
    return;
  }
  int boardResolution = std::max(1, board->communication->resolution);
  double mmToBoardScale = board::model::structure::scale(boardResolution, Unit::MM, board->communication->unit);
  board->rules->initDefaultMeanderConstraints(mmToBoardScale);
  const settings::RouterSettings& s = *routingJob->routerSettings;
  if (!s.meanderMinAmplitudeMm && !s.meanderMaxAmplitudeMm && !s.meanderSpacingMm && !s.meanderCornerStyle &&
      !s.meanderRadiusPercentage && !s.meanderSingleSided) {
    return;
  }
  auto near = [](const std::optional<double>& v, double d) { return !v || std::abs(*v - d) < 1e-9; };
  bool usesDefaultValues =
      near(s.meanderMinAmplitudeMm, DefaultSettings::DEFAULT_MEANDER_MIN_AMPLITUDE_MM) &&
      near(s.meanderMaxAmplitudeMm, DefaultSettings::DEFAULT_MEANDER_MAX_AMPLITUDE_MM) &&
      near(s.meanderSpacingMm, DefaultSettings::DEFAULT_MEANDER_SPACING_MM) &&
      (!s.meanderCornerStyle ||
       javaEqualsIgnoreCase(DefaultSettings::DEFAULT_MEANDER_CORNER_STYLE, *s.meanderCornerStyle)) &&
      near(s.meanderRadiusPercentage, DefaultSettings::DEFAULT_MEANDER_RADIUS_PERCENTAGE) &&
      (!s.meanderSingleSided || *s.meanderSingleSided == DefaultSettings::DEFAULT_MEANDER_SINGLE_SIDED);
  if (usesDefaultValues) {
    return;
  }
  double minAmpMm = s.meanderMinAmplitudeMm.value_or(DefaultSettings::DEFAULT_MEANDER_MIN_AMPLITUDE_MM);
  double maxAmpMm = s.meanderMaxAmplitudeMm.value_or(DefaultSettings::DEFAULT_MEANDER_MAX_AMPLITUDE_MM);
  rules::CornerStyle cornerStyle = s.meanderCornerStyle
                                       ? rules::parseCornerStyle(*s.meanderCornerStyle)
                                       : rules::parseCornerStyle(DefaultSettings::DEFAULT_MEANDER_CORNER_STYLE);
  double radiusPct = s.meanderRadiusPercentage.value_or(DefaultSettings::DEFAULT_MEANDER_RADIUS_PERCENTAGE);
  bool singleSided = s.meanderSingleSided.value_or(DefaultSettings::DEFAULT_MEANDER_SINGLE_SIDED);
  for (rules::MeanderPatternType type : rules::kAllMeanderPatternTypes) {
    double defaultTypeSpacingMm = 0;
    switch (type) {
      case rules::MeanderPatternType::DIFF_PAIR:
        defaultTypeSpacingMm = rules::NetMeanderConstraint::DEFAULT_SPACING_DIFF_PAIR_MM;
        break;
      case rules::MeanderPatternType::DIFF_PAIR_SKEW:
        defaultTypeSpacingMm = rules::NetMeanderConstraint::DEFAULT_SPACING_DIFF_PAIR_SKEW_MM;
        break;
      case rules::MeanderPatternType::SINGLE_TRACK:
        defaultTypeSpacingMm = rules::NetMeanderConstraint::DEFAULT_SPACING_SINGLE_TRACK_MM;
        break;
    }
    double typeSpacingMm = s.meanderSpacingMm ? *s.meanderSpacingMm : defaultTypeSpacingMm;
    rules::NetMeanderConstraint constraint = rules::NetMeanderConstraint::ofMm(
        minAmpMm, maxAmpMm, typeSpacingMm, cornerStyle, radiusPct, singleSided, mmToBoardScale);
    board->rules->setDefaultMeanderConstraint(type, constraint);
    logger::debug(std::string("Applied meander pattern settings to board rules default constraint for ") +
                  rules::toString(type));
  }
}

}  // namespace freerouting::core
