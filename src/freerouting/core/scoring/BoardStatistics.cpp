#include "freerouting/core/scoring/BoardStatistics.hpp"

#include "freerouting/autoroute/RoutingFailureLog.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ComponentOutline.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/drc/ClearanceBaseline.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/settings/sources/DefaultSettings.hpp"

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <map>
#include <set>

namespace freerouting::core::scoring {

using board::facade::BasicBoard;
using board::model::items::ComponentOutline;
using board::model::items::ConductionArea;
using board::model::items::DrillItem;
using board::model::structure::FixedState;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Pin;
using board::model::items::Trace;
using board::model::items::Via;
using board::model::structure::Unit;
using board::model::trace::PolylineTrace;
using geometry::planar::FloatPoint;

namespace {

constexpr double kRadiansToDegrees = 57.29577951308232;

/// TextManager.unescapeUnicode: replaces \uXXXX sequences by the (UTF-8 encoded) character.
std::string unescapeUnicode(const std::string& text) {
  std::string result;
  size_t i = 0;
  while (i < text.size()) {
    if (text[i] == '\\' && i + 5 < text.size() && text[i + 1] == 'u' &&
        std::isxdigit(static_cast<unsigned char>(text[i + 2])) &&
        std::isxdigit(static_cast<unsigned char>(text[i + 3])) &&
        std::isxdigit(static_cast<unsigned char>(text[i + 4])) &&
        std::isxdigit(static_cast<unsigned char>(text[i + 5]))) {
      unsigned code = static_cast<unsigned>(std::stoul(text.substr(i + 2, 4), nullptr, 16));
      if (code < 0x80) {
        result += static_cast<char>(code);
      } else if (code < 0x800) {
        result += static_cast<char>(0xC0 | (code >> 6));
        result += static_cast<char>(0x80 | (code & 0x3F));
      } else {
        result += static_cast<char>(0xE0 | (code >> 12));
        result += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
        result += static_cast<char>(0x80 | (code & 0x3F));
      }
      i += 6;
    } else {
      result += text[i];
      i++;
    }
  }
  return result;
}

const char* categoryName(autoroute::FailureReason::FailureCategory category) {
  using C = autoroute::FailureReason::FailureCategory;
  switch (category) {
    case C::DESIGN: return "DESIGN";
    case C::RULES: return "RULES";
    case C::CONGESTION: return "CONGESTION";
    case C::INTERRUPTED: return "INTERRUPTED";
    case C::INTERNAL: return "INTERNAL";
  }
  return "";
}

double shortfallUm(const drc::ClearanceViolation& violation, double boardUnitToUmFactor) {
  return std::max(0.0, violation.expectedClearance - violation.actualClearance) * boardUnitToUmFactor;
}

double weightedTraceLength(BasicBoard& board, Trace& trace, int defaultClearanceClass) {
  double result = trace.getLength() * (trace.getHalfWidth() + board.clearanceValue(trace.clearanceClassIndex(),
                                                                                    defaultClearanceClass,
                                                                                    trace.getLayer()));
  if (trace.getFixedState() == FixedState::SHOVE_FIXED) {
    result /= 2;
  }
  return result;
}

bool isConnectedToWholeNet(BasicBoard& board, Pin& pin, int netNumber, std::map<Item*, ItemSet>& contacts,
                           std::map<int, std::vector<Item*>>& connectableItems) {
  if (!pin.containsNet(netNumber)) {
    return true;
  }
  ItemSet connected;
  connected.insert(&pin);
  std::vector<Item*> toExpand;
  toExpand.push_back(&pin);
  while (!toExpand.empty()) {
    Item* current = toExpand.back();
    toExpand.pop_back();
    auto it = contacts.find(current);
    if (it == contacts.end()) {
      it = contacts.emplace(current, current->getNormalContacts()).first;
    }
    for (Item* contact : it->second) {
      if (contact->containsNet(netNumber) && connected.insert(contact).second) {
        toExpand.push_back(contact);
      }
    }
  }
  auto cit = connectableItems.find(netNumber);
  if (cit == connectableItems.end()) {
    cit = connectableItems.emplace(netNumber, board.getConnectableItems(netNumber)).first;
  }
  for (Item* item : cit->second) {
    if (connected.count(item) == 0) {
      return false;
    }
  }
  return true;
}

std::optional<std::vector<UnroutedNetFailure>> extractUnroutedNetFailuresImpl(BasicBoard& board,
                                                                               drc::NetRoutingLedger& ledger) {
  board::facade::RoutingBoard* routingBoard = board.asRoutingBoard();
  if (routingBoard == nullptr || !routingBoard->failureLog) {
    return std::nullopt;
  }
  std::map<std::string, autoroute::FailureReason> netFailureReasons = routingBoard->failureLog->getNetFailureReasons();
  if (netFailureReasons.empty() || ledger.incompleteCount() == 0) {
    return std::nullopt;
  }
  std::set<int> incompleteNetNumbers = ledger.incompleteNetNumbers();
  if (incompleteNetNumbers.empty()) {
    return std::nullopt;
  }
  std::map<std::string, autoroute::FailureReason> unroutedReasonsByName;
  for (int netNumber : incompleteNetNumbers) {
    rules::Net* net = board.rules->nets.get(netNumber);
    if (net == nullptr) {
      continue;
    }
    auto it = netFailureReasons.find(net->name);
    if (it != netFailureReasons.end()) {
      unroutedReasonsByName.insert_or_assign(net->name, it->second);
    }
  }
  if (unroutedReasonsByName.empty()) {
    return std::nullopt;
  }
  std::vector<UnroutedNetFailure> failures;
  failures.reserve(unroutedReasonsByName.size());
  for (const auto& [name, reason] : unroutedReasonsByName) {
    failures.push_back(UnroutedNetFailure::fromFailureReason(name, reason));
  }
  return failures;
}

float valueOrDefault(const std::optional<float>& value, float defaultValue) {
  return value ? *value : defaultValue;
}

const settings::RoutingCostSettings& legacyScoringOrDefault(const settings::RouterSettings* routerSettings) {
  if (routerSettings != nullptr && routerSettings->scoring) {
    return *routerSettings->scoring;
  }
  static const settings::RoutingCostSettings kDefault = *settings::sources::DefaultSettings::getSettings().scoring;
  return kDefault;
}

}  // namespace

// --- BoardStatisticsClearanceViolations --------------------------------------------------------

int BoardStatisticsClearanceViolations::fixableCount() const {
  int total = totalCount ? *totalCount : 0;
  int unfixable = unfixableCount ? *unfixableCount : 0;
  return std::max(0, total - unfixable);
}

double BoardStatisticsClearanceViolations::fixableShortfallUm() const {
  if (fixableCount() == 0) {
    return 0.0;
  }
  std::optional<double> shortfall = fixableViolationUm ? fixableViolationUm : totalViolationUm;
  return shortfall ? std::max(0.0, *shortfall) : 0.0;
}

// --- UnroutedNetFailure ------------------------------------------------------------------------

UnroutedNetFailure UnroutedNetFailure::fromFailureReason(const std::string& netName,
                                                         const autoroute::FailureReason& reason) {
  using FR = autoroute::FailureReason;
  return UnroutedNetFailure{netName,
                            FR::name(reason.type),
                            categoryName(FR::category(reason.type)),
                            FR::isRetryableWithRipup(reason.type),
                            FR::isPermanentBoardOrRuleBlocker(reason.type),
                            reason.description};
}

std::string UnroutedNetFailure::toString() const {
  return "UnroutedNetFailure{netName='" + netName + "', failureType='" + failureType + "', category='" + category +
         "', retryable=" + (retryable ? "true" : "false") + ", permanentBlocker=" +
         (permanentBlocker ? "true" : "false") + ", description='" + description + "'}";
}

// --- BoardStatistics ---------------------------------------------------------------------------

BoardStatistics::BoardStatistics(BasicBoard& boardRef, std::optional<Unit> unitArg, bool includeClearanceViolations,
                                 bool includeConnections) {
  if (includeClearanceViolations) {
    boardRef.awaitPostLoad();
  }
  const auto& bb = boardRef.getBoundingBox();
  const board::state::Communication& communication = *boardRef.communication;
  const auto& parserInfo = communication.specctraParserInfo;
  host = (parserInfo.hostCad ? *parserInfo.hostCad : std::string("null")) + "," +
         (parserInfo.hostVersion ? *parserInfo.hostVersion : std::string("null"));
  host = unescapeUnicode(*host);
  unit = board::model::structure::toString(communication.unit);
  board.boundingBox = BoardStatisticsRectangle{static_cast<float>(bb->ll->x), static_cast<float>(bb->ll->y),
                                               static_cast<float>(bb->ur->x - bb->ll->x),
                                               static_cast<float>(bb->ur->y - bb->ll->y)};
  board.size = BoardStatisticsRectangle{0, 0,
                                        std::abs(static_cast<float>(bb->ll->x) - static_cast<float>(bb->ur->x)),
                                        std::abs(static_cast<float>(bb->ll->y) - static_cast<float>(bb->ur->y))};
  layers.totalCount = boardRef.getLayerCount();
  layers.signalCount = boardRef.layerStructure->signalLayerCount();
  int totalCount = 0;
  int traceCount = 0;
  int viaCount = 0;
  int conductionAreaCount = 0;
  int drillItemCount = 0;
  int pinCount = 0;
  int componentOutlineCount = 0;
  int otherCount = 0;
  std::vector<Item*> allItems = boardRef.getItems();
  for (Item* currentItem : allItems) {
    totalCount++;
    if (dynamic_cast<Trace*>(currentItem) != nullptr) {
      traceCount++;
    } else if (dynamic_cast<Via*>(currentItem) != nullptr) {
      viaCount++;
    } else if (dynamic_cast<ConductionArea*>(currentItem) != nullptr) {
      conductionAreaCount++;
    } else if (dynamic_cast<Pin*>(currentItem) != nullptr) {
      pinCount++;
    } else if (dynamic_cast<DrillItem*>(currentItem) != nullptr) {
      drillItemCount++;
    } else if (dynamic_cast<ComponentOutline*>(currentItem) != nullptr) {
      componentOutlineCount++;
    } else {
      otherCount++;
    }
  }
  items.totalCount = totalCount;
  items.traceCount = traceCount;
  items.viaCount = viaCount;
  items.conductionAreaCount = conductionAreaCount;
  items.drillItemCount = drillItemCount;
  items.pinCount = pinCount;
  items.componentOutlineCount = componentOutlineCount;
  items.otherCount = otherCount;
  components.totalCount = boardRef.components.count();
  pads.totalCount = boardRef.getPinCount();
  nets.totalCount = boardRef.rules->nets.maxNetNumber();
  nets.classCount = boardRef.rules->netClasses.count();
  std::vector<Trace*> boardTraces = boardRef.getTraces();
  traces.totalCount = static_cast<int>(boardTraces.size());
  double lengthSum = 0.0;
  for (Trace* trace : boardTraces) {
    lengthSum += trace->getLength();
  }
  traces.totalLength = static_cast<float>(lengthSum);
  double resolution = communication.resolution > 0 ? communication.resolution : 1;
  double boardUnitToMmFactor = board::model::structure::scale(1.0, communication.unit, Unit::MM) / resolution;
  double boardUnitToUmFactor = board::model::structure::scale(1.0, communication.unit, Unit::UM) / resolution;
  board.areaCm2 = static_cast<float>(board.size->width * boardUnitToMmFactor * board.size->height *
                                     boardUnitToMmFactor / 100.0);
  difficulty.pinCount = items.pinCount;
  difficulty.signalLayerCount = layers.signalCount;
  difficulty.complexityC = std::max(1, *difficulty.pinCount * *difficulty.signalLayerCount);
  difficulty.boardAreaCm2 = board.areaCm2;
  difficulty.difficultyD = static_cast<float>(*difficulty.complexityC);
  bounds = calculateBoardStatisticsBounds(boardRef);
  traces.totalLengthMm = static_cast<float>(*traces.totalLength * boardUnitToMmFactor);
  if (*traces.totalCount > 0) {
    traces.averageLength = *traces.totalLength / static_cast<float>(*traces.totalCount);
  } else {
    traces.averageLength = 0.0F;
  }
  int totalSegmentCount = 0;
  float totalHorizontalLength = 0.0F;
  float totalVerticalLength = 0.0F;
  float totalAngledLength = 0.0F;
  for (Trace* trace : boardTraces) {
    if (auto* polylineTrace = dynamic_cast<PolylineTrace*>(trace); polylineTrace != nullptr) {
      const geometry::planar::Polyline& polyline = *polylineTrace->polyline();
      int cornerCount = polyline.cornerCount();
      if (cornerCount > 1) {
        totalSegmentCount += cornerCount - 1;
      }
      for (const auto& line : polyline.lines) {
        FloatPoint a = line->a->toFloat();
        FloatPoint b = line->b->toFloat();
        float length = static_cast<float>(std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2)));
        if (a.x == b.x) {
          totalVerticalLength += length;
        } else if (a.y == b.y) {
          totalHorizontalLength += length;
        } else {
          totalAngledLength += length;
        }
      }
    }
  }
  traces.totalSegmentCount = totalSegmentCount;
  traces.totalHorizontalLength = totalHorizontalLength;
  traces.totalVerticalLength = totalVerticalLength;
  traces.totalAngledLength = totalAngledLength;
  float totalWeightedLength = 0.0F;
  int defaultClearanceClass = rules::BoardRules::defaultClearanceClass();
  for (Item* currentItem : allItems) {
    if (auto* currentTrace = dynamic_cast<Trace*>(currentItem); currentTrace != nullptr) {
      FixedState fixedState = currentTrace->getFixedState();
      if (fixedState == FixedState::UNFIXED || fixedState == FixedState::SHOVE_FIXED) {
        totalWeightedLength += static_cast<float>(weightedTraceLength(boardRef, *currentTrace, defaultClearanceClass));
      }
    }
  }
  traces.totalWeightedLength = totalWeightedLength;
  if (includeConnections) {
    drc::NetRoutingLedger& ledger = boardRef.routingLedger();
    connections.maximumCount = ledger.maximumConnections();
    connections.incompleteCount = ledger.incompleteCount();
    unroutedNetFailures = extractUnroutedNetFailuresImpl(boardRef, ledger);
  }
  int bendTotal = 0;
  int ninety = 0;
  int fortyFive = 0;
  int otherAngle = 0;
  for (Trace* trace : boardTraces) {
    if (auto* polylineTrace = dynamic_cast<PolylineTrace*>(trace); polylineTrace != nullptr) {
      const geometry::planar::Polyline& polyline = *polylineTrace->polyline();
      int cornerCount = polyline.cornerCount();
      if (cornerCount >= 3) {
        bendTotal += cornerCount - 2;
        for (int i = 1; i < cornerCount - 1; i++) {
          FloatPoint prev = polyline.corner(i - 1)->toFloat();
          FloatPoint current = polyline.corner(i)->toFloat();
          FloatPoint next = polyline.corner(i + 1)->toFloat();
          double dx1 = current.x - prev.x;
          double dy1 = current.y - prev.y;
          double dx2 = next.x - current.x;
          double dy2 = next.y - current.y;
          double angle = std::abs((std::atan2(dy2, dx2) - std::atan2(dy1, dx1)) * kRadiansToDegrees);
          angle = std::min(angle, 360 - angle);
          angle = angle > 180 ? 360 - angle : angle;
          if (std::abs(angle - 90) < 1) {
            ninety++;
          } else if (std::abs(angle - 45) < 1 || std::abs(angle - 135) < 1) {
            fortyFive++;
          } else {
            otherAngle++;
          }
        }
      }
    }
  }
  bends.totalCount = bendTotal;
  bends.ninetyDegreeCount = ninety;
  bends.fortyFiveDegreeCount = fortyFive;
  bends.otherAngleCount = otherAngle;
  vias.totalCount = boardRef.getViaCount();
  int throughHole = 0;
  int blind = 0;
  int buried = 0;
  for (Via* via : boardRef.getVias()) {
    if (via->firstLayer() == 0 && via->lastLayer() == *layers.totalCount - 1) {
      throughHole++;
    } else if (via->firstLayer() == 0 || via->lastLayer() == *layers.totalCount - 1) {
      blind++;
    } else {
      buried++;
    }
  }
  vias.throughHoleCount = throughHole;
  vias.blindCount = blind;
  vias.buriedCount = buried;
  if (includeClearanceViolations) {
    drc::DesignRulesChecker clearanceDrc(boardRef);
    std::vector<drc::ClearanceViolation> violationsList = clearanceDrc.getAllClearanceViolations();
    clearanceViolations.totalCount = static_cast<int>(violationsList.size());
    if (!violationsList.empty()) {
      double minViolation = DBL_MAX;
      double maxViolation = 0.0;
      double sumViolation = 0.0;
      for (const drc::ClearanceViolation& cv : violationsList) {
        double shortfall = shortfallUm(cv, boardUnitToUmFactor);
        minViolation = std::min(minViolation, shortfall);
        maxViolation = std::max(maxViolation, shortfall);
        sumViolation += shortfall;
      }
      clearanceViolations.totalViolationUm = sumViolation;
      clearanceViolations.minViolationUm = minViolation;
      clearanceViolations.maxViolationUm = maxViolation;
      clearanceViolations.avgViolationUm = sumViolation / static_cast<double>(violationsList.size());
    } else {
      clearanceViolations.totalViolationUm = 0.0;
      clearanceViolations.minViolationUm = 0.0;
      clearanceViolations.maxViolationUm = 0.0;
      clearanceViolations.avgViolationUm = 0.0;
    }
    clearanceViolations.preExistingCount = boardRef.preExistingClearanceViolationsCount;
    int unfixable = 0;
    double fixableViolationUm = 0.0;
    for (const drc::ClearanceViolation& cv : violationsList) {
      if (cv.isUnfixable()) {
        unfixable++;
      } else {
        fixableViolationUm += shortfallUm(cv, boardUnitToUmFactor);
      }
    }
    clearanceViolations.unfixableCount = unfixable;
    clearanceViolations.fixableViolationUm = fixableViolationUm;
    clearanceViolations.newOrChangedCount =
        boardRef.clearanceBaseline ? std::optional<int>(boardRef.clearanceBaseline->countNewOrChanged(violationsList))
                                   : std::nullopt;
    clearanceViolations.routerIntroducedCount =
        std::max(0, *clearanceViolations.totalCount - boardRef.preExistingClearanceViolationsCount);
  } else {
    clearanceViolations.totalCount = 0;
    clearanceViolations.preExistingCount = 0;
    clearanceViolations.unfixableCount = 0;
    clearanceViolations.newOrChangedCount = 0;
    clearanceViolations.routerIntroducedCount = 0;
    clearanceViolations.totalViolationUm = 0.0;
    clearanceViolations.fixableViolationUm = 0.0;
    clearanceViolations.minViolationUm = 0.0;
    clearanceViolations.maxViolationUm = 0.0;
    clearanceViolations.avgViolationUm = 0.0;
  }
  Unit targetUnit = unitArg ? *unitArg : Unit::MM;
  if (targetUnit != communication.unit) {
    Unit fromUnit = communication.unit;
    Unit toUnit = targetUnit;
    auto sc = [&](float value) {
      return static_cast<float>(board::model::structure::scale(value, fromUnit, toUnit));
    };
    unit = board::model::structure::toString(targetUnit);
    board.boundingBox = BoardStatisticsRectangle{sc(board.boundingBox->x), sc(board.boundingBox->y),
                                                 sc(board.boundingBox->width), sc(board.boundingBox->height)};
    board.size = BoardStatisticsRectangle{0, 0, sc(board.size->width), sc(board.size->height)};
    traces.totalLength = sc(*traces.totalLength);
    traces.totalWeightedLength = sc(*traces.totalWeightedLength);
    traces.averageLength = sc(*traces.averageLength);
    traces.totalHorizontalLength = sc(*traces.totalHorizontalLength);
    traces.totalVerticalLength = sc(*traces.totalVerticalLength);
    traces.totalAngledLength = sc(*traces.totalAngledLength);
  }
  std::vector<Pin*> smdPins = boardRef.getSmdPins();
  int total = 0;
  int escaped = 0;
  int alreadyConnected = 0;
  std::map<Item*, ItemSet> contacts;
  std::map<int, std::vector<Item*>> connectableItems;
  for (Pin* pin : smdPins) {
    if (pin->netCount() > 0) {
      total++;
      int netNumber = pin->getNetNumber(0);
      bool connected = netNumber > 0 ? isConnectedToWholeNet(boardRef, *pin, netNumber, contacts, connectableItems)
                                     : pin->getUnconnectedSet(netNumber).empty();
      if (connected) {
        alreadyConnected++;
      }
      if (isPinEscaped(*pin)) {
        escaped++;
      }
    }
  }
  fanout.totalSmdPins = total;
  fanout.pinsToEscape = total - alreadyConnected;
  fanout.escapedCount = escaped;
}

bool BoardStatistics::isPinEscaped(Pin& pin) {
  ItemSet contacts = pin.getNormalContacts();
  for (Item* contact : contacts) {
    if (auto* trace = dynamic_cast<Trace*>(contact); trace != nullptr) {
      if (trace->clearanceViolations().empty()) {
        return true;
      }
    } else if (auto* via = dynamic_cast<Via*>(contact); via != nullptr) {
      if (via->clearanceViolations().empty()) {
        ItemSet viaContacts = via->getNormalContacts();
        for (Item* viaContact : viaContacts) {
          if (dynamic_cast<Trace*>(viaContact) != nullptr || dynamic_cast<ConductionArea*>(viaContact) != nullptr) {
            return true;
          }
        }
      }
    } else if (auto* ca = dynamic_cast<ConductionArea*>(contact); ca != nullptr) {
      if (!ca->isFractured()) {
        return true;
      }
    }
  }
  return false;
}

std::optional<std::vector<UnroutedNetFailure>> BoardStatistics::extractUnroutedNetFailures(BasicBoard* board) {
  if (board == nullptr) {
    return std::nullopt;
  }
  return extractUnroutedNetFailuresImpl(*board, board->routingLedger());
}

float BoardStatistics::calculateScore(const settings::RoutingCostSettings& s) const {
  float maximumScore = getMaximumScore(s);
  float penalties = static_cast<float>(connections.incompleteCount.value()) * s.unroutedNetPenalty.value() +
                    static_cast<float>(clearanceViolations.fixableCount()) * s.clearanceViolationPenalty.value() +
                    static_cast<float>(bends.totalCount.value()) * s.bendPenalty.value();
  float traceLengthForCost = traces.totalLengthMm ? *traces.totalLengthMm : traces.totalLength.value();
  float costs = static_cast<float>(traceLengthForCost * s.defaultPreferredDirectionTraceCost.value() +
                                   vias.totalCount.value() * s.viaCosts.value());
  return maximumScore - penalties - costs;
}

float BoardStatistics::getMaximumScore(const settings::RoutingCostSettings& s) const {
  return static_cast<float>(connections.maximumCount.value()) * s.unroutedNetPenalty.value();
}

float BoardStatistics::getLegacyNormalizedScore(const settings::RoutingCostSettings& s) const {
  float maximumScore = getMaximumScore(s);
  if (maximumScore <= 0.0F) {
    return 0.0F;
  }
  return std::max(0.0F, calculateScore(s) / maximumScore) * 1000;
}

float BoardStatistics::getRouterScore(const settings::RoutingCostSettings& s) const {
  return getLegacyNormalizedScore(s);
}

float BoardStatistics::getRouterScore(const settings::RouterSettings* routerSettings) {
  if (routerSettings == nullptr || !routerSettings->routerScoring ||
      routerSettings->routerScoring->version != settings::RouterScoringVersion::V2_CONTINUOUS) {
    return getLegacyNormalizedScore(legacyScoringOrDefault(routerSettings));
  }
  return getV2RouterScore(*routerSettings->routerScoring);
}

float BoardStatistics::getV2RouterScore(const settings::RouterScoreSettings& settings) {
  ensureDifficulty();
  double difficultyValue = difficulty.difficultyD ? std::max(1.0, static_cast<double>(*difficulty.difficultyD)) : 1.0;
  double connectionCount = connections.maximumCount ? std::max(0, *connections.maximumCount) : 0;
  double incomplete = connections.incompleteCount ? std::max(0, *connections.incompleteCount) : 0;
  double violationCount = clearanceViolations.fixableCount();
  double violationDepth = clearanceViolations.fixableShortfallUm();
  double split =
      std::min(1.0, std::max(0.0, static_cast<double>(valueOrDefault(settings.unroutedFreeFraction, 0.5F))));
  double firstHalfWeight = valueOrDefault(settings.unroutedFirstHalfWeight, 1000.0F / 3.0F);
  double secondHalfWeight = valueOrDefault(settings.unroutedSecondHalfWeight, 2000.0F / 3.0F);
  double openFraction = connectionCount > 0 ? incomplete / connectionCount : 0.0;
  double firstHalfOpen;
  double secondHalfOpen;
  if (connectionCount <= 0) {
    firstHalfOpen = 0.0;
    secondHalfOpen = 0.0;
  } else if (split <= 0.0) {
    firstHalfOpen = 0.0;
    secondHalfOpen = openFraction;
  } else if (split >= 1.0) {
    firstHalfOpen = openFraction;
    secondHalfOpen = 0.0;
  } else {
    firstHalfOpen = std::min(1.0, std::max(0.0, (openFraction - split) / (1.0 - split)));
    secondHalfOpen = std::min(1.0, openFraction / split);
  }
  double unroutedPenalty = firstHalfWeight * firstHalfOpen + secondHalfWeight * secondHalfOpen;
  double drcPenalty =
      valueOrDefault(settings.clearanceViolationCountWeight, 25.0F) * violationCount / difficultyValue;
  double depthScale = std::max(1.0, static_cast<double>(valueOrDefault(settings.clearanceViolationDepthScale, 1000.0F)));
  drcPenalty += valueOrDefault(settings.clearanceViolationDepthWeight, 300.0F) * violationDepth / depthScale /
                difficultyValue;
  return static_cast<float>(std::max(0.0, 1000.0 - unroutedPenalty - drcPenalty));
}

void BoardStatistics::ensureDifficulty() {
  if (difficulty.difficultyD) {
    return;
  }
  if (!difficulty.pinCount || *difficulty.pinCount <= 0) {
    if (items.pinCount && *items.pinCount > 0) {
      difficulty.pinCount = items.pinCount;
    } else if (pads.totalCount && *pads.totalCount > 0) {
      difficulty.pinCount = pads.totalCount;
    } else {
      difficulty.pinCount = 0;
    }
  }
  if (!difficulty.signalLayerCount || *difficulty.signalLayerCount <= 0) {
    if (layers.signalCount && *layers.signalCount > 0) {
      difficulty.signalLayerCount = layers.signalCount;
    } else if (layers.totalCount && *layers.totalCount > 0) {
      difficulty.signalLayerCount = layers.totalCount;
    } else {
      difficulty.signalLayerCount = 0;
    }
  }
  if (!difficulty.complexityC || *difficulty.complexityC <= 0) {
    int pins = difficulty.pinCount ? *difficulty.pinCount : 0;
    int layerCount = difficulty.signalLayerCount ? *difficulty.signalLayerCount : 0;
    difficulty.complexityC = std::max(1, pins * layerCount);
  }
  if (!difficulty.difficultyD) {
    difficulty.difficultyD = static_cast<float>(*difficulty.complexityC);
  }
}

float BoardStatistics::getOptimizerScore(const settings::RoutingCostSettings& s) const {
  return getLegacyNormalizedScore(s);
}

float BoardStatistics::getOptimizerScore(const settings::RouterSettings* routerSettings) const {
  if (routerSettings != nullptr && routerSettings->optimizerScoring &&
      routerSettings->optimizerScoring->version == settings::OptimizerScoringVersion::V2_LOWER_BOUND) {
    return getV2OptimizerScore(*routerSettings->optimizerScoring);
  }
  return getLegacyNormalizedScore(legacyScoringOrDefault(routerSettings));
}

float BoardStatistics::getOptimizerRank(const settings::RouterSettings* routerSettings) const {
  if (routerSettings != nullptr && routerSettings->optimizerScoring &&
      routerSettings->optimizerScoring->version == settings::OptimizerScoringVersion::V2_LOWER_BOUND) {
    return static_cast<float>(v2OptimizerScoreUnbounded(*routerSettings->optimizerScoring));
  }
  return getOptimizerScore(routerSettings);
}

float BoardStatistics::getV2OptimizerScore(const settings::OptimizerScoreSettings& settings) const {
  return static_cast<float>(std::max(0.0, v2OptimizerScoreUnbounded(settings)));
}

double BoardStatistics::v2OptimizerScoreUnbounded(const settings::OptimizerScoreSettings& settings) const {
  double difficultyValue = difficulty.difficultyD ? std::max(1.0, static_cast<double>(*difficulty.difficultyD)) : 1.0;
  double minTraceLength = bounds.minTraceLengthMm ? std::max(0.0, static_cast<double>(*bounds.minTraceLengthMm)) : 0.0;
  double minViaCount = bounds.minViaCount ? std::max(0, *bounds.minViaCount) : 0;
  double minBendCount = bounds.minBendCount ? std::max(0, *bounds.minBendCount) : 0;
  double actualTraceLength =
      traces.totalLengthMm ? std::max(0.0, static_cast<double>(*traces.totalLengthMm)) : 0.0;
  double actualViaCount = vias.totalCount ? std::max(0, *vias.totalCount) : 0;
  double actualBendCount = bends.totalCount ? std::max(0, *bends.totalCount) : 0;
  double lengthFloor = std::max(0.0, static_cast<double>(valueOrDefault(settings.lengthFloor, 1.0F)));
  double difficultyFloor = std::max(1.0, static_cast<double>(valueOrDefault(settings.difficultyScaleFloor, 1.0F)));
  double lengthPenalty = valueOrDefault(settings.excessWireLengthWeight, 1000.0F) *
                         std::max(0.0, actualTraceLength - minTraceLength) / std::max(minTraceLength, lengthFloor);
  double viaPenalty = valueOrDefault(settings.excessViaWeight, 2000.0F) *
                      std::max(0.0, actualViaCount - minViaCount) / std::max(difficultyValue, difficultyFloor);
  double bendPenalty = valueOrDefault(settings.excessBendWeight, 500.0F) *
                       std::max(0.0, actualBendCount - minBendCount) / std::max(difficultyValue, difficultyFloor);
  return 1000.0 - lengthPenalty - viaPenalty - bendPenalty;
}

BoardStatistics::OptimizerMetrics BoardStatistics::OptimizerMetrics::of(BasicBoard& board) {
  int viaCount = 0;
  float totalLength = 0.0F;
  float totalWeightedLength = 0.0F;
  int defaultClearanceClass = rules::BoardRules::defaultClearanceClass();
  for (Item* currentItem : board.getItems()) {
    if (dynamic_cast<Via*>(currentItem) != nullptr) {
      viaCount++;
    } else if (auto* currentTrace = dynamic_cast<Trace*>(currentItem); currentTrace != nullptr) {
      totalLength += static_cast<float>(currentTrace->getLength());
      FixedState fixedState = currentTrace->getFixedState();
      if (fixedState == FixedState::UNFIXED || fixedState == FixedState::SHOVE_FIXED) {
        totalWeightedLength += static_cast<float>(weightedTraceLength(board, *currentTrace, defaultClearanceClass));
      }
    }
  }
  Unit boardUnit = board.communication->unit;
  if (boardUnit != Unit::MM) {
    totalLength = static_cast<float>(board::model::structure::scale(totalLength, boardUnit, Unit::MM));
    totalWeightedLength = static_cast<float>(board::model::structure::scale(totalWeightedLength, boardUnit, Unit::MM));
  }
  return OptimizerMetrics{viaCount, totalLength, totalWeightedLength};
}

}  // namespace freerouting::core::scoring
