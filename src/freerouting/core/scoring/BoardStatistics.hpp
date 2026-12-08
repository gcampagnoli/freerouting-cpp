#pragma once
// Port of app.freerouting.core.scoring.BoardStatistics and its plain data classes
// (BoardStatisticsBoard, ...Layers, ...Items, ...Components, ...Pads, ...Nets, ...Connections,
// ...Traces, ...Bends, ...Vias, ...ClearanceViolations, ...Difficulty, ...Bounds, ...Rectangle,
// BoardStatisticsFanout, UnroutedNetFailure, OptimizerMetrics).
//
// Java Integer / Float / Double fields are std::optional. Not ported: the byte[] constructor
// (statistics of a raw SES / DSN / KiCad JSON file, used by the API only), toString (JSON) and
// newOrChangedCount uses board.clearanceBaseline when set (nullopt otherwise).

#include "freerouting/autoroute/FailureReason.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Pin;
}

namespace freerouting::core::scoring {

struct BoardStatisticsRectangle {
  float x = 0;
  float y = 0;
  float width = 0;
  float height = 0;
};

struct BoardStatisticsBoard {
  std::optional<BoardStatisticsRectangle> boundingBox;
  std::optional<BoardStatisticsRectangle> size;
  std::optional<float> areaCm2;
};

struct BoardStatisticsLayers {
  std::optional<int> totalCount;
  std::optional<int> signalCount;
};

struct BoardStatisticsItems {
  std::optional<int> totalCount;
  std::optional<int> traceCount;
  std::optional<int> viaCount;
  std::optional<int> conductionAreaCount;
  std::optional<int> drillItemCount;
  std::optional<int> pinCount;
  std::optional<int> componentOutlineCount;
  std::optional<int> otherCount;
};

struct BoardStatisticsComponents {
  std::optional<int> totalCount;
};

struct BoardStatisticsPads {
  std::optional<int> totalCount;
};

struct BoardStatisticsNets {
  std::optional<int> totalCount;
  std::optional<int> classCount;
};

struct BoardStatisticsConnections {
  std::optional<int> maximumCount;
  std::optional<int> incompleteCount;
  std::optional<int> designBlockedCount;
};

struct BoardStatisticsTraces {
  std::optional<int> totalCount;
  std::optional<int> totalSegmentCount;
  std::optional<float> totalLength;
  std::optional<float> totalLengthMm;
  std::optional<float> totalWeightedLength;
  std::optional<float> averageLength;
  std::optional<float> totalVerticalLength;
  std::optional<float> totalHorizontalLength;
  std::optional<float> totalAngledLength;
};

struct BoardStatisticsBends {
  std::optional<int> totalCount;
  std::optional<int> ninetyDegreeCount;
  std::optional<int> fortyFiveDegreeCount;
  std::optional<int> otherAngleCount;
};

struct BoardStatisticsVias {
  std::optional<int> totalCount;
  std::optional<int> throughHoleCount;
  std::optional<int> blindCount;
  std::optional<int> buriedCount;
};

struct BoardStatisticsClearanceViolations {
  std::optional<int> totalCount;
  std::optional<int> preExistingCount = 0;
  std::optional<int> unfixableCount = 0;
  std::optional<int> routerIntroducedCount = 0;
  std::optional<int> newOrChangedCount;
  std::optional<double> totalViolationUm;
  std::optional<double> fixableViolationUm;
  std::optional<double> minViolationUm;
  std::optional<double> maxViolationUm;
  std::optional<double> avgViolationUm;

  int fixableCount() const;
  double fixableShortfallUm() const;
};

struct BoardStatisticsDifficulty {
  std::optional<int> pinCount;
  std::optional<int> signalLayerCount;
  std::optional<int> complexityC;
  std::optional<float> difficultyD;
  std::optional<float> boardAreaCm2;
};

struct BoardStatisticsBounds {
  std::optional<float> minTraceLengthMm;
  std::optional<int> minViaCount;
  std::optional<int> minBendCount;
};

struct BoardStatisticsFanout {
  int totalSmdPins = 0;
  int pinsToEscape = 0;
  int escapedCount = 0;
};

/// Port of UnroutedNetFailure.
struct UnroutedNetFailure {
  std::string netName;
  std::string failureType;
  std::string category;
  bool retryable = false;
  bool permanentBlocker = false;
  std::string description;

  static UnroutedNetFailure fromFailureReason(const std::string& netName, const autoroute::FailureReason& reason);
  bool operator==(const UnroutedNetFailure&) const = default;
  std::string toString() const;
};

class BoardStatistics {
 public:
  std::optional<std::string> host;
  std::optional<std::string> unit;
  BoardStatisticsBoard board;
  BoardStatisticsLayers layers;
  BoardStatisticsItems items;
  BoardStatisticsComponents components;
  BoardStatisticsPads pads;
  BoardStatisticsNets nets;
  BoardStatisticsConnections connections;
  BoardStatisticsTraces traces;
  BoardStatisticsBends bends;
  BoardStatisticsVias vias;
  BoardStatisticsClearanceViolations clearanceViolations;
  BoardStatisticsDifficulty difficulty;
  BoardStatisticsBounds bounds;
  BoardStatisticsFanout fanout;
  /// nullopt (Java null) when all nets are routed or no failure reasons are recorded.
  std::optional<std::vector<UnroutedNetFailure>> unroutedNetFailures;

  BoardStatistics() = default;
  /// unit nullopt means MM (Java null).
  explicit BoardStatistics(board::facade::BasicBoard& board,
                           std::optional<board::model::structure::Unit> unit = std::nullopt,
                           bool includeClearanceViolations = true, bool includeConnections = true);

  static bool isPinEscaped(board::model::items::Pin& pin);
  static std::optional<std::vector<UnroutedNetFailure>> extractUnroutedNetFailures(board::facade::BasicBoard* board);

  float calculateScore(const settings::RoutingCostSettings& scoringSettings) const;
  float getMaximumScore(const settings::RoutingCostSettings& scoringSettings) const;
  float getRouterScore(const settings::RoutingCostSettings& scoringSettings) const;
  /// routerSettings may be nullptr.
  float getRouterScore(const settings::RouterSettings* routerSettings);
  void ensureDifficulty();
  float getOptimizerScore(const settings::RoutingCostSettings& scoringSettings) const;
  float getOptimizerScore(const settings::RouterSettings* routerSettings) const;
  float getOptimizerRank(const settings::RouterSettings* routerSettings) const;

  /// Port of the record BoardStatistics.OptimizerMetrics.
  struct OptimizerMetrics {
    int viaCount;
    float totalLength;
    float totalWeightedLength;
    static OptimizerMetrics of(board::facade::BasicBoard& board);
    bool operator==(const OptimizerMetrics&) const = default;
  };

 private:
  float getLegacyNormalizedScore(const settings::RoutingCostSettings& scoringSettings) const;
  float getV2RouterScore(const settings::RouterScoreSettings& settings);
  float getV2OptimizerScore(const settings::OptimizerScoreSettings& settings) const;
  double v2OptimizerScoreUnbounded(const settings::OptimizerScoreSettings& settings) const;
};

/// Port of BoardStatisticsBoundsCalculator (package private in Java). The Java WeakHashMap cache
/// keyed by board is not ported: the result depends only on the (fixed) terminals and rules.
BoardStatisticsBounds calculateBoardStatisticsBounds(board::facade::BasicBoard& board);

}  // namespace freerouting::core::scoring
