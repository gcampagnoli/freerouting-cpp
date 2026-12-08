#pragma once
// Port of app.freerouting.autoroute.pipeline.BallFields, TwoLayerBga and BallEscapeOrder.

#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
class Pin;
}  // namespace freerouting::board::model::items
namespace freerouting::settings {
class RouterSettings;
}

namespace freerouting::autoroute::pipeline {

class BallFields {
 public:
  static constexpr int MIN_BALLS = 16;

  struct Field {
    int layer;
    double x0;
    double y0;
    double x1;
    double y1;
  };

  BallFields(std::vector<Field> fields, double cost) : fields_(std::move(fields)), cost_(cost) {}

  double getCost() const { return cost_; }
  const std::vector<Field>& getFields() const { return fields_; }

  /// nullopt (Java null) if cost <= 0 or no ball field exists.
  static std::optional<BallFields> of(board::facade::BasicBoard& board, double cost);
  static std::optional<Field> fieldOf(const std::vector<board::model::items::Pin*>& pins);
  static std::optional<Field> fieldOf(const std::vector<geometry::planar::FloatPoint>& centres, int layer);
  static int distinct(std::vector<double> values, double tolerance);
  double pathCost(int layer, double fromX, double fromY, double toX, double toY) const;
  static double insideLength(const Field& field, double fromX, double fromY, double toX, double toY);

 private:
  static bool clip(double p, double q, double t[2]);

  std::vector<Field> fields_;
  double cost_;
};

class TwoLayerBga {
 public:
  TwoLayerBga() = delete;
  /// Throws std::invalid_argument for an unknown mode.
  static std::string mode(const settings::RouterSettings& settings);
  static bool isBallGrid(const std::vector<board::model::items::Pin*>& pins);
  static std::vector<std::string> ballGridParts(board::facade::BasicBoard& board);
  /// The log message (nullopt if nothing changed); may disable the fanout or switch its strategy.
  static std::optional<std::string> apply(settings::RouterSettings& settings, board::facade::BasicBoard& board);
};

class BallEscapeOrder {
 public:
  int getBalls() const { return static_cast<int>(ringByPin_.size()); }
  std::optional<int> getRing(int pinId) const;
  /// Throws std::invalid_argument for an unknown mode; nullopt means "auto".
  static std::string checkMode(const std::optional<std::string>& mode);
  /// nullptr (Java null) if the order is off or the board has no ball grid.
  static std::unique_ptr<BallEscapeOrder> of(board::facade::BasicBoard* board, const std::optional<std::string>& mode);
  static std::vector<int> rings(const std::vector<geometry::planar::FloatPoint>& centres);
  int moveToFront(std::vector<board::model::items::Item*>& items) const;

 private:
  BallEscapeOrder(std::map<int, int> ringByPin, bool outerFirst)
      : ringByPin_(std::move(ringByPin)), outerFirst_(outerFirst) {}
  std::map<int, int> ringByPin_;
  bool outerFirst_;
};

}  // namespace freerouting::autoroute::pipeline
