#pragma once
// Port of app.freerouting.board.optimize.TraceShover
//
// Java nullable ShapeEntrySide / Direction / TimeLimit / Set<Pin> parameters are nullable
// pointers. Java compares polylines by reference; the port compares the PolylinePtr values.

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/optimize/ShoveCheckCache.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <cstdint>
#include <set>
#include <vector>

namespace freerouting::datastructures {
class TimeLimit;
}
namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Pin;
}
namespace freerouting::board::model::structure {
class ShapeEntrySide;
}

namespace freerouting::board::optimize {

class ShoveCheckCache;

/// Shoves traces aside to make room for a new trace shape.
class TraceShover {
 public:
  using Item = model::items::Item;
  using ShapeEntrySide = model::structure::ShapeEntrySide;
  using PinSet = std::set<model::items::Pin*, datastructures::ComparableLess>;

  explicit TraceShover(facade::RoutingBoard& board) : board_(board) {}

  /// The length the line segment can be shoved without problems (INT_MAX if unlimited).
  static double check(facade::RoutingBoard& board, const geometry::planar::LineSegment& lineSegment,
                      bool shoveToTheLeft, int layer, const std::vector<int>& netNumbers,
                      int traceHalfWidth, int clearanceClassIndex, int maxRecursionDepth,
                      int maxViaRecursionDepth);

  /// True if the obstacles in traceShape can be shoved aside.
  bool check(const geometry::planar::TileShapePtr& traceShape, const ShapeEntrySide* fromSide,
             const geometry::planar::Direction* dir, int layer, const std::vector<int>& netNumbers,
             int clearanceClassIndex, int maxRecursionDepth, int maxViaRecursionDepth,
             int maxSpringOverRecursionDepth, const datastructures::TimeLimit* timeLimit);

  /// Shoves the obstacles in traceShape aside. False if that was not possible.
  bool insert(const geometry::planar::TileShapePtr& traceShape, const ShapeEntrySide* fromSide,
              int layer, const std::vector<int>& netNumbers, int clearanceClassIndex,
              const std::vector<Item*>* ignoreItems, int maxRecursionDepth,
              int maxViaRecursionDepth, int maxSpringOverRecursionDepth);

  model::items::ItemSet getIgnoreItemsAtTiePins(const geometry::planar::TileShape& traceShape,
                                                int layer, const std::vector<int>& netNumbers);

  /// polyline routed around fixed obstacles; nullptr if that failed.
  geometry::planar::PolylinePtr springOverObstacles(const geometry::planar::PolylinePtr& polyline,
                                                    int halfWidth, int layer,
                                                    const std::vector<int>& netNumbers,
                                                    int clearanceClassIndex,
                                                    const PinSet* contactPins);

 private:
  bool measuredCheck(ShoveCheckCache& cache, const ShoveCheckCache::Key& key,
                     const geometry::planar::TileShapePtr& traceShape,
                     const ShapeEntrySide* fromSide, const geometry::planar::Direction* dir,
                     int layer, const std::vector<int>& netNumbers, int clearanceClassIndex,
                     int maxRecursionDepth, int maxViaRecursionDepth,
                     int maxSpringOverRecursionDepth, int64_t stamp);

  bool checkUncached(const geometry::planar::TileShapePtr& traceShape,
                     const ShapeEntrySide* fromSide, const geometry::planar::Direction* dir,
                     int layer, const std::vector<int>& netNumbers, int clearanceClassIndex,
                     int maxRecursionDepth, int maxViaRecursionDepth,
                     int maxSpringOverRecursionDepth, const datastructures::TimeLimit* timeLimit);

  geometry::planar::PolylinePtr springOver(const geometry::planar::PolylinePtr& polyline,
                                           int halfWidth, int layer,
                                           const std::vector<int>& netNumbers,
                                           int clearanceClassIndex, bool overConnectedPins,
                                           int recursionDepth, const PinSet* contactPins);

  void logObstacles(const char* tag, const std::vector<int>& netNumbers,
                    const geometry::planar::TileShape& traceShape, int tracePieceCount,
                    const model::items::ItemSet& obstacles) const;

  facade::RoutingBoard& board_;
};

}  // namespace freerouting::board::optimize
