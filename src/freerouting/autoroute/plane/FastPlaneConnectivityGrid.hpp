#pragma once
// Port of app.freerouting.autoroute.plane.FastPlaneConnectivityGrid -- INTERFACE ONLY so far.
//
// The grid rasterization (about 2800 Java lines) is not ported yet. Until it is,
// evaluateFracture reports every conduction area as a single, unfractured island (see
// PORTING.md, "Temporary stubs"). The result types are complete.

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace freerouting::board::model::items {
class Item;
class ConductionArea;
}  // namespace freerouting::board::model::items
namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::autoroute::plane {

class FastPlaneConnectivityGrid {
 public:
  using Item = board::model::items::Item;

  /// Result of a fracture evaluation of a conduction area.
  class PlaneFractureResult {
   public:
    /// Item keys compare by pointer; Java uses identity hashing for this map too.
    using TraceEndIslands = std::map<const Item*, std::array<std::vector<int>, 2>>;

    explicit PlaneFractureResult(std::map<int, std::vector<Item*>> islandItems,
                                 geometry::planar::IntBoxPtr dependencyBox = nullptr,
                                 TraceEndIslands traceEndIslands = {})
        : isFractured(islandItems.size() > 1),
          islandItems(std::move(islandItems)),
          islandCount(static_cast<int>(this->islandItems.size())),
          dependencyBox(std::move(dependencyBox)),
          traceEndIslands(std::move(traceEndIslands)) {}

    const bool isFractured;
    /// Island id (0-based) -> same-net items in that island (Java HashMap<Integer,...>; iterated
    /// in key order here, which is also Java's order for small non-negative Integer keys).
    const std::map<int, std::vector<Item*>> islandItems;
    const int islandCount;
    /// Box outside of which nothing changes this result; nullptr if unknown.
    const geometry::planar::IntBoxPtr dependencyBox;
    const TraceEndIslands traceEndIslands;

    /// Islands touched by one end of trace; nullopt if the trace is not known (Java null).
    std::optional<std::vector<int>> endIslands(const Item* trace, bool first) const {
      auto it = traceEndIslands.find(trace);
      if (it == traceEndIslands.end()) return std::nullopt;
      return it->second[first ? 0 : 1];
    }
  };
  using PlaneFractureResultPtr = std::shared_ptr<const PlaneFractureResult>;

  /// What a conduction area keeps between two evaluations (opaque until the grid is ported).
  class FractureMemo {
   public:
    virtual ~FractureMemo() = default;
  };

  FastPlaneConnectivityGrid() = default;

  PlaneFractureResultPtr evaluateFracture(board::model::items::ConductionArea& ca,
                                          board::facade::BasicBoard& board,
                                          const std::vector<Item*>& sameNetItems,
                                          FractureMemo* memo);
};

}  // namespace freerouting::autoroute::plane
