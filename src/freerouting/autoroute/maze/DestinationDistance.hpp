#pragma once
// Port of app.freerouting.autoroute.maze.DestinationDistance

#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"

#include <vector>

namespace freerouting::geometry::planar {
struct FloatPoint;
}

namespace freerouting::autoroute::maze {

/// Calculation of a good lower bound for the distance between a new MazeExpansionElement and the
/// destination set of the expansion.
class DestinationDistance {
 public:
  DestinationDistance(std::vector<ExpansionCostFactor> traceCosts, std::vector<bool> layerActive,
                      double minNormalViaCost, double minCheapViaCost);

  void join(const geometry::planar::IntBox& box, int layer);
  double calculate(const geometry::planar::FloatPoint& point, int layer) const;
  /// The lower bound with one via of the cheapest path prepaid.
  double calculateWithPrepaidVia(const geometry::planar::FloatPoint& point, int layer) const;
  double calculate(const geometry::planar::IntBox& box, int layer) const;
  double calculateCheapDistance(const geometry::planar::IntBox& box, int layer);

  double minComponentSideTraceCost = 0;
  double maxComponentSideTraceCost = 0;
  double minSolderSideTraceCost = 0;
  double maxSolderSideTraceCost = 0;
  double maxInnerSideTraceCost = 0;
  double minComponentInnerTraceCost = 0;
  double minSolderInnerTraceCost = 0;
  double minComponentSolderInnerTraceCost = 0;

 private:
  struct LowerBound {
    double cost = 2147483647.0;  // Integer.MAX_VALUE
    int viaCount = 0;
    void assign(double candidate, int vias) {
      cost = candidate;
      viaCount = vias;
    }
    void consider(double candidate, int vias) {
      if (candidate < cost) assign(candidate, vias);
    }
  };

  LowerBound lowerBound(const geometry::planar::IntBox& box, int layer) const;
  void considerInactiveInnerPlane(LowerBound& result, double innerSideMaxDelta, double innerSideMinDelta) const;

  std::vector<ExpansionCostFactor> traceCosts_;
  std::vector<bool> layerActive_;
  int layerCount_;
  int activeLayerCount_;
  double minCheapViaCost_;
  double minNormalViaCost_;
  geometry::planar::IntBoxPtr componentSideBox_ = geometry::planar::IntBox::EMPTY();
  geometry::planar::IntBoxPtr solderSideBox_ = geometry::planar::IntBox::EMPTY();
  geometry::planar::IntBoxPtr innerSideBox_ = geometry::planar::IntBox::EMPTY();
  bool boxIsEmpty_ = true;
  bool componentSideBoxIsEmpty_ = true;
  bool solderSideBoxIsEmpty_ = true;
  bool innerSideBoxIsEmpty_ = true;
};

}  // namespace freerouting::autoroute::maze
