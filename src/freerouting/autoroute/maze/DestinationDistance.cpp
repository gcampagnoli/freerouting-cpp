// Port of app.freerouting.autoroute.maze.DestinationDistance

#include "freerouting/autoroute/maze/DestinationDistance.hpp"

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::autoroute::maze {

namespace planar = geometry::planar;

DestinationDistance::DestinationDistance(std::vector<ExpansionCostFactor> traceCosts,
                                         std::vector<bool> layerActive, double minNormalViaCost,
                                         double minCheapViaCost)
    : traceCosts_(std::move(traceCosts)),
      layerActive_(std::move(layerActive)),
      layerCount_(static_cast<int>(layerActive_.size())),
      activeLayerCount_(0),
      minCheapViaCost_(minCheapViaCost),
      minNormalViaCost_(minNormalViaCost) {
  for (int ind = 0; ind < layerCount_; ind++) {
    if (layerActive_[static_cast<size_t>(ind)]) ++activeLayerCount_;
  }
  if (layerActive_[0]) {
    if (traceCosts_[0].horizontal < traceCosts_[0].vertical) {
      minComponentSideTraceCost = traceCosts_[0].horizontal;
      maxComponentSideTraceCost = traceCosts_[0].vertical;
    } else {
      minComponentSideTraceCost = traceCosts_[0].vertical;
      maxComponentSideTraceCost = traceCosts_[0].horizontal;
    }
  }
  if (layerActive_[static_cast<size_t>(layerCount_ - 1)]) {
    const ExpansionCostFactor& currentTraceCost = traceCosts_[static_cast<size_t>(layerCount_ - 1)];
    if (currentTraceCost.horizontal < currentTraceCost.vertical) {
      minSolderSideTraceCost = currentTraceCost.horizontal;
      maxSolderSideTraceCost = currentTraceCost.vertical;
    } else {
      minSolderSideTraceCost = currentTraceCost.vertical;
      maxSolderSideTraceCost = currentTraceCost.horizontal;
    }
  }
  maxInnerSideTraceCost = std::min(maxComponentSideTraceCost, maxSolderSideTraceCost);
  for (int ind2 = 1; ind2 < layerCount_ - 1; ind2++) {
    if (!layerActive_[static_cast<size_t>(ind2)]) continue;
    const ExpansionCostFactor& c = traceCosts_[static_cast<size_t>(ind2)];
    double currentMaxCost = std::max(c.horizontal, c.vertical);
    maxInnerSideTraceCost = std::min(maxInnerSideTraceCost, currentMaxCost);
  }
  minComponentInnerTraceCost = std::min(minComponentSideTraceCost, maxInnerSideTraceCost);
  minSolderInnerTraceCost = std::min(minSolderSideTraceCost, maxInnerSideTraceCost);
  minComponentSolderInnerTraceCost = std::min(minComponentInnerTraceCost, minSolderInnerTraceCost);
}

void DestinationDistance::considerInactiveInnerPlane(LowerBound& result, double innerSideMaxDelta,
                                                     double innerSideMinDelta) const {
  if (!innerSideBoxIsEmpty_) {
    result.consider(innerSideMaxDelta + innerSideMinDelta * minComponentSolderInnerTraceCost + minNormalViaCost_,
                    1);
  }
}

void DestinationDistance::join(const planar::IntBox& box, int layer) {
  if (layer == 0) {
    componentSideBox_ = componentSideBox_->unionWith(box);
    componentSideBoxIsEmpty_ = false;
  } else if (layer == layerCount_ - 1) {
    solderSideBox_ = solderSideBox_->unionWith(box);
    solderSideBoxIsEmpty_ = false;
  } else {
    innerSideBox_ = innerSideBox_->unionWith(box);
    innerSideBoxIsEmpty_ = false;
  }
  boxIsEmpty_ = false;
}

double DestinationDistance::calculate(const planar::FloatPoint& point, int layer) const {
  return calculate(*point.boundingBox(), layer);
}

double DestinationDistance::calculateWithPrepaidVia(const planar::FloatPoint& point, int layer) const {
  LowerBound bound = lowerBound(*point.boundingBox(), layer);
  if (bound.viaCount <= 0) {
    return bound.cost;
  }
  return std::max(0.0, bound.cost - minNormalViaCost_);
}

double DestinationDistance::calculate(const planar::IntBox& box, int layer) const {
  return lowerBound(box, layer).cost;
}

namespace {
/// Java int subtraction (wraps) converted to double.
double delta(int a, int b) { return static_cast<double>(static_cast<int>(static_cast<unsigned>(a) - static_cast<unsigned>(b))); }

void deltas(const planar::IntBox& box, const planar::IntBox& other, double& dx, double& dy) {
  if (box.ll->x > other.ur->x) {
    dx = delta(box.ll->x, other.ur->x);
  } else if (box.ur->x < other.ll->x) {
    dx = delta(other.ll->x, box.ur->x);
  } else {
    dx = 0;
  }
  if (box.ll->y > other.ur->y) {
    dy = delta(box.ll->y, other.ur->y);
  } else if (box.ur->y < other.ll->y) {
    dy = delta(other.ll->y, box.ur->y);
  } else {
    dy = 0;
  }
}

void maxMin(double dx, double dy, double& maxDelta, double& minDelta) {
  if (dx > dy) {
    maxDelta = dx;
    minDelta = dy;
  } else {
    maxDelta = dy;
    minDelta = dx;
  }
}
}  // namespace

DestinationDistance::LowerBound DestinationDistance::lowerBound(const planar::IntBox& box, int layer) const {
  if (boxIsEmpty_) {
    return LowerBound();
  }
  double componentSideDeltaX, componentSideDeltaY, solderSideDeltaX, solderSideDeltaY, innerSideDeltaX,
      innerSideDeltaY;
  deltas(box, *componentSideBox_, componentSideDeltaX, componentSideDeltaY);
  deltas(box, *solderSideBox_, solderSideDeltaX, solderSideDeltaY);
  deltas(box, *innerSideBox_, innerSideDeltaX, innerSideDeltaY);
  double componentSideMaxDelta, componentSideMinDelta, solderSideMaxDelta, solderSideMinDelta, innerSideMaxDelta,
      innerSideMinDelta;
  maxMin(componentSideDeltaX, componentSideDeltaY, componentSideMaxDelta, componentSideMinDelta);
  maxMin(solderSideDeltaX, solderSideDeltaY, solderSideMaxDelta, solderSideMinDelta);
  maxMin(innerSideDeltaX, innerSideDeltaY, innerSideMaxDelta, innerSideMinDelta);
  const double mnv = minNormalViaCost_;
  LowerBound result;
  if (layer == 0) {
    if (!componentSideBoxIsEmpty_) {
      result.assign(box.weightedDistance(*componentSideBox_, traceCosts_[0].horizontal, traceCosts_[0].vertical), 0);
    }
    if (activeLayerCount_ <= 1) {
      return result;
    }
    double tmpDistance;
    if (minSolderSideTraceCost < minComponentSideTraceCost) {
      tmpDistance = minSolderSideTraceCost * solderSideMaxDelta + minComponentSideTraceCost * solderSideMinDelta + mnv;
    } else {
      tmpDistance = minComponentSideTraceCost * solderSideMaxDelta + minSolderSideTraceCost * solderSideMinDelta + mnv;
    }
    result.consider(tmpDistance, 1);
    tmpDistance = componentSideMaxDelta + componentSideMinDelta * minComponentInnerTraceCost + 2 * mnv;
    result.consider(tmpDistance, 2);
    if (activeLayerCount_ == 2) {
      considerInactiveInnerPlane(result, innerSideMaxDelta, innerSideMinDelta);
      return result;
    }
    tmpDistance = innerSideMaxDelta + innerSideMinDelta * minComponentInnerTraceCost + mnv;
    result.consider(tmpDistance, 1);
    tmpDistance = solderSideMaxDelta + +minComponentSolderInnerTraceCost * solderSideMinDelta + 2 * mnv;
    result.consider(tmpDistance, 2);
    tmpDistance = componentSideMaxDelta + componentSideMinDelta + 2 * mnv;
    result.consider(tmpDistance, 2);
    if (activeLayerCount_ == 3) {
      return result;
    }
    tmpDistance = innerSideMaxDelta + innerSideMinDelta + 2 * mnv;
    result.consider(tmpDistance, 2);
    tmpDistance = solderSideMaxDelta + solderSideMinDelta + 3 * mnv;
    result.consider(tmpDistance, 3);
    return result;
  }
  if (layer == layerCount_ - 1) {
    if (!solderSideBoxIsEmpty_) {
      const ExpansionCostFactor& c = traceCosts_[static_cast<size_t>(layer)];
      result.assign(box.weightedDistance(*solderSideBox_, c.horizontal, c.vertical), 0);
    }
    double tmpDistance;
    if (minComponentSideTraceCost < minSolderSideTraceCost) {
      tmpDistance =
          minComponentSideTraceCost * componentSideMaxDelta + minSolderSideTraceCost * componentSideMinDelta + mnv;
    } else {
      tmpDistance =
          minSolderSideTraceCost * componentSideMaxDelta + minComponentSideTraceCost * componentSideMinDelta + mnv;
    }
    result.consider(tmpDistance, 1);
    tmpDistance = solderSideMaxDelta + solderSideMinDelta * minSolderInnerTraceCost + 2 * mnv;
    result.consider(tmpDistance, 2);
    if (activeLayerCount_ <= 2) {
      considerInactiveInnerPlane(result, innerSideMaxDelta, innerSideMinDelta);
      return result;
    }
    tmpDistance = innerSideMinDelta * minSolderInnerTraceCost + innerSideMaxDelta + mnv;
    result.consider(tmpDistance, 1);
    tmpDistance = componentSideMaxDelta + minComponentSolderInnerTraceCost * componentSideMinDelta + 2 * mnv;
    result.consider(tmpDistance, 2);
    tmpDistance = solderSideMaxDelta + solderSideMinDelta + 2 * mnv;
    result.consider(tmpDistance, 2);
    if (activeLayerCount_ == 3) {
      return result;
    }
    tmpDistance = innerSideMaxDelta + innerSideMinDelta + 2 * mnv;
    result.consider(tmpDistance, 2);
    tmpDistance = componentSideMaxDelta + componentSideMinDelta + 3 * mnv;
    result.consider(tmpDistance, 3);
    return result;
  }
  if (!innerSideBoxIsEmpty_) {
    const ExpansionCostFactor& c = traceCosts_[static_cast<size_t>(layer)];
    result.assign(box.weightedDistance(*innerSideBox_, c.horizontal, c.vertical), 0);
  }
  double tmpDistance = innerSideMaxDelta + innerSideMinDelta + mnv;
  result.consider(tmpDistance, 1);
  tmpDistance = componentSideMaxDelta + componentSideMinDelta * minComponentInnerTraceCost + mnv;
  result.consider(tmpDistance, 1);
  tmpDistance = solderSideMaxDelta + solderSideMinDelta * minSolderInnerTraceCost + mnv;
  result.consider(tmpDistance, 1);
  tmpDistance = componentSideMaxDelta + componentSideMinDelta + 2 * mnv;
  result.consider(tmpDistance, 2);
  tmpDistance = solderSideMaxDelta + solderSideMinDelta + 2 * mnv;
  result.consider(tmpDistance, 2);
  return result;
}

double DestinationDistance::calculateCheapDistance(const planar::IntBox& box, int layer) {
  double minNormalViaCostSave = minNormalViaCost_;
  minNormalViaCost_ = minCheapViaCost_;
  double result = calculate(box, layer);
  minNormalViaCost_ = minNormalViaCostSave;
  return result;
}

}  // namespace freerouting::autoroute::maze
