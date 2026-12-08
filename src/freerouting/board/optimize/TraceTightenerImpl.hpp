#pragma once
// Ports of the package-private app.freerouting.board.optimize.TraceTightener45,
// TraceTightener90 and TraceTightenerAnyAngle.

#include "freerouting/board/optimize/TraceTightener.hpp"

namespace freerouting::board::optimize {

/// Pull tight for traces restricted to 45 degree angles.
class TraceTightener45 : public TraceTightener {
 public:
  TraceTightener45(facade::RoutingBoard& board, std::vector<int> onlyNetNoArr,
                   datastructures::Stoppable* stoppableThread, int timeLimit,
                   geometry::planar::PointPtr keepPoint, int keepPointLayer)
      : TraceTightener(board, std::move(onlyNetNoArr), stoppableThread, timeLimit,
                       std::move(keepPoint), keepPointLayer) {}

  using TraceTightener::pullTight;
  geometry::planar::PolylinePtr pullTight(const geometry::planar::PolylinePtr& polyline) override;

 protected:
  geometry::planar::PolylinePtr smoothenStartCornerAtTrace(model::trace::PolylineTrace& trace) override;
  geometry::planar::PolylinePtr smoothenEndCornerAtTrace(model::trace::PolylineTrace& trace) override;

 private:
  geometry::planar::PolylinePtr reduceCorners(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::PolylinePtr smoothenCorners(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::LinePtr smoothenSharpCorner(const std::vector<geometry::planar::LinePtr>& lines, int no);
  geometry::planar::LinePtr smoothenNonIntegerCorner(const std::vector<geometry::planar::LinePtr>& lines,
                                                     int no);
  geometry::planar::LinePtr smoothenCorner(const std::vector<geometry::planar::LinePtr>& lines, int no);
};

/// Pull tight for traces restricted to 90 degree angles.
class TraceTightener90 : public TraceTightener {
 public:
  TraceTightener90(facade::RoutingBoard& board, std::vector<int> onlyNetNoArr,
                   datastructures::Stoppable* stoppableThread, int timeLimit,
                   geometry::planar::PointPtr keepPoint, int keepPointLayer)
      : TraceTightener(board, std::move(onlyNetNoArr), stoppableThread, timeLimit,
                       std::move(keepPoint), keepPointLayer) {}

  using TraceTightener::pullTight;
  geometry::planar::PolylinePtr pullTight(const geometry::planar::PolylinePtr& polyline) override;

 protected:
  geometry::planar::PolylinePtr smoothenStartCornerAtTrace(model::trace::PolylineTrace&) override {
    return nullptr;
  }
  geometry::planar::PolylinePtr smoothenEndCornerAtTrace(model::trace::PolylineTrace&) override {
    return nullptr;
  }

 private:
  geometry::planar::PolylinePtr trySkipSecondCorner(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::PolylinePtr trySkipCorners(const geometry::planar::PolylinePtr& polyline);
};

/// Pull tight for traces without angle restriction.
class TraceTightenerAnyAngle : public TraceTightener {
 public:
  TraceTightenerAnyAngle(facade::RoutingBoard& board, std::vector<int> onlyNetNoArr,
                         datastructures::Stoppable* stoppableThread, int timeLimit,
                         geometry::planar::PointPtr keepPoint, int keepPointLayer)
      : TraceTightener(board, std::move(onlyNetNoArr), stoppableThread, timeLimit,
                       std::move(keepPoint), keepPointLayer) {}

  using TraceTightener::pullTight;
  geometry::planar::PolylinePtr pullTight(const geometry::planar::PolylinePtr& polyline) override;

 protected:
  geometry::planar::PolylinePtr repositionLines(const geometry::planar::PolylinePtr& polyline) override;
  geometry::planar::LinePtr repositionLine(const std::vector<geometry::planar::LinePtr>& lines,
                                           int startNo) override;
  geometry::planar::PolylinePtr smoothenStartCornerAtTrace(model::trace::PolylineTrace& trace) override;
  geometry::planar::PolylinePtr smoothenEndCornerAtTrace(model::trace::PolylineTrace& trace) override;

 private:
  static constexpr double SKIP_LENGTH = 10.0;

  geometry::planar::PolylinePtr reduceCorners(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::PolylinePtr smoothenCorners(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::PolylinePtr reduceLines(const geometry::planar::PolylinePtr& polyline);
  geometry::planar::LinePtr smoothenCorner(const std::vector<geometry::planar::LinePtr>& lines,
                                           int startNo);
  geometry::planar::PolylinePtr skipLines(const geometry::planar::PolylinePtr& polyline);
};

}  // namespace freerouting::board::optimize
