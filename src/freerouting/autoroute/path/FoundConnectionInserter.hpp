#pragma once
// Port of app.freerouting.autoroute.path.FoundConnectionInserter
//
// Java compares the Point references returned by the forced trace insertion with the corners of
// the inserted polyline; the C++ board returns the same shared_ptr objects, so the comparisons
// are shared_ptr identity comparisons. The compare_trace_* traces and the U27 fanout diagnostics
// (a no-op without trace logging) of Java are dropped.

#include "freerouting/autoroute/path/FoundConnectionLocator.hpp"
#include "freerouting/autoroute/path/PlannedConnection.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Pin;
}

namespace freerouting::autoroute::path {

/// Inserts the traces and vias of a connection found by the autoroute algorithm.
class FoundConnectionInserter {
 public:
  /// nullptr (Java null) if the insertion failed.
  static std::unique_ptr<FoundConnectionInserter> getInstance(const FoundConnectionLocator& connection,
                                                              board::facade::RoutingBoard& board,
                                                              maze::AutorouteControl& ctrl);
  static std::unique_ptr<FoundConnectionInserter> insertSegments(board::facade::RoutingBoard& board,
                                                                 maze::AutorouteControl& ctrl,
                                                                 board::model::items::Item* startItem,
                                                                 board::model::items::Item* targetItem, int startLayer,
                                                                 int targetLayer,
                                                                 const std::vector<PlannedConnection::Segment>& segments);

  bool insertNeckdown(const geometry::planar::PointPtr& fromCorner, const geometry::planar::PointPtr& toCorner,
                      int layer, board::model::items::Pin* startPin, board::model::items::Pin* endPin);

 private:
  struct TerminalAnchor {
    board::model::items::ItemSet component;
    geometry::planar::PointPtr point;
    int layer;
    bool fanoutEnd;
  };

  FoundConnectionInserter(board::facade::RoutingBoard& board, maze::AutorouteControl& ctrl)
      : board_(board), ctrl_(ctrl) {}

  bool insertTrace(const PlannedConnection::Segment& trace);
  void removeTraceStubs(const PlannedConnection::Segment& trace);
  static bool isContinuousPlan(const std::vector<PlannedConnection::Segment>& segments, int layerCount);
  std::optional<TerminalAnchor> captureTerminal(board::model::items::Item* item,
                                                const geometry::planar::IntPointPtr& endpoint, int layer,
                                                bool fanoutEnd);
  board::model::items::ItemSet resolveTerminal(const TerminalAnchor& anchor);
  bool connectsTerminals(const TerminalAnchor& start, const TerminalAnchor& target);
  board::model::items::ItemSet terminalComponent(board::model::items::Item* start);
  bool insertFanoutMicroNeckdown(const geometry::planar::PointPtr& okPoint,
                                 const geometry::planar::PointPtr& targetPoint, int layer,
                                 const std::vector<int>& netNumbers, board::model::items::Pin* startPin,
                                 board::model::items::Pin* endPin);
  bool reachesNeckdownZone(const geometry::planar::Point& a, const geometry::planar::Point& b, int layer,
                           board::model::items::Pin* pin);
  double pinNeckDownDistance(board::model::items::Pin& pin, int layer);
  geometry::planar::PointPtr tryNeckDown(const geometry::planar::PointPtr& fromCorner,
                                         const geometry::planar::PointPtr& toCorner, int layer,
                                         board::model::items::Pin& pin, bool atStart);
  bool insertVia(const geometry::planar::PointPtr& location, int inputFromLayer, int inputToLayer);
  geometry::planar::PointPtr insertSegment(const geometry::planar::PointPtr& fromCorner,
                                           const geometry::planar::PointPtr& toCorner, int halfWidth, int layer,
                                           const std::vector<int>& netNumbers);

  board::facade::RoutingBoard& board_;
  maze::AutorouteControl& ctrl_;
  geometry::planar::IntPointPtr lastCorner_;
  geometry::planar::IntPointPtr firstCorner_;
};

}  // namespace freerouting::autoroute::path
