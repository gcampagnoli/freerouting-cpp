#pragma once
// Board study: a diagnostic analysis of the connections to route, done before routing.
//
// Not a port of Java code. It does not change the board or the routing. For every net it takes the
// incomplete connections (the airlines of the minimum spanning tree, as the rats nest shows them)
// and gives each one the circle whose diameter is the airline. From the circles it builds:
//   - the conflicts: airlines of different nets that cross, pins of other nets inside a circle;
//   - the nesting: circles that contain other circles (inner connections route first);
//   - the groups: connections whose circles touch, directly or through others. Groups that do not
//     touch are spatially separate problems, the candidates for a parallel solution.
// The report classifies the groups (free, local, island, dense), estimates the parallel potential
// and shows the plan a planned router would follow. The analysis is deterministic.

#include <iosfwd>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::autoroute::study {

struct BoardStudyOptions {
  /// Groups with at least this many connections are candidates for their own task (critical mass).
  int minGroupSize = 16;
  /// Crossings per connection from which a group counts as dense.
  double denseCrossingsPerConnection = 0.5;
};

/// Analyses the board and writes the report to out.
void writeBoardStudy(board::facade::BasicBoard& board, const BoardStudyOptions& options, std::ostream& out);

}  // namespace freerouting::autoroute::study
