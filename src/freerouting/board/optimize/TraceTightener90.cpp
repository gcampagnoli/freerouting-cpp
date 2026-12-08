// Port of app.freerouting.board.optimize.TraceTightener90

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/optimize/TraceTightenerImpl.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"

namespace freerouting::board::optimize {

using namespace geometry::planar;

PolylinePtr TraceTightener90::pullTight(const PolylinePtr& polyline) {
  PolylinePtr newResult = avoidAcidTraps(polyline);
  PolylinePtr prevResult;
  for (int rounds = 0; newResult != prevResult && !mustStopAfter(rounds); ++rounds) {
    prevResult = newResult;
    PolylinePtr tmp1 = trySkipSecondCorner(prevResult);
    PolylinePtr tmp2 = trySkipCorners(tmp1);
    newResult = repositionLines(tmp2);
  }
  return newResult;
}

PolylinePtr TraceTightener90::trySkipSecondCorner(const PolylinePtr& polyline) {
  const std::vector<LinePtr>& lines = polyline->lines;
  if (lines.size() < 5) return polyline;
  std::vector<LinePtr> checkLines{lines[1], lines[0], lines[3], lines[4]};
  PolylinePtr checkPolyline = Polyline::make(checkLines);
  if (checkPolyline->lines.size() != 4 ||
      (currentClipShape && !currentClipShape->contains(checkPolyline->cornerApprox(1)))) {
    return polyline;
  }
  for (int i = 0; i < 2; i++) {
    if (!checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, i))) return polyline;
  }
  std::vector<LinePtr> newLines{lines[1], lines[0]};
  newLines.insert(newLines.end(), lines.begin() + 3, lines.end());
  return Polyline::make(newLines);
}

PolylinePtr TraceTightener90::trySkipCorners(const PolylinePtr& polyline) {
  const std::vector<LinePtr>& lines = polyline->lines;
  const int lineCount = static_cast<int>(lines.size());
  if (lineCount < 5) return polyline;
  auto L = [&lines](int i) -> const LinePtr& { return lines.at(static_cast<size_t>(i)); };
  std::vector<LinePtr> newLines(static_cast<size_t>(lineCount));
  newLines[0] = lines[0];
  newLines[1] = lines[1];
  int newLineIndex = 1;
  bool polylineChanged = false;
  std::vector<LinePtr> checkLines(4);
  bool secondLastCornerSkipped = false;
  for (int i = 5; i <= lineCount; i++) {
    bool skipLines = false;
    bool inClipShape =
        !currentClipShape || currentClipShape->contains(polyline->cornerApprox(i - 3));
    if (inClipShape) {
      checkLines[0] = newLines.at(static_cast<size_t>(newLineIndex - 1));
      checkLines[1] = newLines.at(static_cast<size_t>(newLineIndex));
      checkLines[2] = L(i - 1);
      checkLines[3] = i < lineCount ? L(i) : L(i - 2);
      PolylinePtr checkPolyline = Polyline::make(checkLines);
      skipLines = checkPolyline->lines.size() == 4 &&
                  (!currentClipShape || currentClipShape->contains(checkPolyline->cornerApprox(1)));
      if (skipLines) skipLines = checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, 0));
      if (skipLines) skipLines = checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, 1));
    }
    if (skipLines) {
      if (i == lineCount) secondLastCornerSkipped = true;
      if (board.changedArea) {
        joinChangedArea(checkLines[1]->intersectionApprox(*checkLines[2]));
        joinChangedArea(L(i - 2)->intersectionApprox(*L(i - 3)));
      }
      polylineChanged = true;
      ++i;
    } else {
      ++newLineIndex;
      newLines.at(static_cast<size_t>(newLineIndex)) = L(i - 3);
    }
  }
  if (!polylineChanged) return polyline;
  if (secondLastCornerSkipped) {
    ++newLineIndex;
    newLines.at(static_cast<size_t>(newLineIndex)) = L(lineCount - 1);
    ++newLineIndex;
    newLines.at(static_cast<size_t>(newLineIndex)) = L(lineCount - 2);
  } else {
    for (int i = 3; i > 0; i--) {
      ++newLineIndex;
      newLines.at(static_cast<size_t>(newLineIndex)) = L(lineCount - i);
    }
  }
  newLines.resize(static_cast<size_t>(newLineIndex + 1));
  return Polyline::make(newLines);
}

}  // namespace freerouting::board::optimize
