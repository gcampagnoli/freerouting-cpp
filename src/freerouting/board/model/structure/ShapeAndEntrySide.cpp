// Port of app.freerouting.board.model.structure.ShapeAndEntrySide

#include "freerouting/board/model/structure/ShapeAndEntrySide.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"

namespace freerouting::board::model::structure {

using namespace geometry::planar;

namespace {

LinePtr calcCutlineAtEnd(int index, trace::PolylineTrace& trace) {
  const Polyline& traceLines = *trace.polyline();
  const searchtree::ShapeSearchTree& searchTree = trace.board->searchTreeManager->getDefaultTree();
  const int lineCount = static_cast<int>(traceLines.lines.size());
  if (index == lineCount - 3 ||
      traceLines.cornerApprox(lineCount - 2).distance(traceLines.cornerApprox(index + 1)) <
          trace.getCompensatedHalfWidth(searchTree)) {
    const LinePtr& currentLine = traceLines.lines[static_cast<size_t>(lineCount - 1)];
    FloatPoint is = traceLines.cornerApprox(lineCount - 3);
    return currentLine->sideOf(is) == Side::ON_THE_LEFT ? currentLine->opposite() : currentLine;
  }
  return nullptr;
}

LinePtr calcCutlineAtStart(int index, trace::PolylineTrace& trace) {
  const Polyline& traceLines = *trace.polyline();
  const searchtree::ShapeSearchTree& searchTree = trace.board->searchTreeManager->getDefaultTree();
  if (index == 0 || traceLines.cornerApprox(0).distance(traceLines.cornerApprox(index)) <
                        trace.getCompensatedHalfWidth(searchTree)) {
    const LinePtr& currentLine = traceLines.lines[0];
    FloatPoint is = traceLines.cornerApprox(1);
    return currentLine->sideOf(is) == Side::ON_THE_LEFT ? currentLine->opposite() : currentLine;
  }
  return nullptr;
}

}  // namespace

ShapeAndEntrySide::ShapeAndEntrySide(trace::PolylineTrace& trace, int index, bool orthogonal,
                                     bool inShoveCheck) {
  const searchtree::ShapeSearchTree& searchTree = trace.board->searchTreeManager->getDefaultTree();
  TileShapePtr currentShape = trace.getTreeShape(searchTree, index);
  std::optional<ShapeEntrySide> currentFromSide;
  bool cutOffAtStart = false;
  bool cutOffAtEnd = false;
  if (orthogonal) {
    currentShape = currentShape->boundingBox();
  } else {
    currentShape = currentShape->toSimplex();
    LinePtr endCutline = calcCutlineAtEnd(index, trace);
    if (endCutline) {
      TileShapePtr cutPlane = TileShape::getInstance(endCutline);
      TileShapePtr tmpShape = currentShape->intersection(*cutPlane);
      if (tmpShape != currentShape && !tmpShape->isEmpty()) {
        currentShape = tmpShape->toSimplex();
        cutOffAtEnd = true;
      }
    }
    LinePtr startCutline = calcCutlineAtStart(index, trace);
    if (startCutline) {
      TileShapePtr cutPlane = TileShape::getInstance(startCutline);
      TileShapePtr tmpShape = currentShape->intersection(*cutPlane);
      if (tmpShape != currentShape && !tmpShape->isEmpty()) {
        currentShape = tmpShape->toSimplex();
        cutOffAtStart = true;
      }
    }
    int fromSideIndex = -1;
    LinePtr currentCutLine;
    if (cutOffAtStart) {
      currentCutLine = startCutline;
      fromSideIndex = currentShape->borderLineIndex(*currentCutLine);
    }
    if (fromSideIndex < 0 && cutOffAtEnd) {
      currentCutLine = endCutline;
      fromSideIndex = currentShape->borderLineIndex(*currentCutLine);
    }
    if (fromSideIndex >= 0) {
      FloatPoint borderIntersection =
          currentCutLine->intersectionApprox(*currentShape->borderLine(fromSideIndex));
      currentFromSide = ShapeEntrySide(fromSideIndex, borderIntersection);
    }
  }
  if (!currentFromSide && !inShoveCheck) {
    currentFromSide = ShapeEntrySide(*trace.polyline(), index, *currentShape);
  }
  shape = currentShape;
  fromSide = currentFromSide;
}

}  // namespace freerouting::board::model::structure
