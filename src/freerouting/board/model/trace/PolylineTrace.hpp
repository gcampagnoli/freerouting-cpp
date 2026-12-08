#pragma once
// Port of app.freerouting.board.model.trace.PolylineTrace (with the package-private helpers
// PolylineTraceGeometry, PolylineTraceNormalization and PolylineTraceSearchTreeAdapter).

#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/structure/AngleRestriction.hpp"

namespace freerouting::datastructures {
class Stoppable;
}

namespace freerouting::board::model::trace {

/// A trace consisting of straight line segments (a Polyline with a half width).
class PolylineTrace : public items::Trace {
 public:
  PolylineTrace(geometry::planar::PolylinePtr polyline, int layer, int halfWidth,
                std::vector<int> netNumbers, int clearanceClassIndex, int id, int groupId,
                FixedState fixedState, facade::BasicBoard* board);

  std::string className() const override { return "polylinetrace"; }
  items::ItemPtr copy(int id) const override;
  bool isOnLayer(int layer) const override { return getLayer() == layer; }
  geometry::planar::PointPtr firstCorner() const override;
  geometry::planar::PointPtr lastCorner() const override;
  int cornerCount() const;
  double getLength() const override;
  geometry::planar::IntBoxPtr boundingBox() const override;
  bool contains(const geometry::planar::Point& point) const override;
  bool centreLineContains(const geometry::planar::Point& point) const override;
  const geometry::planar::PolylinePtr& polyline() const { return lines_; }
  void setPolyline(geometry::planar::PolylinePtr newPolyline) { lines_ = std::move(newPolyline); }
  int tileShapeCount() const override;
  void translateBy(const geometry::planar::Vector& vector) override;
  void turn90Degree(int factor, const geometry::planar::IntPoint& pole) override;
  void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  bool combine() override;
  std::list<PolylineTrace*> split(const geometry::planar::IntOctagon* clipShape) override;
  std::vector<items::Trace*> split(const geometry::planar::Point& point) override;
  bool normalize(const geometry::planar::IntOctagon* clipShape);
  bool pullTight(optimize::TraceTightener& pullTightAlgo) override;
  bool pullTight(bool ownNetOnly, int pullTightAccuracy, datastructures::Stoppable* stoppableThread);
  bool smoothenEndCornersFork(bool ownNetOnly, int pullTightAccuracy,
                              datastructures::Stoppable* stoppableThread);
  geometry::planar::TileShapePtr getTraceConnectionShape(const searchtree::ShapeSearchTree& tree,
                                                         int index) override;
  /// Replaces the polyline of this trace (with undo, search tree update and normalization).
  void change(const geometry::planar::PolylinePtr& newPolyline);
  bool checkConnectionToPin(bool atStart) override;
  bool correctConnectionToPin(bool atStart, structure::AngleRestriction angleRestriction);
  bool swapConnectionToPin(bool atStart);

 protected:
  TileShapes calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) override;

 private:
  bool combineAtStart(bool ignoreAreas);
  bool combineAtEnd(bool ignoreAreas);
  /// Splits at line lineIndex with newEndLine; empty if not split (Java null). Elements may be
  /// nullptr like in Java.
  std::vector<PolylineTrace*> split(int lineIndex, const geometry::planar::LinePtr& newEndLine);
  bool splitInsideDrillPadProhibited(int lineIndex, const geometry::planar::Line& line);
  static bool normalize(PolylineTrace& trace, const geometry::planar::IntOctagon* clipShape,
                        int normalizationDepth);
  static void replaceGeometry(PolylineTrace& trace, const geometry::planar::PolylinePtr& newPolyline);
  static bool hasDefaultEntries(PolylineTrace& first, PolylineTrace& second);

  geometry::planar::PolylinePtr lines_;
};

}  // namespace freerouting::board::model::trace
