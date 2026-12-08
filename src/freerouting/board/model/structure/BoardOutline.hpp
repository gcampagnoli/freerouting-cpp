#pragma once
// Port of app.freerouting.board.model.structure.BoardOutline

#include "freerouting/board/model/items/Item.hpp"

#include <optional>
#include <set>
#include <unordered_map>
#include <vector>

namespace freerouting::board::model::items {
class Pin;
}

namespace freerouting::board::model::structure {

/// The outline of the board: an obstacle for everything except edge-pin nets near their pins.
class BoardOutline : public items::Item {
 public:
  BoardOutline(std::vector<geometry::planar::PolylineShapePtr> shapes, int clearanceClassIndex,
               int id, facade::BasicBoard* board);

  std::string className() const override { return "boardoutline"; }
  int tileShapeCount() const override;
  int shapeLayer(int index) const override;
  double minimumPinGap();
  void invalidateEdgePinNets();
  /// True if traces of edge-pin nets may cross the outline.
  bool edgePinNetsCrossOutline = false;

  bool isTraceObstacle(int netNumber) const override;
  bool isTraceObstacle(int netNumber, int shapeIndex) const override;
  bool exemptsTrace(int shapeIndex, const std::vector<int>& netNumbers) const;
  bool blocksNets(const std::vector<int>& netNumbers) const;
  bool blocksTraceAt(const geometry::planar::TileShape& traceShape, int layer,
                     const std::vector<int>& netNumbers, int clearanceClassIndex);
  bool isObstacle(const items::Item& other) const override;
  geometry::planar::IntBoxPtr boundingBox() const override;
  int firstLayer() const override { return 0; }
  int lastLayer() const override;
  bool isOnLayer(int) const override { return true; }
  void translateBy(const geometry::planar::Vector& vector) override;
  void turn90Degree(int factor, const geometry::planar::IntPoint& pole) override;
  void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  int shapeCount() const { return static_cast<int>(shapes_.size()); }
  /// nullptr if index is out of range.
  geometry::planar::PolylineShapePtr getShape(int index) const;
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
  geometry::planar::AreaPtr getKeepoutArea();
  /// Convex pieces of the keepout outside the outline; nullopt if they cannot be computed.
  const std::optional<std::vector<geometry::planar::TileShapePtr>>& getKeepoutTiles();
  items::ItemPtr copy(int id) const override;
  bool keepoutOutsideOutlineGenerated() const { return keepoutOutsideOutline_; }
  void generateKeepoutOutside(bool value);
  int lineCount() const;
  geometry::planar::TileShapePtr lineShape(int lineIndex, int halfWidth) const;
  int lineSlices(int lineIndex);
  std::vector<geometry::planar::TileShapePtr> splitLine(
      int lineIndex, const geometry::planar::TileShapePtr& lineShape, int widening);
  bool needsEdgeWindow(items::Pin& pin);
  bool isEdgePin(items::Pin& pin) const;
  void updateSlicesToTraceWidths();
  /// Port only (board deep copy): true if a fresh copy of this outline on a copy of the board
  /// calculates the same tree shapes (slices up to date, no keepout outside the outline).
  bool treeShapesReusableForCopy() const;
  int lineSliceCount();
  int getHalfWidth() const { return HALF_WIDTH; }
  bool contains(const geometry::planar::PointPtr& point) const;
  bool contains(const geometry::planar::FloatPoint& point) const;

 protected:
  TileShapes calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) override;

 private:
  static constexpr int HALF_WIDTH = 100;
  static constexpr int MAX_LINE_SLICES = 256;

  struct EdgeWindow {
    geometry::planar::IntBoxPtr box;
    int layer;
    std::vector<int> nets;
  };

  const std::set<int>& getEdgePinNets() const;
  double shapeGap(const geometry::planar::Shape& padShape) const;
  double cornerGap(const geometry::planar::Shape& padShape) const;
  /// shapeGap memoized per shape object (port only: computeEdgeWindows runs after every undo).
  double cachedShapeGap(const geometry::planar::ShapePtr& padShape) const;
  bool isEdgePinUncached(const geometry::planar::PointPtr& center,
                         const std::vector<geometry::planar::ShapePtr>& shapes) const;
  void clearGeometryMemos() const;
  double distanceToOutline(const geometry::planar::FloatPoint& point) const;
  bool exemptsPiece(int shapeIndex, int netNumber) const;
  void clearLineCuts();
  void clearTransformCaches();
  void cutAtEdgeWindows(std::vector<int>& slices, std::vector<EdgeWindow> windows);
  std::vector<EdgeWindow> computeEdgeWindows() const;
  int outlineClearanceForNet(int netNumber, int layer) const;
  static bool sameWindows(const std::optional<std::vector<EdgeWindow>>& a,
                          const std::vector<EdgeWindow>& b);
  int sliceTolerance();
  int currentSliceTolerance() const;
  int lineSliceCountConst() const;

  std::vector<geometry::planar::PolylineShapePtr> shapes_;
  geometry::planar::AreaPtr keepoutArea_;
  bool keepoutOutsideOutline_ = false;
  std::optional<std::vector<geometry::planar::TileShapePtr>> keepoutTiles_;
  std::optional<std::vector<int>> lineSlices_;
  int sliceTolerance_ = 0;

  // Edge pin net cache (Java transient, filled lazily from const queries).
  mutable std::optional<std::set<int>> edgePinNets_;
  mutable int cachedItemCount_ = -1;
  mutable int countedPins_ = -1;
  mutable long long countedVersion_ = -1;
  mutable const void* countedList_ = nullptr;

  // Port only: memos of the pure geometric pin tests against the outline. The entries keep the
  // shapes alive, so a key is never reused by another shape; they are cleared when the outline
  // geometry changes (clearTransformCaches).
  struct EdgePinMemo {
    geometry::planar::PointPtr center;
    std::vector<geometry::planar::ShapePtr> shapes;
    bool edge;
  };
  mutable std::unordered_map<const geometry::planar::Shape*, std::pair<geometry::planar::ShapePtr, double>> gapMemo_;
  mutable std::unordered_map<const items::Pin*, EdgePinMemo> edgePinMemo_;

  std::optional<std::vector<EdgeWindow>> edgeWindows_;
  std::vector<std::optional<std::vector<int>>> lineCuts_;  // empty = Java null array
  bool lineCutsAllocated_ = false;
  std::vector<bool> lineCutAlongX_;
  /// Per piece: indices of the edge windows containing it (nullopt = Java null entry).
  std::optional<std::vector<std::optional<std::vector<int>>>> pieceWindows_;
  int lineSliceTotal_ = -1;
};

}  // namespace freerouting::board::model::structure
