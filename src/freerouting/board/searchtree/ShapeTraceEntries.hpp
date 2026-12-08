#pragma once
// Port of app.freerouting.board.searchtree.ShapeTraceEntries
//
// The Java linked list of EntryPoint objects is kept as a linked list whose nodes live in a
// std::deque owned by this object (stable addresses, freed together).

#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <array>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Pin;
class Via;
}  // namespace freerouting::board::model::items
namespace freerouting::board::model::trace {
class PolylineTrace;
}

namespace freerouting::board::searchtree {

/// Stores the entrance and exit points of traces into a tile shape, used for shoving traces
/// out of the shape.
class ShapeTraceEntries {
 public:
  using Item = model::items::Item;
  using PolylineTrace = model::trace::PolylineTrace;

  ShapeTraceEntries(geometry::planar::TileShapePtr shape, int layer, std::vector<int> ownNetNos,
                    int clearanceClassIndex, const model::structure::ShapeEntrySide* fromSide,
                    facade::RoutingBoard& board);

  /// Vias found in the shape that have to be shoved (Java LinkedList).
  std::vector<model::items::Via*> shoveViaList;

  /// Cuts out the part of trace inside shape (enlarged by the clearance to clearanceClassIndex).
  static void cutoutTrace(PolylineTrace& trace, const geometry::planar::ConvexShape& shape,
                          int clearanceClassIndex);

  /// Stores the entries of the items; false if an item cannot be shoved (see getFoundObstacle).
  bool storeItems(const model::items::ItemSet& itemList, bool isPadCheck,
                  bool copperSharingAllowed);
  bool storeItems(const model::items::ItemSet& itemList, bool isPadCheck,
                  bool copperSharingAllowed, bool holeOnly);

  /// The next trace piece to route around the shape (not inserted into the board); nullptr if
  /// there is none.
  std::shared_ptr<PolylineTrace> nextSubstituteTracePiece();

  int stackDepth() const { return maxStackLevel_; }
  int substituteTraceCount() const { return tracePieceCount_; }
  bool traceTailsInShape() const { return shapeContainsTraceTails_; }
  void cutoutTraces(const model::items::ItemSet& itemList);
  Item* getFoundObstacle() const { return foundObstacle_; }

 private:
  static constexpr double c_offset_add = 1;

  struct EntryPoint {
    PolylineTrace* trace;
    int traceLineNo;
    geometry::planar::FloatPoint entryApprox;
    int edgeIndex;
    int stackLevel = -1;
    EntryPoint* next = nullptr;
  };

  static void fastCutoutTrace(PolylineTrace& trace, const geometry::planar::PolylinePtr& startPiece,
                              const geometry::planar::PolylinePtr& endPiece);
  static bool netNosEqual(const std::vector<int>& netNos1, const std::vector<int>& netNos2);
  bool overlapsCopper(model::items::Pin& pin);
  bool storeTrace(PolylineTrace& trace);
  void searchFromSide();
  void resort();
  bool calculateStackLevels();
  /// Java returns null or a 2-element array.
  std::optional<std::array<EntryPoint*, 2>> popPiece();
  void insertEntryPoint(PolylineTrace& trace, int traceLineNo, int edgeIndex,
                        const geometry::planar::FloatPoint& entryApprox);
  void rotateEntryListAroundAnchor(EntryPoint* newAnchor, int edgeCount);
  /// The shape enlarged by the half width of trace and the clearance to it.
  geometry::planar::TileShapePtr offsetShapeFor(PolylineTrace& trace, int traceLayer) const;

  geometry::planar::TileShapePtr shape_;
  int layer_;
  std::vector<int> ownNetNos_;
  int clearanceClassIndex_;
  facade::RoutingBoard& board_;
  /// Java nullable ShapeEntrySide.
  std::optional<model::structure::ShapeEntrySide> fromSide_;
  std::deque<EntryPoint> entryStore_;
  EntryPoint* listAnchor_ = nullptr;
  int tracePieceCount_ = 0;
  int maxStackLevel_ = 0;
  bool shapeContainsTraceTails_ = false;
  Item* foundObstacle_ = nullptr;
};

}  // namespace freerouting::board::searchtree
