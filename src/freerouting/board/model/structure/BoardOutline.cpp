// Port of app.freerouting.board.model.structure.BoardOutline
//
// printInfo (GUI) and Java serialization are not ported. The package-private getKeepoutLines
// (always an empty array) is not needed. Java mutates its transient caches from methods that are
// const here (tileShapeCount, isTraceObstacle, ...): they go through const_cast like elsewhere
// in the port (see PORTING.md).

#include "freerouting/board/model/structure/BoardOutline.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/FloatLine.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/PolylineArea.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace freerouting::board::model::structure {

using namespace geometry::planar;
using items::Item;
using items::Pin;
using logger = freerouting::logger::FRLogger;

namespace {

constexpr double POSITIVE_INFINITY = std::numeric_limits<double>::infinity();

std::vector<int> positiveNets(const std::vector<int>& netNumbers) {
  std::vector<int> result;
  for (int n : netNumbers) {
    if (n > 0) result.push_back(n);
  }
  return result;
}

}  // namespace

BoardOutline::BoardOutline(std::vector<PolylineShapePtr> shapes, int clearanceClassIndex, int id,
                           facade::BasicBoard* board)
    : Item({}, clearanceClassIndex, id, 0, FixedState::SYSTEM_FIXED, board),
      shapes_(std::move(shapes)) {}

int BoardOutline::tileShapeCount() const {
  auto* self = const_cast<BoardOutline*>(this);
  int layerCount = board->layerStructure->count();
  if (keepoutOutsideOutline_) {
    const auto& tileShapes = self->getKeepoutTiles();
    return tileShapes ? static_cast<int>(tileShapes->size()) * layerCount : 0;
  }
  return self->lineSliceCount() * layerCount;
}

int BoardOutline::shapeLayer(int index) const {
  int layerCount = board->layerStructure->count();
  int shapeCount = tileShapeCount();
  int result = shapeCount > 0 ? index * layerCount / shapeCount : 0;
  if (result < 0 || result >= layerCount) logger::warn("BoardOutline.shapeLayer: index out of range");
  return result;
}

const std::set<int>& BoardOutline::getEdgePinNets() const {
  int currentItemCount = -1;
  if (board != nullptr) {
    long long version = board->itemList.getVersion();
    if (version != countedVersion_ || countedList_ != &board->itemList) {
      countedPins_ = static_cast<int>(board->getPins().size());
      countedVersion_ = version;
      countedList_ = &board->itemList;
    }
    currentItemCount = countedPins_;
  }
  if (!edgePinNets_ || cachedItemCount_ != currentItemCount) {
    cachedItemCount_ = currentItemCount;
    std::set<int> set;
    if (board != nullptr) {
      for (Pin* pin : board->getPins()) {
        if (isEdgePin(*pin)) set.insert(pin->netNumbers.begin(), pin->netNumbers.end());
      }
    }
    edgePinNets_ = std::move(set);
  }
  return *edgePinNets_;
}

double BoardOutline::minimumPinGap() {
  double result = POSITIVE_INFINITY;
  if (board == nullptr) return result;
  for (Pin* pin : board->getPins()) {
    for (int layer = pin->firstLayer(); layer <= pin->lastLayer(); layer++) {
      ShapePtr shape = pin->getShape(layer - pin->firstLayer());
      if (!shape) continue;
      result = std::min(result, cornerGap(*shape));
      if (result <= 0) return 0;
    }
  }
  return result;
}

double BoardOutline::shapeGap(const Shape& padShape) const {
  if (padShape.isEmpty() || !padShape.isBounded()) return POSITIVE_INFINITY;
  if (auto* circle = dynamic_cast<const Circle*>(&padShape)) {
    return std::max(0.0, distanceToOutline(circle->center->toFloat()) - circle->radius);
  }
  return cornerGap(padShape);
}

double BoardOutline::cornerGap(const Shape& padShape) const {
  double result = POSITIVE_INFINITY;
  if (padShape.isEmpty() || !padShape.isBounded()) return result;
  if (auto* polylineShape = dynamic_cast<const PolylineShape*>(&padShape)) {
    for (int c = 0; c < polylineShape->borderLineCount(); c++) {
      result = std::min(result, distanceToOutline(polylineShape->cornerApprox(c)));
    }
  } else {
    IntBoxPtr box = padShape.boundingBox();
    for (int c = 0; c < 4; c++) result = std::min(result, distanceToOutline(box->corner(c)->toFloat()));
  }
  return result;
}

double BoardOutline::distanceToOutline(const FloatPoint& point) const {
  if (!contains(point)) return 0;
  double result = POSITIVE_INFINITY;
  for (const PolylineShapePtr& outlineShape : shapes_) {
    int cornerCount = outlineShape->borderLineCount();
    for (int i = 0; i < cornerCount; i++) {
      FloatPoint from = outlineShape->corner(i)->toFloat();
      FloatPoint to = outlineShape->corner((i + 1) % cornerCount)->toFloat();
      result = std::min(result, FloatLine(from, to).segmentDistance(point));
    }
  }
  return result;
}

void BoardOutline::invalidateEdgePinNets() {
  edgePinNets_.reset();
  cachedItemCount_ = -1;
  countedVersion_ = -1;
  countedList_ = nullptr;
}

bool BoardOutline::isTraceObstacle(int netNumber) const {
  if ((edgePinNetsCrossOutline || keepoutOutsideOutline_) && netNumber > 0 &&
      getEdgePinNets().count(netNumber) > 0) {
    return false;
  }
  return true;
}

bool BoardOutline::isTraceObstacle(int netNumber, int shapeIndex) const {
  if (!isTraceObstacle(netNumber)) return false;
  return !exemptsPiece(shapeIndex, netNumber);
}

bool BoardOutline::exemptsPiece(int shapeIndex, int netNumber) const {
  if (netNumber <= 0 || keepoutOutsideOutline_ || board == nullptr) return false;
  int perLayer = lineSliceCountConst();
  if (perLayer <= 0 || shapeIndex < 0 || !pieceWindows_) return false;
  int layer = shapeIndex / perLayer;
  const std::optional<std::vector<int>>& windows =
      (*pieceWindows_)[static_cast<size_t>(shapeIndex % perLayer)];
  if (!windows) return false;
  for (int w : *windows) {
    const EdgeWindow& window = (*edgeWindows_)[static_cast<size_t>(w)];
    if (window.layer != layer) continue;
    for (int net : window.nets) {
      if (net == netNumber) return true;
    }
  }
  return false;
}

bool BoardOutline::exemptsTrace(int shapeIndex, const std::vector<int>& netNumbers) const {
  if (netNumbers.empty()) return false;
  for (int net : netNumbers) {
    if (isTraceObstacle(net, shapeIndex)) return false;
  }
  return true;
}

bool BoardOutline::blocksNets(const std::vector<int>& netNumbers) const {
  if (netNumbers.empty()) return true;
  for (int netNo : netNumbers) {
    if (isTraceObstacle(netNo)) return true;
  }
  return false;
}

bool BoardOutline::blocksTraceAt(const TileShape& traceShape, int layer,
                                 const std::vector<int>& netNumbers, int clearanceClassIndex) {
  if (!blocksNets(netNumbers)) return false;
  if (board == nullptr || lineSliceCount() <= 0 || !pieceWindows_) return true;
  std::vector<datastructures::ShapeTree::TreeEntry> entries;
  board->searchTreeManager->getDefaultTree().overlappingTreeEntriesWithClearance(
      &traceShape, layer, {}, clearanceClassIndex, entries);
  bool reached = false;
  for (const datastructures::ShapeTree::TreeEntry& entry : entries) {
    if (entry.object != static_cast<datastructures::ShapeTree::Storable*>(this)) continue;
    reached = true;
    if (!exemptsTrace(entry.shapeIndexInObject, netNumbers)) return true;
  }
  return !reached;
}

bool BoardOutline::isObstacle(const Item& other) const {
  if (dynamic_cast<const BoardOutline*>(&other) != nullptr ||
      dynamic_cast<const items::ObstacleArea*>(&other) != nullptr) {
    return false;
  }
  if (auto* otherTrace = dynamic_cast<const items::Trace*>(&other)) {
    if (!blocksNets(otherTrace->netNumbers)) return false;
  }
  return true;
}

IntBoxPtr BoardOutline::boundingBox() const {
  IntBoxPtr result = IntBox::EMPTY();
  for (const PolylineShapePtr& currentShape : shapes_) {
    result = result->unionWith(*currentShape->boundingBox());
  }
  return result;
}

int BoardOutline::lastLayer() const { return board->layerStructure->count() - 1; }

void BoardOutline::clearTransformCaches() {
  keepoutTiles_.reset();
  lineSlices_.reset();
  clearLineCuts();
  sliceTolerance_ = 0;
  invalidateEdgePinNets();
  clearGeometryMemos();
}

void BoardOutline::translateBy(const Vector& vector) {
  for (PolylineShapePtr& shape : shapes_) shape = shape->translateBy(vector);
  if (keepoutArea_) keepoutArea_ = keepoutArea_->translateBy(vector);
  clearTransformCaches();
}

void BoardOutline::turn90Degree(int factor, const IntPoint& pole) {
  for (PolylineShapePtr& shape : shapes_) shape = shape->turn90Degree(factor, pole);
  if (keepoutArea_) keepoutArea_ = keepoutArea_->turn90Degree(factor, pole);
  clearTransformCaches();
}

void BoardOutline::rotateApprox(double angleInDegree, const FloatPoint& pole) {
  double angle = angleInDegree * std::numbers::pi / 180.0;
  for (PolylineShapePtr& shape : shapes_) shape = shape->rotateApprox(angle, pole);
  if (keepoutArea_) keepoutArea_ = keepoutArea_->rotateApprox(angle, pole);
  clearTransformCaches();
}

void BoardOutline::changePlacementSide(const IntPoint& pole) {
  for (PolylineShapePtr& shape : shapes_) shape = shape->mirrorVertical(pole);
  if (keepoutArea_) keepoutArea_ = keepoutArea_->mirrorVertical(pole);
  clearTransformCaches();
}

PolylineShapePtr BoardOutline::getShape(int index) const {
  if (index < 0 || index >= static_cast<int>(shapes_.size())) {
    logger::warn("BoardOutline.get_shape: index out of range");
    return nullptr;
  }
  return shapes_[static_cast<size_t>(index)];
}

bool BoardOutline::isSelectedByFilter(const actions::ItemSelectionFilter& filter) const {
  if (!isSelectedByFixedFilter(filter)) return false;
  return filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::BOARD_OUTLINE);
}

AreaPtr BoardOutline::getKeepoutArea() {
  if (!keepoutArea_) keepoutArea_ = std::make_shared<PolylineArea>(board->boundingBox, shapes_);
  return keepoutArea_;
}

const std::optional<std::vector<TileShapePtr>>& BoardOutline::getKeepoutTiles() {
  if (!keepoutTiles_) {
    std::vector<TileShapePtr> convexShapes = getKeepoutArea()->splitToConvex();
    keepoutTiles_ = TileShape::splitToTightOctagons(convexShapes, sliceTolerance());
  }
  return keepoutTiles_;
}

items::ItemPtr BoardOutline::copy(int id) const {
  return std::make_shared<BoardOutline>(shapes_, clearanceClassIndex(), id, board);
}

void BoardOutline::generateKeepoutOutside(bool value) {
  if (value == keepoutOutsideOutline_) return;
  keepoutOutsideOutline_ = value;
  if (board == nullptr || !board->searchTreeManager) return;
  board->searchTreeManager->remove(*this);
  board->searchTreeManager->insert(*this);
}

int BoardOutline::lineCount() const {
  int result = 0;
  for (const PolylineShapePtr& currentShape : shapes_) result += currentShape->borderLineCount();
  return result;
}

TileShapePtr BoardOutline::lineShape(int lineIndex, int halfWidth) const {
  int index = lineIndex;
  for (const PolylineShapePtr& currentShape : shapes_) {
    int borderLineCount = currentShape->borderLineCount();
    if (index < borderLineCount) {
      std::vector<LinePtr> lines{currentShape->borderLine((index + borderLineCount - 1) % borderLineCount),
                                 currentShape->borderLine(index),
                                 currentShape->borderLine((index + 1) % borderLineCount)};
      return Polyline(lines).offsetShape(halfWidth, 0);
    }
    index -= borderLineCount;
  }
  throw std::out_of_range("outline line " + std::to_string(lineIndex));
}

int BoardOutline::lineSlices(int lineIndex) {
  if (!lineSlices_) {
    std::vector<int> slices(static_cast<size_t>(lineCount()));
    double tolerance = sliceTolerance();
    for (size_t i = 0; i < slices.size(); i++) {
      double excess = lineShape(static_cast<int>(i), HALF_WIDTH)->boundingOctagonExcess();
      slices[i] = static_cast<int>(
          std::min(static_cast<double>(MAX_LINE_SLICES), std::max(1.0, std::ceil(excess / tolerance))));
    }
    cutAtEdgeWindows(slices, computeEdgeWindows());
    lineSlices_ = std::move(slices);
  }
  return (*lineSlices_)[static_cast<size_t>(lineIndex)];
}

void BoardOutline::clearLineCuts() {
  edgeWindows_.reset();
  lineCuts_.clear();
  lineCutsAllocated_ = false;
  lineCutAlongX_.clear();
  pieceWindows_.reset();
  lineSliceTotal_ = -1;
}

void BoardOutline::cutAtEdgeWindows(std::vector<int>& slices, std::vector<EdgeWindow> windows) {
  edgeWindows_ = std::move(windows);
  const std::vector<EdgeWindow>& win = *edgeWindows_;
  lineCuts_.assign(slices.size(), std::nullopt);
  lineCutsAllocated_ = true;
  lineCutAlongX_.assign(slices.size(), false);
  if (win.empty()) {
    pieceWindows_.reset();
    return;
  }
  std::vector<std::optional<std::vector<int>>> pieces;
  for (size_t i = 0; i < slices.size(); i++) {
    TileShapePtr base = lineShape(static_cast<int>(i), HALF_WIDTH);
    IntBoxPtr box = base->boundingBox();
    bool alongX = box->width() >= box->height();
    int low = alongX ? box->ll->x : box->ll->y;
    int high = alongX ? box->ur->x : box->ur->y;
    std::set<int> cuts;
    for (const EdgeWindow& window : win) {
      if (!window.box->intersects(*box) ||
          base->intersectionWithSimplify(*window.box)->dimension() < 2) {
        continue;
      }
      cuts.insert(alongX ? window.box->ll->x : window.box->ll->y);
      cuts.insert(alongX ? window.box->ur->x : window.box->ur->y);
    }
    std::erase_if(cuts, [&](int c) { return c <= low || c >= high; });
    if (cuts.empty()) {
      for (int k = 0; k < slices[i]; k++) pieces.emplace_back(std::nullopt);
      continue;
    }
    long long extent = static_cast<long long>(high) - low;
    for (int k = 1; k < slices[i]; k++) cuts.insert(static_cast<int>(low + extent * k / slices[i]));
    std::vector<int> cutArray(cuts.begin(), cuts.end());
    lineCuts_[i] = cutArray;
    lineCutAlongX_[i] = alongX;
    slices[i] = static_cast<int>(cutArray.size()) + 1;
    for (size_t k = 0; k <= cutArray.size(); k++) {
      int from = k == 0 ? low : cutArray[k - 1];
      int to = k == cutArray.size() ? high : cutArray[k];
      IntBox slab = alongX ? IntBox(from, box->ll->y, to, box->ur->y)
                           : IntBox(box->ll->x, from, box->ur->x, to);
      TileShapePtr piece = base->intersectionWithSimplify(slab);
      std::vector<int> inside;
      if (piece && !piece->isEmpty() && piece->dimension() >= 2) {
        IntBoxPtr pieceBox = piece->boundingBox();
        for (size_t w = 0; w < win.size(); w++) {
          if (win[w].box->contains(*pieceBox)) inside.push_back(static_cast<int>(w));
        }
      }
      if (inside.empty()) {
        pieces.emplace_back(std::nullopt);
      } else {
        pieces.emplace_back(std::move(inside));
      }
    }
  }
  pieceWindows_ = std::move(pieces);
}

std::vector<TileShapePtr> BoardOutline::splitLine(int lineIndex, const TileShapePtr& lineShape,
                                                  int widening) {
  int count = lineSlices(lineIndex);
  const std::optional<std::vector<int>>* cuts =
      lineCutsAllocated_ ? &lineCuts_[static_cast<size_t>(lineIndex)] : nullptr;
  if (cuts == nullptr || !*cuts) return lineShape->splitIntoSlices(count);
  const std::vector<int>& cutArr = **cuts;
  bool alongX = lineCutAlongX_[static_cast<size_t>(lineIndex)];
  IntBoxPtr box = lineShape->boundingBox();
  int low = alongX ? box->ll->x : box->ll->y;
  int high = alongX ? box->ur->x : box->ur->y;
  std::vector<TileShapePtr> result(static_cast<size_t>(count));
  for (int k = 0; k < count; k++) {
    int from = k == 0 ? low : std::max(low, cutArr[static_cast<size_t>(k - 1)] - widening);
    int to = k == static_cast<int>(cutArr.size()) ? high
                                                  : std::min(high, cutArr[static_cast<size_t>(k)] + widening);
    IntBox slab = alongX ? IntBox(from, box->ll->y, to, box->ur->y)
                         : IntBox(box->ll->x, from, box->ur->x, to);
    TileShapePtr piece = to > from ? lineShape->intersectionWithSimplify(slab) : nullptr;
    result[static_cast<size_t>(k)] =
        !piece || piece->isEmpty() || piece->dimension() < 2 ? lineShape : piece;
  }
  return result;
}

std::vector<BoardOutline::EdgeWindow> BoardOutline::computeEdgeWindows() const {
  if (board == nullptr || keepoutOutsideOutline_ || !board->rules) return {};
  std::vector<EdgeWindow> result;
  for (Pin* pin : board->getPins()) {
    std::vector<int> nets = positiveNets(pin->netNumbers);
    if (nets.empty()) continue;
    bool edgePin = isEdgePin(*pin);
    for (int layer = pin->firstLayer(); layer <= pin->lastLayer(); layer++) {
      ShapePtr shape = pin->getShape(layer - pin->firstLayer());
      if (!shape || shape->isEmpty() || !shape->isBounded()) continue;
      double gap = edgePin ? -1.0 : cachedShapeGap(shape);
      int margin = 0;
      std::vector<int> windowNets;
      for (int net : nets) {
        int clearance = outlineClearanceForNet(net, layer);
        if (clearance < 0) continue;
        if (edgePin || gap < clearance) {
          windowNets.push_back(net);
          margin = std::max(margin, clearance + board->rules->getTraceHalfWidth(net, layer) + HALF_WIDTH);
        }
      }
      if (windowNets.empty()) continue;
      result.push_back(EdgeWindow{shape->boundingBox()->offset(margin), layer, std::move(windowNets)});
    }
  }
  return result;
}

bool BoardOutline::needsEdgeWindow(Pin& pin) {
  if (isEdgePin(pin)) return true;
  if (board == nullptr || keepoutOutsideOutline_ || !board->rules) return false;
  std::vector<int> nets = positiveNets(pin.netNumbers);
  if (nets.empty()) return false;
  for (int layer = pin.firstLayer(); layer <= pin.lastLayer(); layer++) {
    ShapePtr shape = pin.getShape(layer - pin.firstLayer());
    if (!shape || shape->isEmpty() || !shape->isBounded()) continue;
    double gap = shapeGap(*shape);
    for (int net : nets) {
      int clearance = outlineClearanceForNet(net, layer);
      if (clearance >= 0 && gap < clearance) return true;
    }
  }
  return false;
}

int BoardOutline::outlineClearanceForNet(int netNumber, int layer) const {
  if (board == nullptr || !board->rules) return -1;
  rules::Net* net = board->rules->nets.get(netNumber);
  if (net == nullptr || net->getNetClass() == nullptr) return -1;
  int traceClass = net->getNetClass()->getTraceClearanceClass();
  return board->rules->clearanceMatrix.getValue(clearanceClassIndex(), traceClass, layer, false);
}

bool BoardOutline::isEdgePin(Pin& pin) const {
  PointPtr center = pin.getCenter();
  std::vector<ShapePtr> shapes;
  for (int layer = pin.firstLayer(); layer <= pin.lastLayer(); layer++) {
    shapes.push_back(pin.getShape(layer - pin.firstLayer()));
  }
  auto it = edgePinMemo_.find(&pin);
  if (it != edgePinMemo_.end() && it->second.shapes == shapes && geometry::planar::equals(it->second.center, center)) {
    return it->second.edge;
  }
  bool edge = isEdgePinUncached(center, shapes);
  if (edgePinMemo_.size() > 20000) edgePinMemo_.clear();
  edgePinMemo_[&pin] = EdgePinMemo{center, std::move(shapes), edge};
  return edge;
}

bool BoardOutline::isEdgePinUncached(const PointPtr& center, const std::vector<ShapePtr>& shapes) const {
  if (center && !contains(center)) return true;
  for (const ShapePtr& shape : shapes) {
    auto tileShape = as<TileShape>(shape);
    if (!tileShape) continue;
    for (int c = 0; c < tileShape->borderLineCount(); c++) {
      if (!contains(tileShape->corner(c))) return true;
    }
  }
  return false;
}

double BoardOutline::cachedShapeGap(const ShapePtr& padShape) const {
  auto it = gapMemo_.find(padShape.get());
  if (it != gapMemo_.end()) return it->second.second;
  double gap = shapeGap(*padShape);
  if (gapMemo_.size() > 50000) gapMemo_.clear();
  gapMemo_.emplace(padShape.get(), std::make_pair(padShape, gap));
  return gap;
}

void BoardOutline::clearGeometryMemos() const {
  gapMemo_.clear();
  edgePinMemo_.clear();
}

bool BoardOutline::sameWindows(const std::optional<std::vector<EdgeWindow>>& a,
                               const std::vector<EdgeWindow>& b) {
  if (!a || a->size() != b.size()) return false;
  for (size_t i = 0; i < b.size(); i++) {
    const EdgeWindow& x = (*a)[i];
    const EdgeWindow& y = b[i];
    if (x.layer != y.layer || !x.box->ll->equals(*y.box->ll) || !x.box->ur->equals(*y.box->ur) ||
        x.nets != y.nets) {
      return false;
    }
  }
  return true;
}

int BoardOutline::sliceTolerance() {
  if (sliceTolerance_ == 0) sliceTolerance_ = currentSliceTolerance();
  return sliceTolerance_;
}

int BoardOutline::currentSliceTolerance() const {
  return std::max(HALF_WIDTH, board->rules->getMinNetClassTraceHalfWidth());
}

bool BoardOutline::treeShapesReusableForCopy() const {
  if (keepoutOutsideOutline_ || !lineSlices_ || sliceTolerance_ == 0 || board == nullptr || !board->rules) {
    return false;
  }
  return sliceTolerance_ == currentSliceTolerance() && sameWindows(edgeWindows_, computeEdgeWindows());
}

void BoardOutline::updateSlicesToTraceWidths() {
  if (!lineSlices_ || sliceTolerance_ == 0) return;
  if (sliceTolerance_ == currentSliceTolerance() && sameWindows(edgeWindows_, computeEdgeWindows())) {
    return;
  }
  bool inTrees = isOnTheBoard() && board->searchTreeManager;
  if (inTrees) {
    board->additionalUpdateAfterChange(*this);
    board->searchTreeManager->remove(*this);
  }
  keepoutTiles_.reset();
  lineSlices_.reset();
  clearLineCuts();
  sliceTolerance_ = 0;
  clearDerivedData();
  if (inTrees) {
    board->searchTreeManager->insert(*this);
    board->additionalUpdateAfterChange(*this);
  }
}

int BoardOutline::lineSliceCount() {
  if (!lineSlices_ || lineSliceTotal_ < 0) {
    int result = 0;
    for (int i = 0; i < lineCount(); i++) result += lineSlices(i);
    lineSliceTotal_ = result;
  }
  return lineSliceTotal_;
}

int BoardOutline::lineSliceCountConst() const {
  return const_cast<BoardOutline*>(this)->lineSliceCount();
}

Item::TileShapes BoardOutline::calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) {
  return searchTree.calculateTreeShapes(*this);
}

bool BoardOutline::contains(const PointPtr& point) const {
  if (!point) return false;
  for (const PolylineShapePtr& currentShape : shapes_) {
    if (currentShape->contains(*point)) return true;
  }
  return false;
}

bool BoardOutline::contains(const FloatPoint& point) const {
  for (const PolylineShapePtr& currentShape : shapes_) {
    if (currentShape->contains(point)) return true;
  }
  return false;
}

}  // namespace freerouting::board::model::structure
