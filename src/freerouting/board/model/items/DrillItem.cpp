// Port of app.freerouting.board.model.items.DrillItem

#include "freerouting/FastCast.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cfloat>
#include <climits>
#include <cmath>
#include <numbers>
#include <set>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using logger = freerouting::logger::FRLogger;

DrillItem::DrillItem(const PointPtr& center, std::vector<int> netNumbers, int clearanceClassIndex,
                     int id, int groupId, FixedState fixedState, facade::BasicBoard* board)
    : Item(std::move(netNumbers), clearanceClassIndex, id, groupId, fixedState, board),
      center_(center ? PointPtr(center->toIntegerExact()) : nullptr) {}

void DrillItem::translateBy(const Vector& vector) {
  if (center_) center_ = center_->translateBy(vector)->toIntegerExact();
  clearDerivedData();
}

void DrillItem::turn90Degree(int factor, const IntPoint& pole) {
  if (center_) center_ = center_->turn90Degree(factor, pole);
  clearDerivedData();
}

void DrillItem::rotateApprox(double angleInDegree, const FloatPoint& pole) {
  if (center_) {
    FloatPoint newCenter = center_->toFloat().rotate(angleInDegree * std::numbers::pi / 180.0, pole);
    center_ = newCenter.round();
  }
  clearDerivedData();
}

void DrillItem::changePlacementSide(const IntPoint& pole) {
  if (center_) center_ = center_->mirrorVertical(pole);
  clearDerivedData();
}

void DrillItem::moveBy(const Vector& vector) {
  PointPtr oldCenter = getCenter();
  struct TraceInfo {
    int layer;
    int halfWidth;
    int clearanceClassIndex;
  };
  // Java TreeSet<TraceInfo> ordered by descending layer (one entry per layer).
  auto byLayer = [](const TraceInfo& a, const TraceInfo& b) { return b.layer < a.layer; };
  std::set<TraceInfo, decltype(byLayer)> contactTraceInfo(byLayer);
  for (Item* currentContact : getNormalContacts()) {
    if (auto* currentTrace = dynamic_cast<Trace*>(currentContact)) {
      contactTraceInfo.insert(TraceInfo{currentTrace->getLayer(), currentTrace->getHalfWidth(),
                                        currentTrace->clearanceClassIndex()});
    }
  }
  Item::moveBy(vector);
  std::vector<PointPtr> connectPoints{oldCenter};
  PointPtr newCenter = getCenter();
  IntPointPtr addCorner;
  auto oldInt = as<IntPoint>(oldCenter);
  auto newInt = as<IntPoint>(newCenter);
  if (oldInt && newInt) {
    auto restriction = board->rules->getTraceAngleRestriction();
    if (restriction == structure::AngleRestriction::NINETY_DEGREE) {
      addCorner = oldInt->ninetyDegreeCorner(*newInt, true);
    } else if (restriction == structure::AngleRestriction::FORTYFIVE_DEGREE) {
      addCorner = oldInt->fortyfiveDegreeCorner(*newInt, true);
    }
  }
  if (addCorner) connectPoints.push_back(addCorner);
  connectPoints.push_back(newCenter);
  for (const TraceInfo& info : contactTraceInfo) {
    board->insertTrace(connectPoints, info.layer, info.halfWidth, netNumbers,
                       info.clearanceClassIndex, FixedState::UNFIXED);
  }
}

int DrillItem::shapeLayer(int index) const {
  index = std::max(index, 0);
  int fromLayer = firstLayer();
  int toLayer = lastLayer();
  index = std::min(index, toLayer - fromLayer);
  return fromLayer + index;
}

bool DrillItem::isOnLayer(int layer) const { return layer >= firstLayer() && layer <= lastLayer(); }

int DrillItem::firstLayer() const {
  if (precalculatedFirstLayer_ < 0) {
    core::library::Padstack* padstack = getPadstack();
    if (isPlacedOnFront() || padstack->placedAbsolute) {
      precalculatedFirstLayer_ = padstack->fromLayer();
    } else {
      precalculatedFirstLayer_ = padstack->boardLayerCount() - padstack->toLayer() - 1;
    }
  }
  return precalculatedFirstLayer_;
}

int DrillItem::lastLayer() const {
  if (precalculatedLastLayer_ < 0) {
    core::library::Padstack* padstack = getPadstack();
    if (isPlacedOnFront() || padstack->placedAbsolute) {
      precalculatedLastLayer_ = padstack->toLayer();
    } else {
      precalculatedLastLayer_ = padstack->boardLayerCount() - padstack->fromLayer() - 1;
    }
  }
  return precalculatedLastLayer_;
}

IntBoxPtr DrillItem::boundingBox() const {
  auto* self = const_cast<DrillItem*>(this);
  IntBoxPtr result = IntBox::EMPTY();
  for (int i = 0; i < tileShapeCount(); i++) {
    ShapePtr currentShape = self->getShape(i);
    if (currentShape) result = result->unionWith(*currentShape->boundingBox());
  }
  return result;
}

int DrillItem::tileShapeCount() const {
  core::library::Padstack* padstack = getPadstack();
  return std::max(0, padstack->toLayer() - padstack->fromLayer() + 1);
}

Item::TileShapes DrillItem::calculateTreeShapes(searchtree::ShapeSearchTree& searchTree) {
  return searchTree.calculateTreeShapes(*this);
}

double DrillItem::smallestRadius() {
  double result = DBL_MAX;
  FloatPoint c = getCenter()->toFloat();
  for (int i = 0; i < tileShapeCount(); i++) {
    ShapePtr currentShape = getShape(i);
    if (currentShape) result = std::min(result, currentShape->borderDistance(c));
  }
  return result;
}

PointPtr DrillItem::getCenter() { return center_; }

void DrillItem::setCenter(const PointPtr& center) {
  center_ = center ? PointPtr(center->toIntegerExact()) : nullptr;
}

TileShapePtr DrillItem::getTreeShapeOnLayer(const searchtree::ShapeSearchTree& tree, int layer) {
  int fromLayer = firstLayer();
  int toLayer = lastLayer();
  if (layer < fromLayer || layer > toLayer) {
    logger::warn("DrillItem.get_tree_shape_on_layer: layer out of range");
    return nullptr;
  }
  return getTreeShape(tree, layer - fromLayer);
}

TileShapePtr DrillItem::getTileShapeOnLayer(int layer) {
  int fromLayer = firstLayer();
  int toLayer = lastLayer();
  if (layer < fromLayer || layer > toLayer) {
    logger::warn("DrillItem.get_tile_shape_on_layer: layer out of range");
    return nullptr;
  }
  return getTileShape(layer - fromLayer);
}

ShapePtr DrillItem::getShapeOnLayer(int layer) {
  int fromLayer = firstLayer();
  int toLayer = lastLayer();
  if (layer < fromLayer || layer > toLayer) {
    logger::warn("DrillItem.get_shape_on_layer: layer out of range");
    return nullptr;
  }
  return getShape(layer - fromLayer);
}

bool DrillItem::containsCopper(const PointPtr& point, int layer) {
  if (!point || !isOnLayer(layer)) return false;
  ShapePtr shape = getShape(layer - firstLayer());
  return shape && shape->contains(*point);
}

ItemSet DrillItem::getNormalContacts() {
  PointPtr drillCenter = getCenter();
  IntBoxPtr searchShape = TileShape::getInstance(*drillCenter);
  searchtree::ObjectSet overlaps = board->overlappingObjects(*searchShape, -1);
  ItemSet result;
  if (dynamic_cast<Pin*>(this) != nullptr) {
    for (int layer = firstLayer(); layer <= lastLayer(); layer++) {
      TileShapePtr layerShape =
          getTreeShapeOnLayer(board->searchTreeManager->getDefaultTree(), layer);
      if (!layerShape) continue;
      for (searchtree::SearchTreeObject* currentObject :
           board->overlappingObjects(*layerShape, layer)) {
        auto* area = dynamic_cast<ConductionArea*>(currentObject);
        if (area != nullptr && area->overlapsCopperOf(*this)) result.insert(area);
      }
    }
  }
  for (searchtree::SearchTreeObject* currentObject : overlaps) {
    auto* currentItem = fastCast<Item>(currentObject);
    if (currentItem == nullptr || currentItem == this || !currentItem->sharesNet(*this) ||
        !currentItem->sharesLayer(*this)) {
      continue;
    }
    if (auto* currentTrace = dynamic_cast<Trace*>(currentItem)) {
      if (drillCenter && (pointEquals(drillCenter, currentTrace->firstCorner()) ||
                          pointEquals(drillCenter, currentTrace->lastCorner()) ||
                          currentTrace->contains(*drillCenter))) {
        result.insert(currentItem);
      }
    } else if (auto* currentDrillItem = dynamic_cast<DrillItem*>(currentItem)) {
      if (pointEquals(drillCenter, currentDrillItem->getCenter())) result.insert(currentItem);
    } else if (auto* currentArea = dynamic_cast<ConductionArea*>(currentItem)) {
      if (currentArea->getArea()->contains(*drillCenter)) result.insert(currentItem);
    }
  }
  return result;
}

PointPtr DrillItem::normalContactPoint(Item& other) { return other.normalContactPointWith(*this); }

PointPtr DrillItem::normalContactPointWith(DrillItem& other) {
  if (sharesLayer(other) && pointEquals(getCenter(), other.getCenter())) return getCenter();
  return nullptr;
}

PointPtr DrillItem::normalContactPointWith(Trace& trace) {
  if (!sharesLayer(trace)) return nullptr;
  PointPtr drillCenter = getCenter();
  if (drillCenter && trace.contains(*drillCenter)) return drillCenter;
  return nullptr;
}

std::vector<PointPtr> DrillItem::getRatsnestCorners() { return {getCenter()}; }

TileShapePtr DrillItem::getTraceConnectionShape(const searchtree::ShapeSearchTree& tree,
                                                int index) {
  (void)tree;
  (void)index;
  return TileShape::getInstance(*getCenter());
}

double DrillItem::minWidth() {
  if (precalculatedMinWidth_ < 0) {
    double minWidth = INT_MAX;
    for (int currentLayer = firstLayer(); currentLayer <= lastLayer(); currentLayer++) {
      if (board != nullptr &&
          !board->layerStructure->layers[static_cast<size_t>(currentLayer)].isSignal) {
        continue;
      }
      ShapePtr currentShape = getShapeOnLayer(currentLayer);
      if (currentShape) {
        IntBoxPtr box = currentShape->boundingBox();
        minWidth = std::min(minWidth, static_cast<double>(box->width()));
        minWidth = std::min(minWidth, static_cast<double>(box->height()));
      }
    }
    precalculatedMinWidth_ = minWidth;
  }
  return precalculatedMinWidth_;
}

void DrillItem::clearDerivedData() {
  Item::clearDerivedData();
  precalculatedFirstLayer_ = -1;
  precalculatedLastLayer_ = -1;
  exactCopperCache.clear();
}

}  // namespace freerouting::board::model::items
