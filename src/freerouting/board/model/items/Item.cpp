// Port of app.freerouting.board.model.items.Item
//
// getAutorouteInfo is defined with the autoroute package (ItemAutorouteInfo).

#include "freerouting/FastCast.hpp"
#include "freerouting/board/model/items/Item.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ComponentOutline.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace freerouting::board::model::items {

using namespace geometry::planar;
using searchtree::ShapeSearchTree;
using structure::BoardOutline;
using logger = freerouting::logger::FRLogger;

Item::Item(std::vector<int> netNumbers, int clearanceClassIndex, int id, int componentId,
           FixedState fixedState, facade::BasicBoard* board)
    : board(board),
      netNumbers(std::move(netNumbers)),
      componentId(componentId),
      id_(id <= 0 ? board->communication->idGenerator->newId() : id),
      clearanceClassIndex_(clearanceClassIndex),
      fixedState_(fixedState) {}

Item::~Item() = default;

int Item::compareTo(const datastructures::ComparableObject& other) const {
  auto* item = fastCast<const Item>(&other);
  return item != nullptr ? item->id_ - id_ : 1;
}

BoardItemType Item::getBoardItemType() const {
  if (dynamic_cast<const Pin*>(this)) return BoardItemType::PIN;
  if (dynamic_cast<const Via*>(this)) return BoardItemType::VIA;
  if (dynamic_cast<const Trace*>(this)) return BoardItemType::TRACE;
  if (dynamic_cast<const ConductionArea*>(this)) return BoardItemType::CONDUCTION_AREA;
  if (dynamic_cast<const ViaObstacleArea*>(this)) return BoardItemType::VIA_OBSTACLE_AREA;
  if (dynamic_cast<const WireObstacleArea*>(this)) return BoardItemType::WIRE_OBSTACLE_AREA;
  if (dynamic_cast<const ComponentObstacleArea*>(this)) {
    return BoardItemType::COMPONENT_OBSTACLE_AREA;
  }
  if (dynamic_cast<const ObstacleArea*>(this)) return BoardItemType::OBSTACLE_AREA;
  if (dynamic_cast<const ComponentOutline*>(this)) return BoardItemType::COMPONENT_OUTLINE;
  if (dynamic_cast<const BoardOutline*>(this)) return BoardItemType::BOARD_OUTLINE;
  return BoardItemType::OTHER;
}

std::string Item::toString() const {
  std::string result = javaToLowerCase(className());
  if (componentId > 0) result += " of component #" + std::to_string(componentId);
  return result;
}

// ------------------------------------------------------------------------------------------
// nets
// ------------------------------------------------------------------------------------------

bool Item::containsNet(int netNumber) const {
  if (netNumber <= 0) return false;
  return std::find(netNumbers.begin(), netNumbers.end(), netNumber) != netNumbers.end();
}

bool Item::sharesNetNo(const std::vector<int>& otherNetNumbers) const {
  for (int a : netNumbers) {
    for (int b : otherNetNumbers) {
      if (a == b) return true;
    }
  }
  return false;
}

bool Item::removeFromNet(int netNumber) {
  int foundIndex = -1;
  for (size_t i = 0; i < netNumbers.size(); i++) {
    if (netNumbers[i] == netNumber) foundIndex = static_cast<int>(i);
  }
  if (foundIndex < 0) return false;
  netNumbers.erase(netNumbers.begin() + foundIndex);
  if (board != nullptr) board->noteNetAssignmentChanged();
  return true;
}

void Item::assignNetNo(int netNumber) {
  if (!rules::Nets::isNormalNetNumber(netNumber)) return;
  if (netNumber > board->rules->nets.maxNetNumber()) {
    logger::warn("Item.assign_net_no: netNumber to big");
    return;
  }
  board->itemList.saveForUndo(shared_from_this());
  if (netNumber <= 0) {
    netNumbers.clear();
  } else {
    if (netNumbers.empty()) {
      netNumbers.resize(1);
    } else if (netNumbers.size() > 1) {
      logger::warn("Item.assign_net_no: unexpected netCount > 1");
    }
    netNumbers[0] = netNumber;
  }
  if (board != nullptr) board->noteNetAssignmentChanged();
  if (dynamic_cast<Pin*>(this) != nullptr) board->invalidateEdgePinNetCache();
}

void Item::assignNetNumbers(const std::vector<int>& newNetNumbers) {
  for (int netNumber : newNetNumbers) {
    if (!rules::Nets::isNormalNetNumber(netNumber) ||
        netNumber > board->rules->nets.maxNetNumber()) {
      logger::warn("Item.assign_net_numbers: netNumber " + std::to_string(netNumber) +
                   " is not a board net");
      return;
    }
  }
  board->itemList.saveForUndo(shared_from_this());
  netNumbers = newNetNumbers;
  if (board != nullptr) board->noteNetAssignmentChanged();
  if (dynamic_cast<Pin*>(this) != nullptr) board->invalidateEdgePinNetCache();
}

bool Item::netsNormal() const {
  for (int netNumber : netNumbers) {
    if (!rules::Nets::isNormalNetNumber(netNumber)) return false;
  }
  return true;
}

bool Item::netsEqual(const std::vector<int>& otherNetNumbers) const {
  if (netNumbers.size() != otherNetNumbers.size()) return false;
  for (int currentNetNumber : otherNetNumbers) {
    if (!containsNet(currentNetNumber)) return false;
  }
  return true;
}

bool Item::hasIgnoredNets() const {
  for (int netNumber : netNumbers) {
    rules::Net* net = board->rules->nets.get(netNumber);
    if (net != nullptr && (net->isIgnoredByAutorouter() ||
                           (net->getNetClass() != nullptr &&
                            net->getNetClass()->isIgnoredByAutorouter))) {
      return true;
    }
  }
  return false;
}

std::vector<rules::Net*> Item::getAllNets() const {
  std::vector<rules::Net*> nets;
  for (int netNumber : netNumbers) {
    rules::Net* net = board->rules->nets.get(netNumber);
    if (net != nullptr) nets.push_back(net);
  }
  return nets;
}

std::string Item::getAllNetNames() const {
  std::vector<rules::Net*> nets = getAllNets();
  if (nets.empty()) return "no nets";
  std::string result;
  for (size_t i = 0; i < nets.size(); i++) {
    if (i > 0) result += ",";
    result += nets[i]->toString();
  }
  return result;
}

// ------------------------------------------------------------------------------------------
// shapes and search trees
// ------------------------------------------------------------------------------------------

TileShapePtr Item::getTileShape(int index) {
  if (board == nullptr) {
    logger::warn("Item.get_tile_shape: app.freerouting.board is null");
    return nullptr;
  }
  return getTreeShape(board->searchTreeManager->getDefaultTree(), index);
}

int Item::treeShapeCount(const datastructures::ShapeTree& tree) const {
  if (board == nullptr) return 0;
  return static_cast<int>(const_cast<Item*>(this)->getPrecalculatedTreeShapes(tree)->size());
}

TileShapePtr Item::getTreeShape(const datastructures::ShapeTree& tree, int index) const {
  return const_cast<Item*>(this)->getTreeShape(tree, index);
}

TileShapePtr Item::getTreeShape(const datastructures::ShapeTree& tree, int index) {
  if (board == nullptr) return nullptr;
  const TileShapes* shapes = getPrecalculatedTreeShapes(tree);
  if (shapes == nullptr || index < 0 || index >= static_cast<int>(shapes->size())) {
    clearDerivedData();
    shapes = getPrecalculatedTreeShapes(tree);
  }
  if (shapes == nullptr || index < 0 || index >= static_cast<int>(shapes->size())) {
    return nullptr;
  }
  return (*shapes)[static_cast<size_t>(index)];
}

const Item::TileShapes* Item::getPrecalculatedTreeShapes(const datastructures::ShapeTree& tree) {
  if (!searchTreesInfo_) searchTreesInfo_.emplace();
  const TileShapes* shapes = searchTreesInfo_->getPrecalculatedTreeShapes(tree);
  if (shapes == nullptr) {
    auto& searchTree =
        const_cast<ShapeSearchTree&>(static_cast<const ShapeSearchTree&>(tree));
    TileShapes calculated = calculateTreeShapes(searchTree);
    searchTreesInfo_->setPrecalculatedTreeShapes(std::move(calculated), tree);
    shapes = searchTreesInfo_->getPrecalculatedTreeShapes(tree);
  }
  return shapes;
}

void Item::setSearchTreeEntries(std::vector<LeafPtr> entries,
                                const datastructures::ShapeTree& tree) {
  if (board == nullptr) return;
  if (!searchTreesInfo_) searchTreesInfo_.emplace();
  searchTreesInfo_->setTreeEntries(std::move(entries), tree);
}

std::vector<Item::LeafPtr>* Item::getSearchTreeEntries(const datastructures::ShapeTree& tree) {
  if (!searchTreesInfo_) return nullptr;
  return searchTreesInfo_->getTreeEntries(tree);
}

void Item::setPrecalculatedTreeShapes(TileShapes shapes, const ShapeSearchTree& tree) {
  if (board == nullptr) return;
  if (!searchTreesInfo_) {
    logger::warn("Item.set_precalculated_tree_shapes searchTreesInfo not allocated");
    return;
  }
  searchTreesInfo_->setPrecalculatedTreeShapes(std::move(shapes), tree);
}

bool Item::sharesLayer(const Item& other) const {
  return std::max(firstLayer(), other.firstLayer()) <= std::min(lastLayer(), other.lastLayer());
}

int Item::firstCommonLayer(const Item& other) const {
  int maxFirstLayer = std::max(firstLayer(), other.firstLayer());
  int minLastLayer = std::min(lastLayer(), other.lastLayer());
  return maxFirstLayer > minLastLayer ? -1 : maxFirstLayer;
}

int Item::lastCommonLayer(const Item& other) const {
  int maxFirstLayer = std::max(firstLayer(), other.firstLayer());
  int minLastLayer = std::min(lastLayer(), other.lastLayer());
  return maxFirstLayer > minLastLayer ? -1 : minLastLayer;
}

std::shared_ptr<datastructures::UndoableObjects::Storable> Item::clone() const {
  ItemPtr dup = copy(getId());
  dup->onTheBoard_ = onTheBoard_;
  return dup;
}

void Item::moveBy(const Vector& vector) {
  board->itemList.saveForUndo(shared_from_this());
  board->searchTreeManager->remove(*this);
  translateBy(vector);
  board->searchTreeManager->insert(*this);
  if (dynamic_cast<Pin*>(this) != nullptr) board->invalidateEdgePinNetCache();
  if (board->communication && board->communication->observers) {
    board->communication->observers->notifyChanged(*this);
  }
}

std::optional<std::string> Item::componentName() const {
  if (componentId <= 0) return std::nullopt;
  return board->components.get(componentId)->name;
}

void Item::assignComponentId(int id) {
  componentId = id;
  clearDerivedData();
}

// ------------------------------------------------------------------------------------------
// clearance
// ------------------------------------------------------------------------------------------

int Item::clearanceViolationCount() { return static_cast<int>(clearanceViolations().size()); }

namespace {

bool outlineContainsTileShape(const BoardOutline& outline, const TileShape& tileShape) {
  int cornerCount = tileShape.borderLineCount();
  for (int ci = 0; ci < cornerCount; ci++) {
    if (!outline.contains(tileShape.corner(ci))) return false;
  }
  return true;
}

bool hasNetTieContact(Trace& trace, const PointPtr& point, int clusterId) {
  for (Item* contact : trace.getNormalContacts(point, true)) {
    auto* cp = dynamic_cast<Pin*>(contact);
    if (cp != nullptr && cp->getNetTieClusterId() == clusterId) return true;
  }
  return false;
}

}  // namespace

std::vector<drc::ClearanceViolation> Item::clearanceViolations() {
  std::vector<drc::ClearanceViolation> result;
  if (board == nullptr) return result;
  ShapeSearchTree& drcTree = board->searchTreeManager->getUncompensatedTree();
  auto* thisTrace = dynamic_cast<Trace*>(this);
  auto* thisPin = dynamic_cast<Pin*>(this);
  auto* thisOutline = dynamic_cast<BoardOutline*>(this);
  auto* thisDrill = dynamic_cast<DrillItem*>(this);
  for (int i = 0; i < treeShapeCount(drcTree); i++) {
    TileShapePtr currentTileShape = getTreeShape(drcTree, i);
    int layer = shapeLayer(i);
    bool exactCopper = board->rules->isExactCopper() && !drcTree.isClearanceCompensationUsed();
    searchtree::ExactCopperPtr exactThis = exactCopper ? drcTree.exactCopperOf(this, i) : nullptr;
    std::vector<ShapeSearchTree::TreeEntry> currentOverlappingItems =
        drcTree.overlappingTreeEntriesWithClearance(currentTileShape.get(), layer, {},
                                                    clearanceClassIndex_, this, exactThis);
    for (const auto& currentEntry : currentOverlappingItems) {
      auto* currentItem = fastCast<Item>(currentEntry.object);
      if (currentItem == nullptr || currentItem == this) continue;
      auto* otherTrace = dynamic_cast<Trace*>(currentItem);
      auto* otherPin = dynamic_cast<Pin*>(currentItem);
      auto* otherOutline = dynamic_cast<BoardOutline*>(currentItem);
      bool isObstacle = currentItem->isObstacle(*this);
      if (isObstacle && thisTrace != nullptr && otherOutline != nullptr &&
          otherOutline->exemptsTrace(currentEntry.shapeIndexInObject, thisTrace->netNumbers)) {
        isObstacle = false;
      }
      if (isObstacle && thisOutline != nullptr && otherTrace != nullptr &&
          thisOutline->exemptsTrace(i, otherTrace->netNumbers)) {
        isObstacle = false;
      }
      if (isObstacle && thisTrace != nullptr && otherTrace != nullptr) {
        PointPtr contactPoint = thisTrace->firstCorner();
        bool contactFound = false;
        ItemSet currentContacts = thisTrace->getNormalContacts(contactPoint, true);
        if (currentContacts.count(currentItem) > 0) contactFound = true;
        if (!contactFound) {
          contactPoint = thisTrace->lastCorner();
          currentContacts = thisTrace->getNormalContacts(contactPoint, true);
          if (currentContacts.count(currentItem) > 0) contactFound = true;
        }
        if (contactFound) {
          for (Item* currentContact : currentContacts) {
            auto* contactPin = dynamic_cast<Pin*>(currentContact);
            if (contactPin == nullptr) continue;
            if (currentContact->sharesNet(*this) && currentContact->sharesNet(*currentItem)) {
              isObstacle = false;
              break;
            }
            if (contactPin->getNetTieClusterId() > 0) {
              isObstacle = false;
              break;
            }
          }
        }
      }
      if (isObstacle && ((thisTrace != nullptr && otherPin != nullptr) ||
                         (thisPin != nullptr && otherTrace != nullptr))) {
        Trace* trace = thisTrace != nullptr ? thisTrace : otherTrace;
        Pin* pin = thisPin != nullptr ? thisPin : otherPin;
        int cluster = pin->getNetTieClusterId();
        if (cluster > 0) {
          if (hasNetTieContact(*trace, trace->firstCorner(), cluster) ||
              hasNetTieContact(*trace, trace->lastCorner(), cluster)) {
            isObstacle = false;
          }
        }
      }
      if (isObstacle) {
        if (thisOutline != nullptr && otherTrace != nullptr) {
          if (!thisOutline->blocksNets(otherTrace->netNumbers)) isObstacle = false;
        } else if (thisTrace != nullptr && otherOutline != nullptr) {
          if (!otherOutline->blocksNets(thisTrace->netNumbers)) isObstacle = false;
        } else if ((thisOutline != nullptr && otherPin != nullptr) ||
                   (thisPin != nullptr && otherOutline != nullptr)) {
          BoardOutline* outline = thisOutline != nullptr ? thisOutline : otherOutline;
          TileShapePtr pinTileShape =
              thisPin != nullptr ? currentTileShape
                                 : currentItem->getTreeShape(drcTree, currentEntry.shapeIndexInObject);
          if (pinTileShape && outlineContainsTileShape(*outline, *pinTileShape)) {
            isObstacle = false;
          }
        }
      }
      if (!isObstacle) continue;
      TileShapePtr shape1 = currentTileShape;
      TileShapePtr shape2 = currentItem->getTreeShape(drcTree, currentEntry.shapeIndexInObject);
      if (!shape1 || !shape2) {
        char buffer[512];
        std::snprintf(buffer, sizeof(buffer),
                      "Item.clearanceViolations: unexpected null shape (%s is null) between "
                      "item1=%s[id=%d, layer=%d] and item2=%s[id=%d, shapeIdx=%d]",
                      !shape1 ? "shape1" : "shape2", className().c_str(), getId(), layer,
                      currentItem->className().c_str(), currentItem->getId(),
                      currentEntry.shapeIndexInObject);
        logger::warn(buffer);
        continue;
      }
      bool sameNet = sharesNet(*currentItem);
      double minimumClearance =
          sameNet ? 0
                  : board->rules->clearanceMatrix.getValue(currentItem->clearanceClassIndex_,
                                                           clearanceClassIndex_, layer, false);
      int clComp1 = static_cast<int>(std::llround(0.5 * minimumClearance));
      int clComp2 = static_cast<int>(std::llround(minimumClearance - clComp1));
      TileShapePtr enlargedShape1 = clComp1 > 0 ? as<TileShape>(shape1->enlarge(clComp1)) : shape1;
      TileShapePtr enlargedShape2 = clComp2 > 0 ? as<TileShape>(shape2->enlarge(clComp2)) : shape2;
      TileShapePtr intersection = enlargedShape1->intersection(*enlargedShape2);
      if (intersection->dimension() != 2) continue;
      CirclePtr exact1;
      CirclePtr exact2;
      ShapeSearchTree& defaultTree = board->searchTreeManager->getDefaultTree();
      auto* otherDrill = dynamic_cast<DrillItem*>(currentItem);
      if (thisDrill != nullptr && otherDrill != nullptr) {
        CirclePtr circle1 = as<Circle>(thisDrill->getShapeOnLayer(layer));
        CirclePtr circle2 = as<Circle>(otherDrill->getShapeOnLayer(layer));
        if (circle1 && circle2 &&
            defaultTree.drillHoleClearanceDelta(*thisDrill, circle1.get(), layer) == 0 &&
            defaultTree.drillHoleClearanceDelta(*otherDrill, circle2.get(), layer) == 0) {
          exact1 = circle1;
          exact2 = circle2;
        }
      }
      bool exactCircles = exact1 && exact2;
      double circleGap = exactCircles ? exact1->center->toFloat().distance(exact2->center->toFloat()) -
                                            exact1->radius - exact2->radius
                                      : 0;
      searchtree::ExactCopperPtr exactOther =
          exactCopper ? drcTree.exactCopperOf(currentItem, currentEntry.shapeIndexInObject)
                      : nullptr;
      bool measuredCopper = false;
      double copperGap = 0;
      if (exactThis || exactOther) {
        searchtree::ExactCopperPtr copper1 =
            exactThis ? exactThis : searchtree::ExactCopper::of(shape1.get());
        searchtree::ExactCopperPtr copper2 =
            exactOther ? exactOther : searchtree::ExactCopper::of(shape2.get());
        if (copper1 && copper2) {
          measuredCopper = true;
          copperGap = searchtree::ExactCopper::distance(*copper1, *copper2);
        }
      }
      double actualClearance =
          measuredCopper ? copperGap
          : exactCircles ? std::max(0.0, circleGap)
                         : calculateClearanceBetweenTwoShapes(*shape1, *shape2, minimumClearance,
                                                              clComp1, clComp2);
      double shortfall = minimumClearance - actualClearance;
      double boardUnitToUmFactor =
          board->communication
              ? structure::scale(1.0, board->communication->unit, structure::Unit::UM) /
                    std::max(1, board->communication->resolution)
              : 1.0;
      double toleranceUm = board->rules ? board->rules->clearanceToleranceUm : 1.0;
      if (!std::isfinite(toleranceUm) || toleranceUm < 0) toleranceUm = 0.0;
      double shortfallUm = shortfall * boardUnitToUmFactor;
      bool violation =
          shortfallUm > toleranceUm ||
          (minimumClearance <= 0 &&
           (exactCircles ? -circleGap * boardUnitToUmFactor > toleranceUm
                         : overlapsBeyond(*shape1, *shape2, toleranceUm / boardUnitToUmFactor)));
      if (violation) {
        if (smallestClearance < 0 || actualClearance < smallestClearance) {
          smallestClearance = actualClearance;
        }
        result.emplace_back(this, currentItem, intersection, layer, minimumClearance,
                            actualClearance);
      }
    }
  }
  return result;
}

bool Item::overlapsBeyond(const TileShape& shape1, const TileShape& shape2, double depth) {
  TileShapePtr shrunk = depth > 0 ? as<TileShape>(shape1.offset(-depth))
                                  : as<TileShape>(shape1.selfShape());
  return !shrunk->isEmpty() && shrunk->intersection(shape2)->dimension() == 2;
}

double Item::calculateClearanceBetweenTwoShapes(const TileShape& rawShape1,
                                                const TileShape& rawShape2,
                                                double minimumClearance, int clComp1,
                                                int clComp2) const {
  if (rawShape1.intersection(rawShape2)->dimension() == 2) return 0.0;
  double low = 0.0;
  double high = minimumClearance;
  double sumComp = clComp1 + clComp2;
  double factor1 = sumComp > 0 ? clComp1 / sumComp : 0.5;
  double factor2 = sumComp > 0 ? clComp2 / sumComp : 0.5;
  for (int iter = 0; iter < 16; iter++) {
    double mid = (low + high) * 0.5;
    TileShapePtr s1 = as<TileShape>(rawShape1.enlarge(mid * factor1));
    TileShapePtr s2 = as<TileShape>(rawShape2.enlarge(mid * factor2));
    if (s1->intersection(*s2)->dimension() == 2) {
      high = mid;
    } else {
      low = mid;
    }
  }
  return low;
}

void Item::setClearanceClassIndex(int index) {
  if (index < 0 || index >= board->rules->clearanceMatrix.getClassCount()) {
    logger::warn("Item.set_clearance_class_no: index out of range");
    return;
  }
  clearanceClassIndex_ = index;
  if (board != nullptr) board->itemList.noteContentChange();
}

void Item::changeClearanceClassIndex(int index) {
  if (index < 0 || index >= board->rules->clearanceMatrix.getClassCount()) {
    logger::warn("Item.set_clearance_class_no: index out of range");
    return;
  }
  clearanceClassIndex_ = index;
  clearDerivedData();
  if (board != nullptr) board->noteChange(*this);
  if (board != nullptr && board->searchTreeManager->isClearanceCompensationUsed()) {
    board->searchTreeManager->remove(*this);
    board->searchTreeManager->insert(*this);
  }
}

// ------------------------------------------------------------------------------------------
// connectivity
// ------------------------------------------------------------------------------------------

ItemSet Item::getAllContacts() {
  ItemSet result;
  if (!isConnectableType()) return result;
  for (int i = 0; i < tileShapeCount(); i++) {
    TileShapePtr shape = getTileShape(i);
    if (!shape) continue;
    for (searchtree::SearchTreeObject* currentObject :
         board->overlappingObjects(*shape, shapeLayer(i))) {
      auto* currentItem = fastCast<Item>(currentObject);
      if (currentItem != nullptr && currentItem != this && currentItem->isConnectableType() &&
          currentItem->sharesNet(*this)) {
        result.insert(currentItem);
      }
    }
  }
  return result;
}

ItemSet Item::getAllContacts(int layer) {
  ItemSet result;
  if (!isConnectableType()) return result;
  for (int i = 0; i < tileShapeCount(); i++) {
    if (shapeLayer(i) != layer) continue;
    TileShapePtr shape = getTileShape(i);
    if (!shape) continue;
    for (searchtree::SearchTreeObject* currentObject : board->overlappingObjects(*shape, layer)) {
      auto* currentItem = fastCast<Item>(currentObject);
      if (currentItem != nullptr && currentItem != this && currentItem->isConnectableType() &&
          currentItem->sharesNet(*this)) {
        result.insert(currentItem);
      }
    }
  }
  return result;
}

ItemSet Item::getNormalContacts() { return {}; }

std::vector<Item*> Item::normalContactsForWalk() {
  if (board == nullptr) {
    ItemSet contacts = getNormalContacts();
    return {contacts.begin(), contacts.end()};
  }
  const ItemSet& contacts = board->cachedNormalContacts(*this);
  return {contacts.begin(), contacts.end()};
}

PointPtr Item::normalContactPoint(Item& other) {
  (void)other;
  return nullptr;
}

PointPtr Item::normalContactPointWith(Trace& other) {
  (void)other;
  return nullptr;
}

PointPtr Item::normalContactPointWith(DrillItem& other) {
  (void)other;
  return nullptr;
}

ItemSet Item::getConnectedSet(int netNumber, bool stopAtPlane) {
  ItemSet result;
  if (netNumber > 0 && !containsNet(netNumber)) return result;
  result.insert(this);
  getConnectedSetRecu(result, netNumber, stopAtPlane);
  ConductionArea::addLaterReachedIslands(result, netNumber, stopAtPlane);
  return result;
}

void Item::getConnectedSetRecu(ItemSet& result, int netNumber, bool stopAtPlane) {
  for (Item* currentContact : normalContactsForWalk()) {
    auto* area = dynamic_cast<ConductionArea*>(currentContact);
    if (stopAtPlane && area != nullptr && currentContact->getComponentId() <= 0) continue;
    if (netNumber > 0 && !currentContact->containsNet(netNumber)) continue;
    if (result.insert(currentContact).second || (area != nullptr && area->isFractured())) {
      currentContact->getConnectedSetRecu(result, netNumber, stopAtPlane);
    }
  }
}

bool Item::isCycleRecu(ItemSet& visitedItems, Item* searchItem, Item* comeFromItem,
                       bool ignoreAreas) {
  if (ignoreAreas && dynamic_cast<ConductionArea*>(this) != nullptr) return false;
  for (Item* currentContact : normalContactsForWalk()) {
    if (currentContact == comeFromItem) continue;
    if (currentContact == searchItem) return true;
    if (visitedItems.insert(currentContact).second) {
      if (currentContact->isCycleRecu(visitedItems, searchItem, this, ignoreAreas)) return true;
    }
  }
  return false;
}

ItemSet Item::getUnconnectedSet(int netNumber) {
  ItemSet result;
  if (netNumber > 0 && !containsNet(netNumber)) return result;
  if (netNumber > 0) {
    for (Item* item : board->getConnectableItems(netNumber)) result.insert(item);
  } else {
    for (int currentNetNumber : netNumbers) {
      for (Item* item : board->getConnectableItems(currentNetNumber)) result.insert(item);
    }
  }
  for (Item* item : getConnectedSet(netNumber)) result.erase(item);
  return result;
}

ItemSet Item::getConnectionItems(StopConnectionOption stopOption) {
  ItemSet contacts = getNormalContacts();
  ItemSet result;
  if (auto* trace = dynamic_cast<Trace*>(this); trace != nullptr && trace->hasInteriorContacts()) {
    return result;
  }
  if (isRoutable()) result.insert(this);
  for (Item* contact : contacts) {
    Item* currentItem = contact;
    PointPtr prevContactPoint = normalContactPoint(*currentItem);
    if (!prevContactPoint) continue;
    int prevContactLayer = firstCommonLayer(*currentItem);
    if (auto* startTrace = dynamic_cast<Trace*>(this)) {
      if (startTrace->getNormalContacts(prevContactPoint, false).size() != 1) continue;
    }
    Item* ringItem = currentItem;
    PointPtr ringPoint = prevContactPoint;
    int ringLayer = prevContactLayer;
    long long ringSteps = 0;
    long long ringMark = 1;
    for (;;) {
      if (++ringSteps > 1 && currentItem == ringItem && prevContactLayer == ringLayer &&
          prevContactPoint->equals(*ringPoint)) {
        break;
      }
      if (ringSteps == ringMark) {
        ringItem = currentItem;
        ringPoint = prevContactPoint;
        ringLayer = prevContactLayer;
        ringMark *= 2;
      }
      auto* currentTrace = dynamic_cast<Trace*>(currentItem);
      if (!currentItem->isRoutable() ||
          (currentTrace != nullptr && currentTrace->hasInteriorContacts())) {
        break;
      }
      if (dynamic_cast<Via*>(currentItem) != nullptr) {
        if (stopOption == StopConnectionOption::VIA) break;
        if (stopOption == StopConnectionOption::FANOUT_VIA && currentItem->isFanoutVia(&result)) {
          break;
        }
      }
      result.insert(currentItem);
      ItemSet currentObContacts = currentItem->getNormalContacts();
      PointPtr nextContactPoint;
      int nextContactLayer = -1;
      Item* nextContact = nullptr;
      bool forkFound = false;
      for (Item* tmpContact : currentObContacts) {
        int tmpContactLayer = currentItem->firstCommonLayer(*tmpContact);
        if (tmpContactLayer < 0) continue;
        PointPtr tmpContactPoint = currentItem->normalContactPoint(*tmpContact);
        if (!tmpContactPoint) {
          forkFound = true;
          break;
        }
        if (prevContactLayer != tmpContactLayer || !prevContactPoint->equals(*tmpContactPoint)) {
          if (nextContact != nullptr) {
            forkFound = true;
            break;
          }
          nextContact = tmpContact;
          nextContactPoint = tmpContactPoint;
          nextContactLayer = tmpContactLayer;
        }
      }
      if (nextContact == nullptr || forkFound) break;
      currentItem = nextContact;
      prevContactPoint = nextContactPoint;
      prevContactLayer = nextContactLayer;
    }
  }
  return result;
}

bool Item::isFanoutVia(const ItemSet* ignoreItems) {
  auto isSingleContactSmdPin = [](Item* item) {
    return dynamic_cast<Pin*>(item) != nullptr && item->firstLayer() == item->lastLayer() &&
           item->getNormalContacts().size() <= 1;
  };
  for (Item* currentContact : getNormalContacts()) {
    if (isSingleContactSmdPin(currentContact)) return true;
    auto* currentTrace = dynamic_cast<Trace*>(currentContact);
    if (currentTrace == nullptr) continue;
    if (ignoreItems != nullptr && ignoreItems->count(currentContact) > 0) continue;
    if (currentTrace->getLength() >= PROTECT_FANOUT_LENGTH * currentTrace->getHalfWidth()) {
      continue;
    }
    for (Item* tmpContact : currentTrace->getNormalContacts()) {
      if (isSingleContactSmdPin(tmpContact)) return true;
      auto* contactTrace = dynamic_cast<trace::PolylineTrace*>(tmpContact);
      if (contactTrace != nullptr && tmpContact->getFixedState() == FixedState::SHOVE_FIXED &&
          contactTrace->cornerCount() == 2) {
        return true;
      }
    }
  }
  return false;
}

// ------------------------------------------------------------------------------------------
// fixed state
// ------------------------------------------------------------------------------------------

bool Item::validate() {
  bool result = board->searchTreeManager->validateEntries(*this);
  for (int i = 0; i < tileShapeCount(); i++) {
    TileShapePtr currentShape = getTileShape(i);
    if (currentShape->isEmpty()) {
      logger::warn("Item.validate: shape is empty");
      result = false;
    }
  }
  return result;
}

bool Item::isUserFixed() const {
  return static_cast<int>(fixedState_) >= static_cast<int>(FixedState::USER_FIXED);
}

bool Item::isDeletionForbidden() const {
  if (componentId > 0 || isUserFixed()) return true;
  if (auto* area = dynamic_cast<const ConductionArea*>(this)) {
    return !board->layerStructure->layers[static_cast<size_t>(area->getLayer())].isSignal;
  }
  return false;
}

bool Item::isShoveFixed() const {
  return static_cast<int>(fixedState_) >= static_cast<int>(FixedState::SHOVE_FIXED);
}

void Item::setFixedState(FixedState fixedState) {
  FixedState oldState = fixedState_;
  fixedState_ = fixedState;
  noteIfPreservedChanged(oldState);
}

void Item::unfix(bool includeInputFixed) {
  if (fixedState_ == FixedState::SYSTEM_FIXED) return;
  if (!includeInputFixed && fixedState_ == FixedState::INPUT_FIXED) return;
  FixedState oldState = fixedState_;
  std::vector<PointPtr> junctions;
  auto* trace = dynamic_cast<Trace*>(this);
  if (structure::isPreservedRoute(oldState) && trace != nullptr && isOnTheBoard()) {
    junctions = trace->interiorJunctions();
  }
  fixedState_ = FixedState::UNFIXED;
  noteIfPreservedChanged(oldState);
  if (!junctions.empty()) trace->splitAt(junctions);
}

void Item::noteIfPreservedChanged(std::optional<FixedState> oldState) {
  if (dynamic_cast<Trace*>(this) != nullptr &&
      (oldState && structure::isPreservedRoute(*oldState)) !=
          structure::isPreservedRoute(fixedState_)) {
    if (board != nullptr) board->noteNetAssignmentChanged();
  }
}

bool Item::isSelectedByFixedFilter(const actions::ItemSelectionFilter& filter) const {
  return isUserFixed() ? filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::FIXED)
                       : filter.isSelected(actions::ItemSelectionFilter::SelectableChoices::UNFIXED);
}

void Item::clearDerivedData() {
  if (searchTreesInfo_) searchTreesInfo_->clearPrecalculatedTreeShapes();
  autorouteInfo_.reset();
}

}  // namespace freerouting::board::model::items
