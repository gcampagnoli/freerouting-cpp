// Implementation of the expansion rooms and doors:
// app.freerouting.autoroute.expansion.{FreeSpaceExpansionRoom, IncompleteFreeSpaceExpansionRoom,
// CompleteFreeSpaceExpansionRoom, ObstacleExpansionRoom, ExpansionDoor, TargetItemExpansionDoor}

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/autoroute/expansion/ExpansionArena.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cstring>

namespace freerouting::autoroute::expansion {

namespace planar = geometry::planar;
using logger = freerouting::logger::FRLogger;
using board::model::items::Item;

namespace {

const std::vector<TargetItemExpansionDoorPtr>& emptyTargetDoors() {
  static const std::vector<TargetItemExpansionDoorPtr> empty;
  return empty;
}

template <class Ptr>
bool removeFirst(std::vector<Ptr>& list, const ExpandableObject* element) {
  for (auto it = list.begin(); it != list.end(); ++it) {
    if (static_cast<const ExpandableObject*>(it->get()) == element) {
      list.erase(it);
      return true;
    }
  }
  return false;
}

bool sameDoubleBits(double a, double b) {
  std::uint64_t bitsA = 0;
  std::uint64_t bitsB = 0;
  std::memcpy(&bitsA, &a, sizeof a);
  std::memcpy(&bitsB, &b, sizeof b);
  return bitsA == bitsB;
}

}  // namespace

// ------------------------------------------------------------------------------------------
// FreeSpaceExpansionRoom
// ------------------------------------------------------------------------------------------

void FreeSpaceExpansionRoom::resetDoors() {
  for (const ExpansionDoorPtr& currentDoor : doors_) {
    currentDoor->reset();
  }
}

bool FreeSpaceExpansionRoom::removeDoor(const ExpandableObject* door) {
  return removeFirst(doors_, door);
}

bool FreeSpaceExpansionRoom::doorExists(const ExpansionRoom* other) const {
  for (const ExpansionDoorPtr& currentDoor : doors_) {
    if (currentDoor->firstRoom.get() == other || currentDoor->secondRoom.get() == other) {
      return true;
    }
  }
  return false;
}

// ------------------------------------------------------------------------------------------
// IncompleteFreeSpaceExpansionRoom
// ------------------------------------------------------------------------------------------

const std::vector<TargetItemExpansionDoorPtr>& IncompleteFreeSpaceExpansionRoom::getTargetDoors()
    const {
  return emptyTargetDoors();
}

int IncompleteFreeSpaceExpansionRoom::getId() const {
  if (getShape() == nullptr) throwJavaNullPointer("IncompleteFreeSpaceExpansionRoom.getId");
  return 31 * getShape()->getId() + getLayer();
}

// ------------------------------------------------------------------------------------------
// CompleteFreeSpaceExpansionRoom
// ------------------------------------------------------------------------------------------

void CompleteFreeSpaceExpansionRoom::setSearchTreeEntries(
    std::vector<datastructures::ShapeTree::LeafPtr> entries, const datastructures::ShapeTree&) {
  treeEntries_ = std::move(entries);
}

int CompleteFreeSpaceExpansionRoom::compareTo(const datastructures::ComparableObject& other) const {
  // Java: other instanceof FreeSpaceExpansionRoom, then a cast to CompleteFreeSpaceExpansionRoom.
  // The only FreeSpaceExpansionRoom that is also a ComparableObject is
  // CompleteFreeSpaceExpansionRoom (IncompleteFreeSpaceExpansionRoom is not stored in trees), so
  // the cast cannot fail and one type query gives the same result without RTTI.
  if (auto* otherRoom = fastCast<const CompleteFreeSpaceExpansionRoom>(&other)) {
    return otherRoom->id_ - this->id_;
  }
  return -1;
}

void CompleteFreeSpaceExpansionRoom::removeFromTree(datastructures::ShapeTree& shapeTree) {
  shapeTree.remove(treeEntries_);
  treeEntries_.clear();
}

int CompleteFreeSpaceExpansionRoom::treeShapeCount(const datastructures::ShapeTree&) const {
  return 1;
}

planar::TileShapePtr CompleteFreeSpaceExpansionRoom::getTreeShape(const datastructures::ShapeTree&,
                                                                  int) const {
  return getShape();
}

int CompleteFreeSpaceExpansionRoom::shapeLayer(int) const { return getLayer(); }

bool CompleteFreeSpaceExpansionRoom::isObstacle(int) const { return true; }

bool CompleteFreeSpaceExpansionRoom::isTraceObstacle(int) const { return true; }

bool CompleteFreeSpaceExpansionRoom::removeDoor(const ExpandableObject* door) {
  if (fastCast<const TargetItemExpansionDoor>(door) != nullptr) {
    return removeFirst(targetDoors_, door);
  }
  return FreeSpaceExpansionRoom::removeDoor(door);
}

void CompleteFreeSpaceExpansionRoom::calculateTargetDoors(
    const datastructures::ShapeTree::TreeEntry& ownNetObject, int netNumber,
    board::searchtree::ShapeSearchTree& autorouteSearchTree) {
  this->setNetDependent();
  auto* currentItem = fastCast<Item>(ownNetObject.object);
  if (currentItem != nullptr && currentItem->isConnectableType()) {
    if (currentItem->containsNet(netNumber)) {
      planar::TileShapePtr currentConnectionShape =
          currentItem->getTraceConnectionShape(autorouteSearchTree, ownNetObject.shapeIndexInObject);
      if (currentConnectionShape != nullptr && getShape()->intersects(*currentConnectionShape)) {
        auto self = std::dynamic_pointer_cast<CompleteExpansionRoom>(shared_from_this());
        TargetItemExpansionDoorPtr newTargetDoor = TargetItemExpansionDoor::create(
            currentItem, ownNetObject.shapeIndexInObject, self, autorouteSearchTree);
        this->addTargetDoor(newTargetDoor);
      }
    }
  }
}

void CompleteFreeSpaceExpansionRoom::emitDiagnostic(const AutorouteDiagnostic::Sink& sink,
                                                    double intensity) {
  if (sink && intensity > 0) {
    sink(AutorouteDiagnostic(AutorouteDiagnostic::Kind::FREE_SPACE_ROOM, getShape(), getLayer(),
                             intensity));
  }
}

bool CompleteFreeSpaceExpansionRoom::validate(maze::AutorouteEngine& autorouteEngine) {
  bool result = true;
  std::vector<datastructures::ShapeTree::TreeEntry> overlappingObjects;
  std::vector<int> netNumbers{autorouteEngine.getNetNumber()};
  autorouteEngine.autorouteSearchTree.overlappingTreeEntries(getShape().get(), getLayer(), netNumbers,
                                                             overlappingObjects);
  for (const auto& currentEntry : overlappingObjects) {
    if (currentEntry.object == static_cast<const datastructures::ShapeTree::Storable*>(this)) {
      continue;
    }
    auto* currentObject = fastCast<board::searchtree::SearchTreeObject>(currentEntry.object);
    if (!currentObject->isTraceObstacle(autorouteEngine.getNetNumber(),
                                        currentEntry.shapeIndexInObject)) {
      continue;
    }
    if (currentObject->shapeLayer(currentEntry.shapeIndexInObject) != getLayer()) {
      continue;
    }
    planar::TileShapePtr currentShape = currentObject->getTreeShape(
        autorouteEngine.autorouteSearchTree, currentEntry.shapeIndexInObject);
    planar::TileShapePtr intersection = getShape()->intersection(*currentShape);
    if (intersection->dimension() > 1) {
      logger::warn("ExpansionRoom overlap conflict");
      result = false;
    }
  }
  return result;
}

void CompleteFreeSpaceExpansionRoom::clearDoors() {
  FreeSpaceExpansionRoom::clearDoors();
  targetDoors_.clear();
}

void CompleteFreeSpaceExpansionRoom::resetDoors() {
  FreeSpaceExpansionRoom::resetDoors();
  for (const TargetItemExpansionDoorPtr& currentDoor : targetDoors_) {
    currentDoor->reset();
  }
}

// ------------------------------------------------------------------------------------------
// ObstacleExpansionRoom
// ------------------------------------------------------------------------------------------

ObstacleExpansionRoom::ObstacleExpansionRoom(Item* item, int indexInItem,
                                             board::searchtree::ShapeSearchTree& shapeTree)
    : item_(item), indexInItem_(indexInItem), shape_(item->getTreeShape(shapeTree, indexInItem)) {}

int ObstacleExpansionRoom::getLayer() const { return item_->shapeLayer(indexInItem_); }

int ObstacleExpansionRoom::getId() const { return (item_->getId() << 10) | indexInItem_; }

bool ObstacleExpansionRoom::doorExists(const ExpansionRoom* other) const {
  for (const ExpansionDoorPtr& currentDoor : doors_) {
    if (currentDoor->firstRoom.get() == other || currentDoor->secondRoom.get() == other) {
      return true;
    }
  }
  return false;
}

bool ObstacleExpansionRoom::createOverlapDoor(ObstacleExpansionRoom& other) {
  if (this->doorExists(&other)) {
    return false;
  }
  if (!(item_->isRoutable() && other.item_->isRoutable())) {
    return false;
  }
  if (!item_->sharesNet(*other.item_)) {
    return false;
  }
  if (item_ == other.item_) {
    if (dynamic_cast<board::model::trace::PolylineTrace*>(item_) == nullptr) {
      return false;
    }
    if (indexInItem_ != other.indexInItem_ + 1 && indexInItem_ != other.indexInItem_ - 1) {
      return false;
    }
  }
  if (item_ != other.item_ && meetOnPin(item_, other.item_)) {
    return false;
  }
  ExpansionDoorPtr newDoor = ExpansionDoor::create(shared_from_this(), other.shared_from_this(), 2);
  this->addDoor(newDoor);
  other.addDoor(newDoor);
  return true;
}

bool ObstacleExpansionRoom::meetOnPin(Item* first, Item* second) {
  auto* a = dynamic_cast<board::model::trace::PolylineTrace*>(first);
  auto* b = dynamic_cast<board::model::trace::PolylineTrace*>(second);
  if (a == nullptr || b == nullptr) {
    return false;
  }
  for (const planar::PointPtr& end : {a->firstCorner(), a->lastCorner()}) {
    if (end->equals(*b->firstCorner()) || end->equals(*b->lastCorner())) {
      board::actions::ItemSelectionFilter pinFilter(
          {board::actions::ItemSelectionFilter::SelectableChoices::PINS});
      board::model::items::ItemSet pins = a->board->pickItems(end, a->getLayer(), &pinFilter);
      if (!pins.empty()) {
        return true;
      }
    }
  }
  return false;
}

void ObstacleExpansionRoom::resetDoors() {
  for (const ExpansionDoorPtr& currentDoor : doors_) {
    currentDoor->reset();
  }
}

const std::vector<TargetItemExpansionDoorPtr>& ObstacleExpansionRoom::getTargetDoors() const {
  return emptyTargetDoors();
}

board::searchtree::SearchTreeObject* ObstacleExpansionRoom::getObject() { return item_; }

bool ObstacleExpansionRoom::removeDoor(const ExpandableObject* door) {
  return removeFirst(doors_, door);
}

void ObstacleExpansionRoom::emitDiagnostic(const AutorouteDiagnostic::Sink& sink,
                                           double intensity) {
  if (sink && intensity > 0) {
    sink(AutorouteDiagnostic(AutorouteDiagnostic::Kind::OBSTACLE_ROOM, getShape(), getLayer(),
                             intensity));
  }
}

// ------------------------------------------------------------------------------------------
// ExpansionDoor
// ------------------------------------------------------------------------------------------

ExpansionDoor::ExpansionDoor(ExpansionRoomPtr firstRoom, ExpansionRoomPtr secondRoom, int dimension)
    : firstRoom(std::move(firstRoom)), secondRoom(std::move(secondRoom)), dimension(dimension) {}

ExpansionDoorPtr ExpansionDoor::create(ExpansionRoomPtr firstRoom, ExpansionRoomPtr secondRoom,
                                       int dimension) {
  ExpansionArena& arena = ExpansionArena::instance();
  arena.track(firstRoom);
  arena.track(secondRoom);
  auto door = std::make_shared<ExpansionDoor>(std::move(firstRoom), std::move(secondRoom), dimension);
  arena.track(std::static_pointer_cast<ExpandableObject>(door));
  return door;
}

ExpansionDoorPtr ExpansionDoor::create(ExpansionRoomPtr firstRoom, ExpansionRoomPtr secondRoom) {
  int dimension = firstRoom->getShape()->intersection(*secondRoom->getShape())->dimension();
  return create(std::move(firstRoom), std::move(secondRoom), dimension);
}

planar::TileShapePtr ExpansionDoor::getShape() const {
  planar::TileShapePtr firstShape = firstRoom->getShape();
  planar::TileShapePtr secondShape = secondRoom->getShape();
  if (cachedShape_ != nullptr && firstShape == cachedFirstRoomShape_ &&
      secondShape == cachedSecondRoomShape_) {
    return cachedShape_;
  }
  planar::TileShapePtr result = firstShape->intersection(*secondShape);
  cachedFirstRoomShape_ = firstShape;
  cachedSecondRoomShape_ = secondShape;
  cachedShape_ = result;
  return result;
}

ExpansionRoom* ExpansionDoor::otherRoom(const ExpansionRoom* room) const {
  if (room == firstRoom.get()) return secondRoom.get();
  if (room == secondRoom.get()) return firstRoom.get();
  return nullptr;
}

CompleteExpansionRoom* ExpansionDoor::otherRoom(const CompleteExpansionRoom* room) const {
  return fastCast<CompleteExpansionRoom>(otherRoom(static_cast<const ExpansionRoom*>(room)));
}

int ExpansionDoor::mazeSearchElementCount() const {
  if (!sectionsAllocated_) throwJavaNullPointer("ExpansionDoor.mazeSearchElementCount");
  return static_cast<int>(sectionArr.size());
}

maze::MazeSearchElement& ExpansionDoor::getMazeSearchElement(int index) {
  if (!sectionsAllocated_) throwJavaNullPointer("ExpansionDoor.getMazeSearchElement");
  return sectionArr.at(static_cast<size_t>(index));
}

std::vector<planar::FloatLine> ExpansionDoor::getSectionSegments(double offsetParam) {
  planar::TileShapePtr doorShape = this->getShape();
  if (cachedSectionSegments_ && doorShape == cachedSectionShape_ &&
      sameDoubleBits(offsetParam, cachedSectionOffset_)) {
    if (cachedSectionCount_ > 0) {
      this->allocateSections(cachedSectionCount_);
    }
    return *cachedSectionSegments_;
  }
  double offset = offsetParam + maze::AutorouteEngine::TRACE_WIDTH_TOLERANCE;
  if (doorShape->isEmpty()) {
    return {};
  }
  planar::FloatLine doorLineSegment;
  planar::FloatLine shrinkedLineSegment;
  if (this->dimension == 1) {
    std::optional<planar::FloatLine> diagonal = doorShape->diagonalCornerSegment();
    if (!diagonal) throwJavaNullPointer("ExpansionDoor.getSectionSegments: diagonal");
    doorLineSegment = *diagonal;
    shrinkedLineSegment = doorLineSegment.shrinkSegment(offset);
  } else if (this->dimension == 2 &&
             fastCast<CompleteFreeSpaceExpansionRoom>(firstRoom.get()) != nullptr &&
             fastCast<CompleteFreeSpaceExpansionRoom>(secondRoom.get()) != nullptr) {
    std::optional<planar::FloatLine> line = calcDoorLineSegment(*doorShape);
    if (!line) {
      return {};
    }
    doorLineSegment = *line;
    if (doorLineSegment.b.distanceSquare(doorLineSegment.a) < 4 * offset * offset) {
      return {};
    }
    shrinkedLineSegment = doorLineSegment.shrinkSegment(offset);
  } else {
    planar::FloatPoint gravityPoint = doorShape->centreOfGravity();
    doorLineSegment = planar::FloatLine(gravityPoint, gravityPoint);
    shrinkedLineSegment = doorLineSegment;
  }
  const double maxDoorSectionWidth = 10 * offset;
  int sectionCount =
      javaDoubleToInt(doorLineSegment.b.distance(doorLineSegment.a) / maxDoorSectionWidth) + 1;
  this->allocateSections(sectionCount);
  std::vector<planar::FloatLine> result = shrinkedLineSegment.divideSegmentIntoSections(sectionCount);
  cachedSectionShape_ = doorShape;
  cachedSectionOffset_ = offsetParam;
  cachedSectionCount_ = sectionCount;
  cachedSectionSegments_ = result;
  return result;
}

std::optional<planar::FloatLine> ExpansionDoor::calcDoorLineSegment(
    const planar::TileShape& doorShape) const {
  planar::TileShapePtr firstRoomShape = firstRoom->getShape();
  planar::TileShapePtr secondRoomShape = secondRoom->getShape();
  planar::PointPtr firstCorner;
  planar::PointPtr secondCorner;
  int cornerCount = doorShape.borderLineCount();
  for (int i = 0; i < cornerCount; i++) {
    planar::PointPtr currentCorner = doorShape.corner(i);
    if (!firstRoomShape->containsInside(*currentCorner) &&
        !secondRoomShape->containsInside(*currentCorner)) {
      if (firstCorner == nullptr) {
        firstCorner = currentCorner;
      } else if (!firstCorner->equals(*currentCorner)) {
        secondCorner = currentCorner;
        break;
      }
    }
  }
  if (firstCorner == nullptr || secondCorner == nullptr) {
    return std::nullopt;
  }
  return planar::FloatLine(firstCorner->toFloat(), secondCorner->toFloat());
}

void ExpansionDoor::reset() {
  for (maze::MazeSearchElement& currentSection : sectionArr) {
    currentSection.reset();
  }
}

int ExpansionDoor::getId() const {
  int id1 = firstRoom->getId();
  int id2 = secondRoom->getId();
  return std::min(id1, id2) * 31 + std::max(id1, id2);
}

void ExpansionDoor::allocateSections(int sectionCount) {
  if (sectionsAllocated_ && static_cast<int>(sectionArr.size()) == sectionCount) {
    return;
  }
  sectionArr.assign(static_cast<size_t>(sectionCount), maze::MazeSearchElement());
  sectionsAllocated_ = true;
}

void ExpansionDoor::forEachReference(const std::function<void(ExpansionRoom*)>& onRoom,
                                     const std::function<void(ExpandableObject*)>& onObject) {
  onRoom(firstRoom.get());
  onRoom(secondRoom.get());
  for (maze::MazeSearchElement& section : sectionArr) {
    if (section.backtrackDoor) onObject(section.backtrackDoor.get());
  }
}

// ------------------------------------------------------------------------------------------
// TargetItemExpansionDoor
// ------------------------------------------------------------------------------------------

TargetItemExpansionDoor::TargetItemExpansionDoor(Item* item, int treeEntryNo,
                                                 std::shared_ptr<CompleteExpansionRoom> room,
                                                 board::searchtree::ShapeSearchTree& searchTree)
    : item(item), treeEntryNo(treeEntryNo), room(std::move(room)) {
  if (this->room == nullptr) {
    shape_ = planar::Simplex::EMPTY();
  } else {
    planar::TileShapePtr itemShape = item->getTreeShape(searchTree, treeEntryNo);
    shape_ = itemShape->intersection(*this->room->getShape());
  }
}

TargetItemExpansionDoorPtr TargetItemExpansionDoor::create(
    Item* item, int treeEntryNo, std::shared_ptr<CompleteExpansionRoom> room,
    board::searchtree::ShapeSearchTree& searchTree) {
  ExpansionArena& arena = ExpansionArena::instance();
  if (room != nullptr) arena.track(std::static_pointer_cast<ExpansionRoom>(room));
  auto door = std::make_shared<TargetItemExpansionDoor>(item, treeEntryNo, std::move(room), searchTree);
  arena.track(std::static_pointer_cast<ExpandableObject>(door));
  return door;
}

bool TargetItemExpansionDoor::isDestinationDoor() const {
  ItemAutorouteInfo& itemInfo = item->getAutorouteInfo();
  if (dynamic_cast<board::model::items::ConductionArea*>(item) != nullptr) {
    return itemInfo.isDestinationInfo();
  }
  return !itemInfo.isStartInfo();
}

bool TargetItemExpansionDoor::isStartDoor() const {
  return item->getAutorouteInfo().isStartInfo();
}

int TargetItemExpansionDoor::getId() const {
  return 31 * item->getId() + (room != nullptr ? room->getId() : 0);
}

void TargetItemExpansionDoor::forEachReference(
    const std::function<void(ExpansionRoom*)>& onRoom,
    const std::function<void(ExpandableObject*)>& onObject) {
  if (room != nullptr) onRoom(room.get());
  if (mazeSearchInfo_.backtrackDoor) onObject(mazeSearchInfo_.backtrackDoor.get());
}

}  // namespace freerouting::autoroute::expansion
