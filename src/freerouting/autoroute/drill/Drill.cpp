// Implementation of app.freerouting.autoroute.drill.{ExpansionDrill, DrillPage, DrillPageArray}

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/drill/DrillPage.hpp"
#include "freerouting/autoroute/drill/DrillPageArray.hpp"
#include "freerouting/autoroute/drill/ExpansionDrill.hpp"
#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/geometry/planar/ConvexShape.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/PolylineArea.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::autoroute::drill {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::model::items::Pin;
using expansion::CompleteExpansionRoom;

// ------------------------------------------------------------------------------------------
// ExpansionDrill
// ------------------------------------------------------------------------------------------

ExpansionDrill::ExpansionDrill(planar::TileShapePtr shape, planar::PointPtr location, int firstLayer,
                               int lastLayer)
    : location(std::move(location)),
      firstLayer(firstLayer),
      lastLayer(lastLayer),
      roomArr(static_cast<size_t>(lastLayer - firstLayer + 1)),
      mazeSearchElements_(static_cast<size_t>(lastLayer - firstLayer + 1)),
      shape_(std::move(shape)) {}

bool ExpansionDrill::calculateExpansionRooms(maze::AutorouteEngine& autorouteEngine) {
  planar::TileShapePtr searchShape = planar::TileShape::getInstance(*location);
  board::searchtree::ObjectSet overlapSet =
      autorouteEngine.autorouteSearchTree.overlappingObjects(searchShape.get(), -1);
  std::vector<board::searchtree::SearchTreeObject*> overlaps(overlapSet.begin(), overlapSet.end());
  for (int i = this->firstLayer; i <= this->lastLayer; i++) {
    std::shared_ptr<CompleteExpansionRoom> foundRoom;
    auto it = overlaps.begin();
    while (it != overlaps.end()) {
      auto* currentRoom = dynamic_cast<CompleteExpansionRoom*>(*it);
      if (currentRoom == nullptr) {
        it = overlaps.erase(it);
        continue;
      }
      if (currentRoom->getLayer() == i) {
        foundRoom = std::dynamic_pointer_cast<CompleteExpansionRoom>(currentRoom->shared_from_this());
        it = overlaps.erase(it);
        break;
      }
      ++it;
    }
    if (foundRoom == nullptr) {
      auto newIncompleteRoom =
          std::make_shared<expansion::IncompleteFreeSpaceExpansionRoom>(nullptr, i, searchShape);
      std::vector<expansion::CompleteFreeSpaceExpansionRoomPtr> newRooms =
          autorouteEngine.completeExpansionRoom(newIncompleteRoom);
      if (newRooms.size() != 1) {
        return false;
      }
      foundRoom = newRooms.front();
    }
    this->roomArr[static_cast<size_t>(i - firstLayer)] = foundRoom;
  }
  return true;
}

void ExpansionDrill::reset() {
  for (maze::MazeSearchElement& currentInfo : mazeSearchElements_) {
    currentInfo.reset();
  }
}

int ExpansionDrill::getId() const {
  return 31 * (31 * location->getId() + firstLayer) + lastLayer;
}

void ExpansionDrill::emitDiagnostic(const AutorouteDiagnostic::Sink& sink, double intensity) const {
  if (sink && intensity > 0) {
    sink(AutorouteDiagnostic(AutorouteDiagnostic::Kind::EXPANSION_DRILL, shape_, -1, intensity));
  }
}

void ExpansionDrill::forEachReference(
    const std::function<void(expansion::ExpansionRoom*)>& onRoom,
    const std::function<void(expansion::ExpandableObject*)>& onObject) {
  for (const auto& room : roomArr) {
    if (room != nullptr) onRoom(room.get());
  }
  for (maze::MazeSearchElement& element : mazeSearchElements_) {
    if (element.backtrackDoor) onObject(element.backtrackDoor.get());
  }
}

// ------------------------------------------------------------------------------------------
// DrillPage
// ------------------------------------------------------------------------------------------

DrillPage::DrillPage(planar::IntBoxPtr shape, board::facade::RoutingBoard* board)
    : shape(std::move(shape)),
      mazeSearchElements_(static_cast<size_t>(board->getLayerCount())),
      board_(board) {}

planar::PointPtr DrillPage::calcPinCenterInDrill(const planar::TileShape& drillShape, int layer,
                                                 board::facade::RoutingBoard& board) {
  board::model::items::ItemSet overlappingItems = board.overlappingItems(drillShape, layer);
  planar::PointPtr result;
  for (Item* currentItem : overlappingItems) {
    if (auto* currentPin = dynamic_cast<Pin*>(currentItem)) {
      if (currentPin->drillAllowed() && drillShape.containsInside(*currentPin->getCenter())) {
        result = currentPin->getCenter();
      }
    }
  }
  return result;
}

void DrillPage::addPlanePinCandidates(maze::AutorouteEngine& autorouteEngine,
                                      const planar::TileShapePtr& drillShape,
                                      const std::vector<Pin*>& planePins, rules::Net* net) {
  if (planePins.empty() || net->getNetClass() == nullptr) {
    return;
  }
  const rules::ViaRulePtr& viaRule = net->getNetClass()->getViaRule();
  if (viaRule == nullptr || viaRule->viaCount() == 0) {
    return;
  }
  planar::ConvexShapePtr viaShape = viaRule->getVia(0)->getPadstack()->getShape(0);
  if (viaShape == nullptr) {
    return;
  }
  planar::ConvexShapePtr shrunk = drillShape->shrink(0.5 * viaShape->maxWidth());
  auto inner = std::dynamic_pointer_cast<const planar::TileShape>(shrunk);
  if (inner == nullptr || inner->isEmpty()) {
    return;
  }
  for (Pin* pin : planePins) {
    planar::PointPtr location = inner->nearestPointApprox(pin->getCenter()->toFloat()).round();
    if (!drillShape->contains(*location)) {
      continue;
    }
    auto drill = std::make_shared<ExpansionDrill>(drillShape, location, 0, board_->getLayerCount() - 1);
    if (drill->calculateExpansionRooms(autorouteEngine)) {
      drills_->push_back(drill);
    }
  }
}

const std::vector<ExpansionDrillPtr>& DrillPage::getDrills(maze::AutorouteEngine& autorouteEngine,
                                                           bool attachSmd) {
  return getDrills(autorouteEngine, attachSmd, true);
}

const std::vector<ExpansionDrillPtr>& DrillPage::getDrills(maze::AutorouteEngine& autorouteEngine,
                                                           bool attachSmd,
                                                           bool centreOfGravityCandidate) {
  if (!drills_ || autorouteEngine.getNetNumber() != netNumber_ || attachSmdCached_ != attachSmd ||
      centreOfGravityCandidateCached_ != centreOfGravityCandidate) {
    netNumber_ = autorouteEngine.getNetNumber();
    attachSmdCached_ = attachSmd;
    centreOfGravityCandidateCached_ = centreOfGravityCandidate;
    drills_.emplace();
    board::searchtree::ShapeSearchTree& searchTree = autorouteEngine.autorouteSearchTree;
    std::vector<datastructures::ShapeTree::TreeEntry> overlaps;
    searchTree.overlappingTreeEntries(shape.get(), -1, overlaps);
    std::vector<planar::TileShapePtr> cutoutShapes;
    planar::TileShapePtr prevObstacleShape = planar::IntBox::EMPTY();
    rules::Net* net = board_->rules->nets.get(netNumber_);
    bool planeNet = net != nullptr && net->containsPlane();
    std::vector<Pin*> planePins;
    for (const auto& currentEntry : overlaps) {
      auto* currentItem = fastCast<Item>(currentEntry.object);
      if (currentItem == nullptr) {
        continue;
      }
      if (planeNet) {
        auto* planePin = dynamic_cast<Pin*>(currentItem);
        if (planePin != nullptr && planePin->firstLayer() == planePin->lastLayer() &&
            planePin->containsNet(netNumber_) &&
            std::find(planePins.begin(), planePins.end(), planePin) == planePins.end()) {
          planePins.push_back(planePin);
        }
      }
      if (currentItem->isDrillable(netNumber_)) {
        continue;
      }
      if (auto* pin = dynamic_cast<Pin*>(currentItem)) {
        if (attachSmd && pin->drillAllowed() && pin->containsNet(netNumber_) &&
            !pin->isPlaneEscapeObstacle()) {
          continue;
        }
      }
      planar::TileShapePtr currentObstacleShape =
          currentItem->getTreeShape(searchTree, currentEntry.shapeIndexInObject);
      if (!prevObstacleShape->contains(*currentObstacleShape)) {
        planar::TileShapePtr currentCutoutShape = currentObstacleShape->intersection(*shape);
        if (currentCutoutShape->dimension() == 2) {
          cutoutShapes.push_back(currentCutoutShape);
        }
      }
      prevObstacleShape = currentObstacleShape;
    }
    std::vector<planar::PolylineShapePtr> holes(cutoutShapes.begin(), cutoutShapes.end());
    planar::PolylineArea shapeWithHoles(shape, holes);
    std::vector<planar::TileShapePtr> drillShapes =
        shapeWithHoles.splitToConvex(autorouteEngine.stoppableThread);
    int drillFirstLayer = 0;
    int drillLastLayer = board_->getLayerCount() - 1;
    for (const planar::TileShapePtr& currentDrillShape : drillShapes) {
      planar::PointPtr pinCenter;
      if (attachSmd) {
        pinCenter = calcPinCenterInDrill(*currentDrillShape, drillFirstLayer, *autorouteEngine.board);
        if (pinCenter == nullptr) {
          pinCenter = calcPinCenterInDrill(*currentDrillShape, drillLastLayer, *autorouteEngine.board);
        }
      }
      planar::PointPtr currentDrillLocation = pinCenter;
      if (currentDrillLocation == nullptr) {
        currentDrillLocation = currentDrillShape->centreOfGravity().round();
      }
      auto newDrill = std::make_shared<ExpansionDrill>(currentDrillShape, currentDrillLocation,
                                                       drillFirstLayer, drillLastLayer);
      if (newDrill->calculateExpansionRooms(autorouteEngine)) {
        drills_->push_back(newDrill);
      }
      addPlanePinCandidates(autorouteEngine, currentDrillShape, planePins, net);
      if (centreOfGravityCandidate && pinCenter != nullptr) {
        planar::PointPtr centreOfGravity = currentDrillShape->centreOfGravity().round();
        if (!centreOfGravity->equals(*pinCenter)) {
          auto cogDrill = std::make_shared<ExpansionDrill>(currentDrillShape, centreOfGravity,
                                                           drillFirstLayer, drillLastLayer);
          if (cogDrill->calculateExpansionRooms(autorouteEngine)) {
            drills_->push_back(cogDrill);
          }
        }
      }
    }
  }
  return *drills_;
}

planar::TileShapePtr DrillPage::getShape() const { return shape; }

void DrillPage::reset() {
  if (drills_) {
    for (const ExpansionDrillPtr& currentDrill : *drills_) {
      currentDrill->reset();
    }
  }
  for (maze::MazeSearchElement& currentInfo : mazeSearchElements_) {
    currentInfo.reset();
  }
}

void DrillPage::emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) const {
  if (!sink || intensity <= 0 || !drills_) {
    return;
  }
  for (const ExpansionDrillPtr& currentDrill : *drills_) {
    currentDrill->emitDiagnostic(sink, intensity);
  }
}

int DrillPage::getId() const { return 31 * shape->getId() + netNumber_; }

void DrillPage::forEachReference(const std::function<void(expansion::ExpansionRoom*)>& onRoom,
                                 const std::function<void(expansion::ExpandableObject*)>& onObject) {
  if (drills_) {
    for (const ExpansionDrillPtr& drill : *drills_) {
      onObject(drill.get());
    }
  }
  for (maze::MazeSearchElement& element : mazeSearchElements_) {
    if (element.backtrackDoor) onObject(element.backtrackDoor.get());
  }
  (void)onRoom;
}

// ------------------------------------------------------------------------------------------
// DrillPageArray
// ------------------------------------------------------------------------------------------

DrillPageArray::DrillPageArray(board::facade::RoutingBoard& board, int maxPageWidth)
    : bounds_(board.boundingBox) {
  double length = bounds_->ur->x - bounds_->ll->x;
  double height = bounds_->ur->y - bounds_->ll->y;
  columnCount_ = javaDoubleToInt(std::ceil(length / maxPageWidth));
  rowCount_ = javaDoubleToInt(std::ceil(height / maxPageWidth));
  pageWidth_ = javaDoubleToInt(std::ceil(length / columnCount_));
  pageHeight_ = javaDoubleToInt(std::ceil(height / rowCount_));
  pages_.assign(static_cast<size_t>(rowCount_), std::vector<DrillPagePtr>(static_cast<size_t>(columnCount_)));
  for (int j = 0; j < rowCount_; j++) {
    for (int i = 0; i < columnCount_; i++) {
      int llX = bounds_->ll->x + i * pageWidth_;
      int urX = (i == columnCount_ - 1) ? bounds_->ur->x : llX + pageWidth_;
      int llY = bounds_->ll->y + j * pageHeight_;
      int urY = (j == rowCount_ - 1) ? bounds_->ur->y : llY + pageHeight_;
      pages_[static_cast<size_t>(j)][static_cast<size_t>(i)] =
          std::make_shared<DrillPage>(std::make_shared<planar::IntBox>(llX, llY, urX, urY), &board);
    }
  }
}

void DrillPageArray::invalidate(const planar::TileShape& shape) {
  for (const DrillPagePtr& currentPage : overlappingPages(shape)) {
    currentPage->invalidate();
  }
}

std::vector<DrillPagePtr> DrillPageArray::overlappingPages(const planar::TileShape& shape) const {
  std::vector<DrillPagePtr> result;
  planar::IntBoxPtr shapeBox = shape.boundingBox()->intersection(*bounds_);
  int minJ = javaDoubleToInt(std::floor(static_cast<double>(shapeBox->ll->y - bounds_->ll->y) /
                                        static_cast<double>(pageHeight_)));
  double maxJ = static_cast<double>(shapeBox->ur->y - bounds_->ll->y) / static_cast<double>(pageHeight_);
  int minI = javaDoubleToInt(std::floor(static_cast<double>(shapeBox->ll->x - bounds_->ll->x) /
                                        static_cast<double>(pageWidth_)));
  double maxI = static_cast<double>(shapeBox->ur->x - bounds_->ll->x) / static_cast<double>(pageWidth_);
  for (int j = minJ; j < maxJ; j++) {
    for (int i = minI; i < maxI; i++) {
      const DrillPagePtr& currentPage = pages_.at(static_cast<size_t>(j)).at(static_cast<size_t>(i));
      planar::TileShapePtr intersection = shape.intersection(*currentPage->shape);
      if (intersection->dimension() > 1) {
        result.push_back(currentPage);
      }
    }
  }
  return result;
}

void DrillPageArray::reset() {
  for (auto& currentRow : pages_) {
    for (const DrillPagePtr& page : currentRow) {
      page->reset();
    }
  }
}

void DrillPageArray::emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) const {
  if (!sink || intensity <= 0) {
    return;
  }
  for (const auto& currentRow : pages_) {
    for (const DrillPagePtr& page : currentRow) {
      page->emitDiagnostics(sink, intensity);
    }
  }
}

}  // namespace freerouting::autoroute::drill

// ------------------------------------------------------------------------------------------
// Via.getAutorouteDrillInfo (defined with the autoroute package)
// ------------------------------------------------------------------------------------------

#include "freerouting/autoroute/ItemAutorouteInfo.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"

namespace freerouting::board::model::items {

autoroute::drill::ExpansionDrill* Via::getAutorouteDrillInfo(searchtree::ShapeSearchTree& autorouteTree) {
  if (autorouteDrillInfo_ == nullptr) {
    autoroute::ItemAutorouteInfo& viaAutorouteInfo = this->getAutorouteInfo();
    geometry::planar::TileShapePtr currentDrillShape =
        geometry::planar::TileShape::getInstance(*this->getCenter());
    autorouteDrillInfo_ = std::make_shared<autoroute::drill::ExpansionDrill>(
        currentDrillShape, this->getCenter(), this->firstLayer(), this->lastLayer());
    int viaLayerCount = this->lastLayer() - this->firstLayer() + 1;
    for (int i = 0; i < viaLayerCount; i++) {
      autorouteDrillInfo_->roomArr[static_cast<size_t>(i)] =
          viaAutorouteInfo.getExpansionRoom(i, autorouteTree);
    }
  }
  return autorouteDrillInfo_.get();
}

}  // namespace freerouting::board::model::items
