// Port of app.freerouting.autoroute.maze.MazeRipupResolver
//
// The CHECK_RIPUP debug trace of Java is dropped (logging only).

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/maze/AutorouteControl.hpp"
#include "freerouting/autoroute/maze/AutorouteEngine.hpp"
#include "freerouting/autoroute/maze/MazeSearchEngine.hpp"
#include "freerouting/autoroute/path/Connection.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/FixedState.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <algorithm>
#include <climits>

namespace freerouting::autoroute::maze {

namespace planar = geometry::planar;
using board::model::items::Item;
using board::model::items::ItemSet;
using board::model::items::Trace;

double MazeRipupResolver::calcFanoutViaRipupCostFactor(Trace& trace) {
  for (int i = 0; i < 2; i++) {
    ItemSet currentEndContacts = i == 0 ? trace.getStartContacts() : trace.getEndContacts();
    if (currentEndContacts.size() != 1) {
      continue;
    }
    Item* currentTraceContact = *currentEndContacts.begin();
    bool protectFanoutVia = false;
    if (dynamic_cast<board::model::items::Pin*>(currentTraceContact) != nullptr &&
        currentTraceContact->firstLayer() == currentTraceContact->lastLayer()) {
      protectFanoutVia = true;
    } else if (auto* contactTrace = dynamic_cast<board::model::trace::PolylineTrace*>(currentTraceContact)) {
      if (currentTraceContact->getFixedState() == board::model::structure::FixedState::SHOVE_FIXED &&
          contactTrace->cornerCount() == 2) {
        protectFanoutVia = true;
      }
    }
    if (protectFanoutVia) {
      double fanoutViaCostFactor = trace.getHalfWidth() / trace.getLength();
      fanoutViaCostFactor *= fanoutViaCostFactor;
      fanoutViaCostFactor *= FANOUT_COST_CONSTANT;
      return std::max(fanoutViaCostFactor, 1.0);
    }
  }
  return 1;
}

int MazeRipupResolver::checkRipup(const MazeListElement& listElement, Item& obstacleItem, bool doorIsSmall) {
  AutorouteControl& ctrl = search_.ctrl;
  if (!obstacleItem.isRoutable()) {
    return -1;
  }
  if (!ctrl.netsNotToRip.empty()) {
    for (int i = 0; i < obstacleItem.netCount(); i++) {
      if (ctrl.netsNotToRip.count(obstacleItem.getNetNumber(i)) != 0) {
        return -1;
      }
    }
  }
  if (doorIsSmall && !enterThroughSmallDoor(listElement, obstacleItem)) {
    return -1;
  }
  expansion::CompleteExpansionRoom* previousRoom = listElement.door->otherRoom(listElement.nextRoom.get());
  bool roomWasShoved = listElement.adjustment != MazeSearchElement::Adjustment::NONE;
  Item* previousItem = nullptr;
  if (auto* room = dynamic_cast<expansion::ObstacleExpansionRoom*>(previousRoom)) {
    previousItem = room->getItem();
  }
  if (roomWasShoved) {
    if (previousItem != nullptr && previousItem != &obstacleItem && previousItem->sharesNet(obstacleItem)) {
      return -1;
    }
  } else if (previousItem == &obstacleItem) {
    return MazeSearchEngine::ALREADY_RIPPED_COSTS;
  }
  double fanoutViaCostFactor = 1.0;
  double costFactor = 1;
  bool preserveFanoutProtection =
      !ctrl.removeUnconnectedVias && ctrl.ripupCosts <= (ctrl.settings->getStartRipupCosts() * 2);
  if (auto* obstacleTrace = dynamic_cast<Trace*>(&obstacleItem)) {
    costFactor = obstacleTrace->getHalfWidth();
    if (preserveFanoutProtection) {
      fanoutViaCostFactor = calcFanoutViaRipupCostFactor(*obstacleTrace);
    }
  } else if (dynamic_cast<board::model::items::Via*>(&obstacleItem) != nullptr) {
    bool lookIfFanoutVia = preserveFanoutProtection;
    ItemSet contactList = obstacleItem.getNormalContacts();
    int contactCount = 0;
    for (Item* currentContact : contactList) {
      auto* obstacleTrace = dynamic_cast<Trace*>(currentContact);
      if (obstacleTrace == nullptr || currentContact->isUserFixed()) {
        return -1;
      }
      ++contactCount;
      costFactor = std::max(costFactor, static_cast<double>(obstacleTrace->getHalfWidth()));
      if (lookIfFanoutVia && !ctrl.isFanout) {
        double currentFanoutViaCostFactor = calcFanoutViaRipupCostFactor(*obstacleTrace);
        if (currentFanoutViaCostFactor > 1) {
          fanoutViaCostFactor = currentFanoutViaCostFactor;
          lookIfFanoutVia = false;
        }
      }
    }
    if (fanoutViaCostFactor <= 1) {
      costFactor *= 0.5 * std::max(contactCount - 1, 0);
    }
  }
  double ripupCost = ctrl.ripupCosts * costFactor;
  double detour = 1;
  if (fanoutViaCostFactor <= 1 && !ctrl.isFanout) {
    std::shared_ptr<path::Connection> obstacleConnection = path::Connection::get(obstacleItem);
    if (obstacleConnection != nullptr) {
      detour = obstacleConnection->getDetour();
    }
  }
  bool randomize = ctrl.ripupPassNo >= 4 && ctrl.ripupPassNo % 3 != 0;
  if (randomize) {
    double randomNumber = search_.randomGenerator.nextDouble();
    double randomFactor = 0.5 + randomNumber * randomNumber;
    detour *= randomFactor;
  }
  ripupCost /= detour;
  ripupCost *= fanoutViaCostFactor;
  int result = std::max(javaDoubleToInt(ripupCost), 1);
  const int maxRipupCosts = INT_MAX / 100;
  result = std::min(result, maxRipupCosts);
  return result;
}

bool MazeRipupResolver::checkLeavingRippedItem(const MazeListElement& listElement) {
  auto* currentDoor = dynamic_cast<expansion::ExpansionDoor*>(listElement.door.get());
  if (currentDoor == nullptr) {
    return false;
  }
  expansion::CompleteExpansionRoom* fromRoom =
      currentDoor->otherRoom(static_cast<const expansion::CompleteExpansionRoom*>(listElement.nextRoom.get()));
  auto* obstacleRoom = dynamic_cast<expansion::ObstacleExpansionRoom*>(fromRoom);
  if (obstacleRoom == nullptr) {
    return false;
  }
  Item* currentItem = obstacleRoom->getItem();
  if (!currentItem->isRoutable()) {
    return false;
  }
  return enterThroughSmallDoor(listElement, *currentItem);
}

bool MazeRipupResolver::enterThroughSmallDoor(const MazeListElement& listElement, Item& ignoreItem) {
  if (listElement.door->getDimension() != 1) {
    return false;
  }
  planar::TileShapePtr doorShape = listElement.door->getShape();
  planar::LinePtr doorLine;
  planar::FloatPoint prevCorner = doorShape->cornerApprox(0);
  int cornerCount = doorShape->borderLineCount();
  for (int i = 1; i < cornerCount; i++) {
    planar::FloatPoint nextCorner = doorShape->cornerApprox(i);
    if (nextCorner.distanceSquare(prevCorner) > 1) {
      doorLine = doorShape->borderLine(i - 1);
      break;
    }
    prevCorner = nextCorner;
  }
  if (doorLine == nullptr) {
    return false;
  }
  planar::IntPointPtr doorCenter = doorShape->centreOfGravity().round();
  int currentLayer = listElement.nextRoom->getLayer();
  int checkRadius =
      search_.ctrl.compensatedTraceHalfWidth[static_cast<size_t>(currentLayer)] + AutorouteEngine::TRACE_WIDTH_TOLERANCE;
  std::vector<planar::LinePtr> lines{doorLine->translate(checkRadius),
                                     std::make_shared<planar::Line>(doorCenter, *doorLine->direction()->turn45Degree(2)),
                                     doorLine->translate(-checkRadius)};
  planar::Polyline checkPolyline(lines);
  planar::TileShapePtr checkShape = checkPolyline.offsetShape(checkRadius, 0);
  std::vector<int> ignoreNetNos{search_.ctrl.netNumber};
  board::searchtree::ObjectSet overlappingObjects;
  search_.autorouteEngine.autorouteSearchTree.overlappingObjects(checkShape.get(), currentLayer, ignoreNetNos,
                                                                 &overlappingObjects);
  for (board::searchtree::SearchTreeObject* currentObject : overlappingObjects) {
    auto* currentItem = fastCast<Item>(currentObject);
    if (currentItem == nullptr || currentItem == &ignoreItem) {
      continue;
    }
    if (!currentItem->sharesNet(ignoreItem)) {
      return false;
    }
    if (currentItem->getNormalContacts().count(&ignoreItem) == 0) {
      return false;
    }
  }
  return true;
}

}  // namespace freerouting::autoroute::maze
