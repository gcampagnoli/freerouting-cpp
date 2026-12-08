#include "freerouting/autoroute/ItemAutorouteInfo.hpp"

#include "freerouting/autoroute/expansion/ObstacleExpansionRoom.hpp"
#include "freerouting/autoroute/path/Connection.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>

namespace freerouting::autoroute {

using logger = freerouting::logger::FRLogger;
using expansion::ObstacleExpansionRoom;

std::shared_ptr<ObstacleExpansionRoom> ItemAutorouteInfo::getExpansionRoom(
    int index, board::searchtree::ShapeSearchTree& autorouteTree) {
  int currentShapeCount = item_->treeShapeCount(autorouteTree);
  if (!roomsAllocated_) {
    expansionRoomArr_.assign(static_cast<size_t>(std::max(currentShapeCount, 0)), nullptr);
    roomsAllocated_ = true;
  } else if (static_cast<int>(expansionRoomArr_.size()) != currentShapeCount) {
    expansionRoomArr_.resize(static_cast<size_t>(std::max(currentShapeCount, 0)));
  }
  if (index < 0 || index >= static_cast<int>(expansionRoomArr_.size())) {
    logger::warn("ItemAutorouteInfo.get_expansion_room: index " + std::to_string(index) +
                 " out of range [0, " + std::to_string(expansionRoomArr_.size()) + ")");
    return nullptr;
  }
  auto& slot = expansionRoomArr_[static_cast<size_t>(index)];
  if (slot == nullptr) {
    slot = std::make_shared<ObstacleExpansionRoom>(item_, index, autorouteTree);
  }
  return slot;
}

void ItemAutorouteInfo::resetDoors() {
  for (const auto& currentRoom : expansionRoomArr_) {
    if (currentRoom != nullptr) {
      currentRoom->resetDoors();
    }
  }
}

void ItemAutorouteInfo::emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) {
  if (!sink || intensity <= 0 || !roomsAllocated_) {
    return;
  }
  for (const auto& currentRoom : expansionRoomArr_) {
    if (currentRoom != nullptr) {
      currentRoom->emitDiagnostic(sink, intensity);
    }
  }
}

}  // namespace freerouting::autoroute

namespace freerouting::board::model::items {

autoroute::ItemAutorouteInfo& Item::getAutorouteInfo() {
  if (autorouteInfo_ == nullptr) {
    autorouteInfo_ = std::make_shared<autoroute::ItemAutorouteInfo>(this);
  }
  return *autorouteInfo_;
}

}  // namespace freerouting::board::model::items
