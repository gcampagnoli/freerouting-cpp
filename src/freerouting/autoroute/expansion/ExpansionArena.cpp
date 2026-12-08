#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/expansion/ExpansionArena.hpp"

#include "freerouting/autoroute/expansion/ExpansionDoor.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/autoroute/expansion/TargetItemExpansionDoor.hpp"

namespace freerouting::autoroute::expansion {

void ExpansionArena::Marker::markRoom(ExpansionRoom* room) {
  if (room != nullptr && marked_.insert(room).second) {
    pendingRooms_.push_back(room);
  }
}

void ExpansionArena::Marker::markObject(ExpandableObject* object) {
  if (object != nullptr && marked_.insert(object).second) {
    pendingObjects_.push_back(object);
  }
}

void ExpansionArena::Marker::drain() {
  auto onRoom = [this](ExpansionRoom* room) { markRoom(room); };
  auto onObject = [this](ExpandableObject* object) { markObject(object); };
  while (!pendingRooms_.empty() || !pendingObjects_.empty()) {
    if (!pendingRooms_.empty()) {
      ExpansionRoom* room = pendingRooms_.back();
      pendingRooms_.pop_back();
      for (const ExpansionDoorPtr& door : room->getDoors()) {
        markObject(door.get());
      }
      if (auto* completeRoom = dynamic_cast<CompleteExpansionRoom*>(room)) {
        for (const TargetItemExpansionDoorPtr& door : completeRoom->getTargetDoors()) {
          markObject(door.get());
        }
      }
    } else {
      ExpandableObject* object = pendingObjects_.back();
      pendingObjects_.pop_back();
      object->forEachReference(onRoom, onObject);
    }
  }
}

ExpansionArena& ExpansionArena::instance() {
  thread_local ExpansionArena arena;
  return arena;
}

void ExpansionArena::track(const ExpansionRoomPtr& room) {
  if (room != nullptr && tracked_.insert(room.get()).second) {
    rooms_.push_back(room);
  }
}

void ExpansionArena::track(const ExpandableObjectPtr& object) {
  if (object != nullptr && tracked_.insert(object.get()).second) {
    objects_.push_back(object);
  }
}

void ExpansionArena::addRootProvider(const void* key, RootProvider provider) {
  rootProviders_[key] = std::move(provider);
}

void ExpansionArena::removeRootProvider(const void* key) { rootProviders_.erase(key); }

void ExpansionArena::collect() {
  Marker marker;
  for (const ExpansionRoomPtr& room : rooms_) {
    auto* completeRoom = fastCast<CompleteFreeSpaceExpansionRoom>(room.get());
    if (completeRoom != nullptr && completeRoom->isInTree()) {
      marker.markRoom(room.get());
    }
  }
  for (auto& [key, provider] : rootProviders_) {
    provider(marker);
  }
  marker.drain();

  // Break the cycles of the unreachable objects. The vectors are moved out first, because
  // releasing objects must not touch the arena while it is being rebuilt.
  std::vector<ExpansionRoomPtr> oldRooms = std::move(rooms_);
  std::vector<ExpandableObjectPtr> oldObjects = std::move(objects_);
  rooms_.clear();
  objects_.clear();
  tracked_.clear();
  for (const ExpandableObjectPtr& object : oldObjects) {
    if (marker.marked_.count(object.get()) != 0) {
      tracked_.insert(object.get());
      objects_.push_back(object);
    } else {
      object->reset();
    }
  }
  for (const ExpansionRoomPtr& room : oldRooms) {
    if (marker.marked_.count(room.get()) != 0) {
      tracked_.insert(room.get());
      rooms_.push_back(room);
    } else {
      room->clearDoors();
    }
  }
}

}  // namespace freerouting::autoroute::expansion
