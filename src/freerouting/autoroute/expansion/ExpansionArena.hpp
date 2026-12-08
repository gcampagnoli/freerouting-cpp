#pragma once
// C++ only: emulates the Java garbage collector for the expansion room graph.
//
// Rooms and doors reference each other strongly (Java semantics: an object stays usable as long
// as it is reachable). The resulting shared_ptr cycles are broken by collect(): every tracked room
// or door that is not reachable from a root gets its doors cleared / its maze search elements
// reset, which releases it. Roots are the complete rooms still stored in a search tree and the
// state of the live autoroute engines (registered root providers).

#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"

#include <functional>
#include <map>
#include <memory>
#include <unordered_set>
#include <vector>

namespace freerouting::autoroute::expansion {

class ExpansionArena {
 public:
  /// Marks the objects reachable from a root.
  class Marker {
   public:
    void markRoom(ExpansionRoom* room);
    void markObject(ExpandableObject* object);

   private:
    friend class ExpansionArena;
    void drain();
    std::unordered_set<const void*> marked_;
    std::vector<ExpansionRoom*> pendingRooms_;
    std::vector<ExpandableObject*> pendingObjects_;
  };
  using RootProvider = std::function<void(Marker&)>;

  /// The arena of the current thread.
  static ExpansionArena& instance();

  void track(const ExpansionRoomPtr& room);
  void track(const ExpandableObjectPtr& object);

  void addRootProvider(const void* key, RootProvider provider);
  void removeRootProvider(const void* key);

  /// Breaks the reference cycles of the unreachable tracked objects and releases them.
  void collect();

  std::size_t trackedRoomCount() const { return rooms_.size(); }
  std::size_t trackedObjectCount() const { return objects_.size(); }

 private:
  std::vector<ExpansionRoomPtr> rooms_;
  std::vector<ExpandableObjectPtr> objects_;
  std::unordered_set<const void*> tracked_;
  std::map<const void*, RootProvider> rootProviders_;
};

}  // namespace freerouting::autoroute::expansion
