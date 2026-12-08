#pragma once
// Replacement for Java Comparable<Object>, shared by ShapeTree::Storable and
// UndoableObjects::Storable so that one class (a board item) implements a single compareTo.

namespace freerouting::board::searchtree {
class SearchTreeObject;
}
namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::autoroute::expansion {
class CompleteFreeSpaceExpansionRoom;
}

namespace freerouting::datastructures {

class ComparableObject {
 public:
  virtual ~ComparableObject() = default;
  /// Negative, zero or positive as this object is less than, equal to or greater than other.
  virtual int compareTo(const ComparableObject& other) const = 0;

  // Type queries used by fastCast (FastCast.hpp) instead of dynamic_cast in the hot loops: these
  // classes are joined by virtual inheritance, and dynamic_cast across it walks the class
  // hierarchy comparing type names with strcmp. Each returns this object as the named class or
  // nullptr, exactly like dynamic_cast.
  virtual board::searchtree::SearchTreeObject* asSearchTreeObject() { return nullptr; }
  virtual const board::searchtree::SearchTreeObject* asSearchTreeObject() const { return nullptr; }
  virtual board::model::items::Item* asItem() { return nullptr; }
  virtual const board::model::items::Item* asItem() const { return nullptr; }
  virtual autoroute::expansion::CompleteFreeSpaceExpansionRoom* asCompleteFreeSpaceExpansionRoom() {
    return nullptr;
  }
  virtual const autoroute::expansion::CompleteFreeSpaceExpansionRoom* asCompleteFreeSpaceExpansionRoom() const {
    return nullptr;
  }
};

/// Strict weak ordering by compareTo, for std::set / std::map of pointers (Java TreeSet with
/// natural ordering).
struct ComparableLess {
  bool operator()(const ComparableObject* a, const ComparableObject* b) const {
    return a->compareTo(*b) < 0;
  }
};

}  // namespace freerouting::datastructures
