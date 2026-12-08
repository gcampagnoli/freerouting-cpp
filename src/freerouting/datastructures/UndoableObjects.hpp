#pragma once
// Port of app.freerouting.datastructures.UndoableObjects

#include "freerouting/datastructures/ComparableObject.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace freerouting::datastructures {

/// Database of objects that supports undo and redo through snapshots.
///
/// Objects are kept in a map ordered by compareTo (Java ConcurrentSkipListMap), so iteration is
/// deterministic. The undo/redo history is a graph of nodes with cycles that Java leaves to the
/// garbage collector; here the nodes live in an arena and unreachable ones are reclaimed by a
/// mark-and-sweep from the live roots (the object map and the deleted-object lists).
///
/// Not thread-safe: unlike the Java ConcurrentSkipListMap, concurrent modification from several
/// threads is not supported.
class UndoableObjects {
 public:
  /// Interface for objects stored here (Java UndoableObjects.Storable).
  class Storable : public virtual ComparableObject {
   public:
    /// Creates an exact copy of this object (used to save the state for undo).
    virtual std::shared_ptr<Storable> clone() const = 0;
    /// Hook for the trace logging Java does for board items in delete(); default: nothing.
    virtual void traceDelete() const {}
  };
  using StorablePtr = std::shared_ptr<Storable>;
  using ObjectList = std::vector<StorablePtr>;

  /// Stored object together with its undo/redo links.
  struct UndoableObjectNode {
    UndoableObjectNode(StorablePtr object, int level) : object(std::move(object)), level(level) {}
    const StorablePtr object;
    int level;
    UndoableObjectNode* undoObject = nullptr;
    UndoableObjectNode* redoObject = nullptr;
    bool marked = false;  // used by the sweep
  };

  struct KeyLess {
    bool operator()(const StorablePtr& a, const StorablePtr& b) const {
      return a->compareTo(*b) < 0;
    }
  };
  using ObjectMap = std::map<StorablePtr, UndoableObjectNode*, KeyLess>;

  /// Iterator over the stored objects, robust against modifications of the map.
  class ReadIterator {
   private:
    friend class UndoableObjects;
    std::optional<StorablePtr> lastKey;
    /// Port only: map position of lastKey, valid while no map entry was erased (eraseCount_
    /// unchanged); otherwise the next position is searched from lastKey as before.
    ObjectMap::const_iterator pos;
    int64_t eraseStamp = -1;
  };

  UndoableObjects() = default;
  UndoableObjects(const UndoableObjects&) = delete;
  UndoableObjects& operator=(const UndoableObjects&) = delete;

  int64_t getVersion() const { return version_; }
  int64_t getContentVersion() const { return contentVersion_; }
  void noteContentChange() { ++contentVersion_; }

  /// Starts reading the objects in compareTo order.
  ReadIterator startReadObject() const { return {}; }
  /// Next object visible at the current undo level; nullptr at the end.
  StorablePtr readObject(ReadIterator& it) const;

  void insert(const StorablePtr& object);
  /// Removes object; false if it was not found.
  bool remove(const StorablePtr& object) { return deleteObject(object); }
  bool deleteObject(const StorablePtr& object);

  /// Makes the current state restorable by undo.
  void generateSnapshot();

  /// Restores the situation before the last snapshot. Cancelled and restored objects are
  /// appended to the given lists if not null. False if no snapshot exists.
  bool undo(ObjectList* cancelledObjects, ObjectList* restoredObjects);

  /// Restores the situation before the last undo. False if no undo was done.
  bool redo(ObjectList* cancelledObjects, ObjectList* restoredObjects);

  /// Objects changed since the last snapshot: their old (before) and new (after) versions.
  bool changesSinceSnapshot(ObjectList& before, ObjectList& after) const;

  /// Removes the top snapshot from the undo stack, merging its changes into the previous one.
  bool popSnapshot();

  /// Saves the current state of object for undo (call before modifying it).
  void saveForUndo(const StorablePtr& object);

  size_t objectCount() const { return objects_.size(); }

 private:
  UndoableObjectNode* newNode(StorablePtr object, int level);
  void disableRedo();
  /// Frees nodes that are no longer reachable (Java garbage collection).
  void collectGarbage(bool force = false);

  ObjectMap objects_;
  std::vector<std::vector<UndoableObjectNode*>> deletedObjectsStack_;
  int stackLevel_ = 0;
  bool redoPossible_ = false;
  int64_t version_ = 0;
  int64_t contentVersion_ = 0;
  /// Number of map erasures (invalidates the positions kept by ReadIterator).
  int64_t eraseCount_ = 0;

  std::vector<std::unique_ptr<UndoableObjectNode>> arena_;
  size_t arenaSizeAfterLastSweep_ = 0;
};

}  // namespace freerouting::datastructures
