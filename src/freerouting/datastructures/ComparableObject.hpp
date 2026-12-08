#pragma once
// Replacement for Java Comparable<Object>, shared by ShapeTree::Storable and
// UndoableObjects::Storable so that one class (a board item) implements a single compareTo.

namespace freerouting::datastructures {

class ComparableObject {
 public:
  virtual ~ComparableObject() = default;
  /// Negative, zero or positive as this object is less than, equal to or greater than other.
  virtual int compareTo(const ComparableObject& other) const = 0;
};

/// Strict weak ordering by compareTo, for std::set / std::map of pointers (Java TreeSet with
/// natural ordering).
struct ComparableLess {
  bool operator()(const ComparableObject* a, const ComparableObject* b) const {
    return a->compareTo(*b) < 0;
  }
};

}  // namespace freerouting::datastructures
