#pragma once
// Port of app.freerouting.datastructures.Observers

namespace freerouting::datastructures {

/// Interface to observe changes on objects for synchronisation purposes.
template <class T>
class Observers {
 public:
  virtual ~Observers() = default;

  /// Tell the observers the deletion of object.
  virtual void notifyDeleted(const T& object) = 0;
  /// Notify the observers that object was changed.
  virtual void notifyChanged(const T& object) = 0;
  /// Notify the observers that object was created.
  virtual void notifyNew(const T& object) = 0;
  /// Enable the observers to synchronise the moved component.
  virtual void activate() = 0;
  /// Disable the observers.
  virtual void deactivate() = 0;
  /// Returns if the observer is activated.
  virtual bool isActive() const = 0;
};

}  // namespace freerouting::datastructures
