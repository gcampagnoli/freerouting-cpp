#pragma once
// Port of app.freerouting.board.state.BoardObservers and BoardObserverAdaptor

#include "freerouting/datastructures/Observers.hpp"

namespace freerouting::board::model::items {
class Item;
}
namespace freerouting::board::model::structure {
class Component;
}

namespace freerouting::board::state {

/// Observers of board items (and component moves).
class BoardObservers : public datastructures::Observers<model::items::Item> {
 public:
  /// Enable the observers to synchronise the moved component.
  virtual void notifyMoved(const model::structure::Component& component) = 0;
};

/// Empty adaptor implementing BoardObservers.
class BoardObserverAdaptor : public BoardObservers {
 public:
  void notifyDeleted(const model::items::Item&) override {}
  void notifyChanged(const model::items::Item&) override {}
  void notifyNew(const model::items::Item&) override {}
  void notifyMoved(const model::structure::Component&) override {}
  void activate() override { active_ = true; }
  void deactivate() override { active_ = false; }
  bool isActive() const override { return active_; }

 private:
  bool active_ = false;
};

}  // namespace freerouting::board::state
