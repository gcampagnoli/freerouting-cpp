#pragma once
// Port of app.freerouting.drc.NetRoutingLedger

#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
class ConductionArea;
}  // namespace freerouting::board::model::items

namespace freerouting::drc {

/// Incrementally maintained count of incomplete connections per net.
class NetRoutingLedger {
 public:
  struct Counts {
    std::vector<int> incompleteByNet;
    int incompleteTotal;
    int maximumConnections;
  };

  explicit NetRoutingLedger(board::facade::BasicBoard* board) : board_(board) {}

  void invalidate();
  void noteInserted(board::model::items::Item& item);
  void noteRemoved(board::model::items::Item& item);
  int incompleteCount();
  int maximumConnections();
  int incompleteCount(int netNumber);
  /// nullopt if not built (Java null).
  std::optional<Counts> counts();
  void seed(const std::optional<Counts>& counts);
  std::set<int> incompleteNetNumbers();

 private:
  using Item = board::model::items::Item;
  void ensureBuilt();
  int buildItemLists();
  void flushDirty();
  int countNet(int netNumber);
  int countMaximumConnections();
  void addItem(Item& item);
  void removeItem(Item& item);
  void addItemToLists(Item& item);
  void markNets(Item& item);

  board::facade::BasicBoard* board_;
  std::vector<board::model::items::ConductionArea*> conductionAreas_;
  bool built_ = false;
  std::vector<std::vector<Item*>> itemsByNet_;
  std::vector<int> incompleteByNet_;
  int incompleteTotal_ = 0;
  int maximumConnections_ = 0;
  std::set<int> dirtyNets_;
  std::map<const Item*, std::vector<int>> itemNets_;
  std::recursive_mutex mutex_;
};

}  // namespace freerouting::drc
