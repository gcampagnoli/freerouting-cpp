#pragma once
// Port of app.freerouting.autoroute.BoardHistory (with its private BoardHistoryEntry).
//
// Java stores each board serialized and deserializes it on restore; the C++ entry keeps a
// deserialized copy (RoutingBoard::deserializedCopy) and restores a new copy of it, so restored
// boards are independent of the history like in Java. The Java synchronized methods and the
// read/write lock become one recursive mutex.

#include "freerouting/settings/RouterSettings.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::drc {
class ClearanceBaseline;
}

namespace freerouting::autoroute {

class BoardHistory {
 public:
  static constexpr int MAX_HISTORY_SIZE = 30;

  explicit BoardHistory(std::shared_ptr<const settings::RouterSettings> routerSettings,
                        int maxHistorySize = MAX_HISTORY_SIZE);

  void add(board::facade::RoutingBoard& board);
  void clear();
  bool contains(board::facade::RoutingBoard& board);
  void remove(board::facade::RoutingBoard& board);
  float getMaxScore();
  /// nullptr (Java null) if every entry was restored more than maxAllowedRestoreCount times.
  std::shared_ptr<board::facade::RoutingBoard> restoreBoard(int maxAllowedRestoreCount);
  std::shared_ptr<board::facade::RoutingBoard> restoreBestBoard() { return restoreBoard(0); }
  int size();
  /// 1-based rank in the current entry order; -1 if not contained.
  int getRank(board::facade::RoutingBoard& board);

 private:
  struct Entry {
    std::shared_ptr<board::facade::RoutingBoard> board;
    std::string hash;
    float score;
    std::shared_ptr<drc::ClearanceBaseline> clearanceBaseline;
    int restoreCount = 0;
  };

  Entry makeEntry(board::facade::RoutingBoard& board);
  bool containsHash(const std::string& hash) const;

  const int maxHistorySize_;
  std::vector<Entry> boards_;
  std::shared_ptr<const settings::RouterSettings> routerSettings_;
  std::recursive_mutex mutex_;
};

}  // namespace freerouting::autoroute
