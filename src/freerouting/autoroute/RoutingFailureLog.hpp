#pragma once
// Port of app.freerouting.autoroute.RoutingFailureLog.
//
// ItemFailureInfo keeps the item id, net number and simple class name instead of the Item
// reference (items may be deleted or the board replaced by a copy while the log lives on).
// The Java ConcurrentHashMaps become ordered maps guarded by one mutex; getAllNetFailureCounts
// therefore iterates in net name order (Java: hash order, used only for reports).

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/FailureReason.hpp"

#include <map>
#include <mutex>
#include <optional>
#include <string>

namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::autoroute {

/// Java item.getClass().getSimpleName() (e.g. "Pin", "PolylineTrace").
std::string simpleClassName(const board::model::items::Item& item);

class RoutingFailureLog {
 public:
  using FailureType = FailureReason::FailureType;

  class ItemFailureInfo {
   public:
    explicit ItemFailureInfo(const board::model::items::Item& item);

    int itemId;
    std::string itemClassName;
    int netNumber;
    int failureCount = 0;
    std::optional<AutorouteAttemptState> lastFailureState;
    std::string lastFailureReason;
    std::optional<FailureReason> failureReason;
    long long lastAttemptPass = 0;
    long long lastFailureReasonPass = 0;
    long long lastFailureSequence = 0;
    std::optional<std::string> lastFailureReasonNetName;

    void recordFailure(long long passNo, AutorouteAttemptState state, const std::string* reason,
                       const FailureReason* failureReason, long long sequence, const std::string* netName);
    void clearFailureReason() { clearFailureReasonForNet(nullptr); }
    void clearFailureReasonForNet(const std::string* netName);
    bool matchesNet(const std::string* netName) const;
    std::string toString() const;
  };

  RoutingFailureLog() = default;
  RoutingFailureLog(const RoutingFailureLog& other);
  RoutingFailureLog& operator=(const RoutingFailureLog&) = delete;

  /// item, reason, failureReason and netName may be null (Java null).
  void recordFailure(const board::model::items::Item* item, int passNo, AutorouteAttemptState state,
                     const std::string* reason, const FailureReason* failureReason, const std::string* netName);
  void recordFailure(const board::model::items::Item* item, int passNo, AutorouteAttemptState state,
                     const std::string& reason) {
    recordFailure(item, passNo, state, &reason, nullptr, nullptr);
  }
  void recordNetFailure(const std::string* netName, const FailureReason* reason);
  void recordSuccess(const board::model::items::Item* item) { recordSuccess(item, nullptr); }
  void recordSuccess(const board::model::items::Item* item, const std::string* netName);

  std::map<std::string, FailureReason> getNetFailureReasons() const;
  std::map<FailureType, int> getNetFailureCounts(const std::string* netName) const;
  std::map<std::string, std::map<FailureType, int>> getAllNetFailureCounts() const;
  std::optional<FailureReason> getItemFailureReason(const board::model::items::Item* item) const;
  std::optional<FailureReason> getItemFailureReason(int itemId) const;
  std::optional<FailureReason> resolveItemFailureReason(const board::model::items::Item* fromItem,
                                                        const board::model::items::Item* toItem,
                                                        const std::string* netName = nullptr) const;
  std::optional<FailureReason> resolveConnectionFailureReason(const board::model::items::Item* fromItem,
                                                              const board::model::items::Item* toItem,
                                                              const std::string* netName) const;
  int getFailureCount(const board::model::items::Item* item) const;
  void clear();

 private:
  void recordNetFailureInternal(const std::string* netName, const FailureReason* reason);

  mutable std::mutex mutex_;
  std::map<int, ItemFailureInfo> failures_;
  std::map<std::string, FailureReason> netFailureReasons_;
  std::map<std::string, std::map<FailureType, int>> netFailureCounts_;
  long long failureSequence_ = 0;
};

}  // namespace freerouting::autoroute
