#include "freerouting/autoroute/RoutingFailureLog.hpp"

#include "freerouting/board/model/items/Item.hpp"

#include <cctype>
#include <climits>
#include <typeinfo>

namespace freerouting::autoroute {

using board::model::items::Item;

/// Java getClass().getSimpleName() from the demangled C++ type name.
std::string simpleClassName(const Item& item) {
  std::string name = typeid(item).name();
  // GCC mangling: N<len>name...E or <len>name; take the last length-prefixed component.
  std::string result;
  size_t i = 0;
  while (i < name.size()) {
    if (std::isdigit(static_cast<unsigned char>(name[i]))) {
      size_t len = 0;
      while (i < name.size() && std::isdigit(static_cast<unsigned char>(name[i]))) {
        len = len * 10 + static_cast<size_t>(name[i] - '0');
        i++;
      }
      result = name.substr(i, len);
      i += len;
    } else {
      i++;
    }
  }
  return result.empty() ? name : result;
}

RoutingFailureLog::ItemFailureInfo::ItemFailureInfo(const Item& item)
    : itemId(item.getId()),
      itemClassName(simpleClassName(item)),
      netNumber(item.netCount() > 0 ? item.getNetNumber(0) : -1) {}

void RoutingFailureLog::ItemFailureInfo::recordFailure(long long passNo, AutorouteAttemptState state,
                                                       const std::string* reason, const FailureReason* failureReasonArg,
                                                       long long sequence, const std::string* netName) {
  failureCount++;
  lastAttemptPass = passNo;
  lastFailureState = state;
  lastFailureReason = reason != nullptr ? *reason : "";
  if (failureReasonArg != nullptr) {
    failureReason = *failureReasonArg;
    lastFailureReasonPass = passNo;
    lastFailureSequence = sequence;
    lastFailureReasonNetName = netName != nullptr ? std::optional<std::string>(*netName) : std::nullopt;
  }
}

void RoutingFailureLog::ItemFailureInfo::clearFailureReasonForNet(const std::string* netName) {
  if (netName != nullptr && lastFailureReasonNetName && *lastFailureReasonNetName != *netName) {
    return;
  }
  failureReason.reset();
  lastFailureState.reset();
  lastFailureReason = "";
  lastFailureReasonPass = 0;
  lastFailureSequence = 0;
  lastFailureReasonNetName.reset();
}

bool RoutingFailureLog::ItemFailureInfo::matchesNet(const std::string* netName) const {
  return netName == nullptr || !lastFailureReasonNetName || *lastFailureReasonNetName == *netName;
}

std::string RoutingFailureLog::ItemFailureInfo::toString() const {
  return itemClassName + " (net #" + std::to_string(netNumber) + ", " + std::to_string(failureCount) + " failures)";
}

RoutingFailureLog::RoutingFailureLog(const RoutingFailureLog& other) {
  std::lock_guard<std::mutex> lock(other.mutex_);
  failures_ = other.failures_;
  netFailureReasons_ = other.netFailureReasons_;
  netFailureCounts_ = other.netFailureCounts_;
  failureSequence_ = other.failureSequence_;
}

void RoutingFailureLog::recordFailure(const Item* item, int passNo, AutorouteAttemptState state,
                                      const std::string* reason, const FailureReason* failureReason,
                                      const std::string* netName) {
  std::lock_guard<std::mutex> lock(mutex_);
  long long sequence = failureReason != nullptr ? ++failureSequence_ : 0;
  if (item != nullptr) {
    auto it = failures_.find(item->getId());
    if (it == failures_.end()) {
      it = failures_.emplace(item->getId(), ItemFailureInfo(*item)).first;
    }
    it->second.recordFailure(passNo, state, reason, failureReason, sequence, netName);
  }
  recordNetFailureInternal(netName, failureReason);
}

void RoutingFailureLog::recordNetFailure(const std::string* netName, const FailureReason* reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  recordNetFailureInternal(netName, reason);
}

void RoutingFailureLog::recordSuccess(const Item* item, const std::string* netName) {
  if (item == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = failures_.find(item->getId());
  if (it != failures_.end()) {
    it->second.clearFailureReasonForNet(netName);
  }
}

std::map<std::string, FailureReason> RoutingFailureLog::getNetFailureReasons() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return netFailureReasons_;
}

std::map<RoutingFailureLog::FailureType, int> RoutingFailureLog::getNetFailureCounts(const std::string* netName) const {
  if (netName == nullptr) {
    return {};
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = netFailureCounts_.find(*netName);
  return it != netFailureCounts_.end() ? it->second : std::map<FailureType, int>{};
}

std::map<std::string, std::map<RoutingFailureLog::FailureType, int>> RoutingFailureLog::getAllNetFailureCounts() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, std::map<FailureType, int>> snapshot;
  for (const auto& [name, counts] : netFailureCounts_) {
    if (!counts.empty()) {
      snapshot.emplace(name, counts);
    }
  }
  return snapshot;
}

std::optional<FailureReason> RoutingFailureLog::getItemFailureReason(const Item* item) const {
  if (item == nullptr) {
    return std::nullopt;
  }
  return getItemFailureReason(item->getId());
}

std::optional<FailureReason> RoutingFailureLog::getItemFailureReason(int itemId) const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = failures_.find(itemId);
  return it != failures_.end() ? it->second.failureReason : std::nullopt;
}

std::optional<FailureReason> RoutingFailureLog::resolveItemFailureReason(const Item* fromItem, const Item* toItem,
                                                                         const std::string* netName) const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto lookup = [this](const Item* item) -> const ItemFailureInfo* {
    if (item == nullptr) return nullptr;
    auto it = failures_.find(item->getId());
    return it != failures_.end() ? &it->second : nullptr;
  };
  const ItemFailureInfo* fromInfo = lookup(fromItem);
  const ItemFailureInfo* toInfo = lookup(toItem);
  std::optional<FailureReason> fromReason;
  long long fromPass = LLONG_MIN;
  long long fromSeq = LLONG_MIN;
  if (fromInfo != nullptr && fromInfo->matchesNet(netName) && fromInfo->failureReason) {
    fromReason = fromInfo->failureReason;
    fromPass = fromInfo->lastFailureReasonPass > 0 ? fromInfo->lastFailureReasonPass : fromInfo->lastAttemptPass;
    fromSeq = fromInfo->lastFailureSequence;
  }
  std::optional<FailureReason> toReason;
  long long toPass = LLONG_MIN;
  long long toSeq = LLONG_MIN;
  if (toInfo != nullptr && toInfo->matchesNet(netName) && toInfo->failureReason) {
    toReason = toInfo->failureReason;
    toPass = toInfo->lastFailureReasonPass > 0 ? toInfo->lastFailureReasonPass : toInfo->lastAttemptPass;
    toSeq = toInfo->lastFailureSequence;
  }
  if (fromReason && toReason) {
    if (toPass > fromPass || (toPass == fromPass && toSeq > fromSeq)) {
      return toReason;
    }
    return fromReason;
  }
  return fromReason ? fromReason : toReason;
}

std::optional<FailureReason> RoutingFailureLog::resolveConnectionFailureReason(const Item* fromItem,
                                                                               const Item* toItem,
                                                                               const std::string* netName) const {
  std::optional<FailureReason> itemReason = resolveItemFailureReason(fromItem, toItem, netName);
  if (itemReason) {
    return itemReason;
  }
  if (netName == nullptr) {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = netFailureReasons_.find(*netName);
  return it != netFailureReasons_.end() ? std::optional<FailureReason>(it->second) : std::nullopt;
}

int RoutingFailureLog::getFailureCount(const Item* item) const {
  if (item == nullptr) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = failures_.find(item->getId());
  return it != failures_.end() ? it->second.failureCount : 0;
}

void RoutingFailureLog::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  failures_.clear();
  netFailureReasons_.clear();
  netFailureCounts_.clear();
  failureSequence_ = 0;
}

void RoutingFailureLog::recordNetFailureInternal(const std::string* netName, const FailureReason* reason) {
  if (netName == nullptr || reason == nullptr) {
    return;
  }
  netFailureReasons_.insert_or_assign(*netName, *reason);
  netFailureCounts_[*netName][reason->type]++;
}

}  // namespace freerouting::autoroute
