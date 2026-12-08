#include "freerouting/autoroute/pipeline/RipupMemory.hpp"

#include <algorithm>

namespace freerouting::autoroute::pipeline {

std::set<int> RipupMemory::recordRipupOfNets(int ripperNet, const std::set<int>& rippedNets, int pass) {
  std::set<int> started;
  for (int rippedNet : rippedNets) {
    if (rippedNet == ripperNet || rippedNet <= 0) {
      continue;
    }
    int64_t pair = pairKey(ripperNet, rippedNet);
    if (retiredPairs_.count(pair) > 0 || flippedPairs_.count(pair) > 0) {
      continue;
    }
    std::map<int, int>& byRipped = seen_[ripperNet];
    auto previous = byRipped.find(rippedNet);
    std::optional<int> previousPass;
    if (previous != byRipped.end()) previousPass = previous->second;
    byRipped[rippedNet] = pass;
    Entry* entry = nullptr;
    auto activeIt = active_.find(rippedNet);
    if (activeIt != active_.end()) {
      auto entryIt = activeIt->second.find(ripperNet);
      if (entryIt != activeIt->second.end()) entry = &entryIt->second;
    }
    if (entry == nullptr) {
      if (!previousPass || *previousPass == pass) {
        continue;
      }
      entry = &active_[rippedNet].insert_or_assign(ripperNet, Entry(ripperNet, rippedNet, pass, false)).first->second;
      started.insert(rippedNet);
    }
    entry->lastPass = pass;
    entry->ripupCount++;
  }
  return started;
}

std::set<int> RipupMemory::netsNotToRip(int net) const {
  std::set<int> result;
  auto it = active_.find(net);
  if (it != active_.end()) {
    for (const auto& [keptFrom, entry] : it->second) result.insert(keptFrom);
  }
  return result;
}

bool RipupMemory::isKeptAway(int net) const {
  auto it = active_.find(net);
  return it != active_.end() && !it->second.empty();
}

RipupMemory::Outcome RipupMemory::recordOutcome(int net, int keptFromNet, bool routed, int pass) {
  auto activeIt = active_.find(net);
  if (activeIt == active_.end()) return Outcome::NONE;
  auto entryIt = activeIt->second.find(keptFromNet);
  if (entryIt == activeIt->second.end()) return Outcome::NONE;
  if (routed) {
    remove(net, keptFromNet);
    return Outcome::RESOLVED;
  }
  Entry& entry = entryIt->second;
  if (entry.lastFailurePass == pass) {
    return Outcome::NONE;
  }
  entry.lastFailurePass = pass;
  entry.failuresWhileKeptAway++;
  if (entry.failuresWhileKeptAway < MAX_FAILURES_WHILE_KEPT_AWAY) {
    return Outcome::NONE;
  }
  bool flipped = entry.flipped;
  remove(net, keptFromNet);
  int64_t pair = pairKey(net, keptFromNet);
  if (flipped) {
    retiredPairs_.insert(pair);
    return Outcome::RETIRED;
  }
  flippedPairs_.insert(pair);
  active_[keptFromNet].insert_or_assign(net, Entry(net, keptFromNet, pass, true));
  return Outcome::FLIPPED;
}

int RipupMemory::activeCount() const {
  int count = 0;
  for (const auto& [net, byKeptFrom] : active_) count += static_cast<int>(byKeptFrom.size());
  return count;
}

void RipupMemory::remove(int keptAwayNet, int keptFromNet) {
  auto it = active_.find(keptAwayNet);
  if (it == active_.end()) return;
  it->second.erase(keptFromNet);
  if (it->second.empty()) active_.erase(it);
}

int64_t RipupMemory::pairKey(int netA, int netB) {
  int low = std::min(netA, netB);
  int high = std::max(netA, netB);
  return static_cast<int64_t>((static_cast<uint64_t>(static_cast<uint32_t>(low)) << 32) |
                              static_cast<uint64_t>(static_cast<uint32_t>(high)));
}

}  // namespace freerouting::autoroute::pipeline
