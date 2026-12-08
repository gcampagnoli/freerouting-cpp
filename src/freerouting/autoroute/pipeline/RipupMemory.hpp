#pragma once
// Port of app.freerouting.autoroute.pipeline.RipupMemory (anti-oscillation memory of which nets
// ripped which). Java TreeMap / TreeSet become std::map / std::set.

#include "freerouting/board/model/items/Item.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <set>

namespace freerouting::autoroute::pipeline {

class RipupMemory {
 public:
  static constexpr int MAX_FAILURES_WHILE_KEPT_AWAY = 2;

  enum class Outcome { NONE, RESOLVED, FLIPPED, RETIRED };

  struct Entry {
    Entry(int keptFromNet, int keptAwayNet, int pass, bool flipped)
        : keptFromNet(keptFromNet), keptAwayNet(keptAwayNet), firstPass(pass), flipped(flipped), lastPass(pass) {}
    int keptFromNet;
    int keptAwayNet;
    int firstPass;
    bool flipped;
    int lastPass;
    int ripupCount = 0;
    int failuresWhileKeptAway = 0;
    int lastFailurePass = -1;
  };

  template <class Collection>
  std::set<int> recordRipup(int ripperNet, const Collection& rippedItems, int pass) {
    std::set<int> rippedNets;
    for (board::model::items::Item* item : rippedItems) {
      for (int i = 0; i < item->netCount(); i++) rippedNets.insert(item->getNetNumber(i));
    }
    return recordRipupOfNets(ripperNet, rippedNets, pass);
  }
  std::set<int> recordRipupOfNets(int ripperNet, const std::set<int>& rippedNets, int pass);
  std::set<int> netsNotToRip(int net) const;
  bool isKeptAway(int net) const;
  Outcome recordOutcome(int net, int keptFromNet, bool routed, int pass);
  bool isRetired(int netA, int netB) const { return retiredPairs_.count(pairKey(netA, netB)) > 0; }
  int activeCount() const;

 private:
  void remove(int keptAwayNet, int keptFromNet);
  static int64_t pairKey(int netA, int netB);

  std::map<int, std::map<int, Entry>> active_;
  std::map<int, std::map<int, int>> seen_;
  std::set<int64_t> flippedPairs_;
  std::set<int64_t> retiredPairs_;
};

}  // namespace freerouting::autoroute::pipeline
