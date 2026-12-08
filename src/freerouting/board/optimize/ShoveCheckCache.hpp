#pragma once
// Port of app.freerouting.board.optimize.ShoveCheckCache
//
// Java keeps one cache per thread (ThreadLocal) and remembers its board by WeakReference. The
// port uses thread_local and identifies the board by RoutingBoard::instanceSerial(), so a new
// board allocated at the address of a destroyed one never reuses stale entries. The entry map
// is only used for lookups, so an unordered_map does not affect determinism.

#include "freerouting/board/model/structure/ShapeEntrySide.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <cstdint>
#include <unordered_map>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::board::optimize {

/// Memoizes the results of TraceShover.check for identical queries on an unchanged board.
class ShoveCheckCache {
 public:
  static constexpr int MAX_ENTRIES = 1 << 16;
  static constexpr int MAX_LINES = 8;

  class Key {
   public:
    Key(const geometry::planar::TileShape& shape, const model::structure::ShapeEntrySide* fromSide,
        const geometry::planar::Direction* dir, int layer, const std::vector<int>* nets,
        int clearanceClass, int depth, int viaDepth, int springOverDepth, bool timed);

    bool operator==(const Key& o) const;
    int hashCode() const { return hash_; }

   private:
    int kind_;
    int lineCount_;
    std::vector<int> coords_;
    int sideNo_;
    int64_t sideX_;
    int64_t sideY_;
    bool sideHasPoint_;
    int dirX_;
    int dirY_;
    int netCount_;
    int net0_;
    int net1_;
    int layer_;
    int clearanceClass_;
    int depth_;
    int viaDepth_;
    int springOverDepth_;
    bool timed_;
    int hash_;
  };

  struct Entry {
    bool result;
    int ids;
    bool wroteObstacle;
    int obstacle;
    bool wroteLayer;
    int layer;
  };

  /// The cache of the calling thread.
  static ShoveCheckCache& forThread();

  int64_t getHits() const { return hits_; }
  int64_t getMisses() const { return misses_; }
  void countHit() { hits_++; }
  void countMiss() { misses_++; }

  /// nullptr if there is no entry for key.
  const Entry* tryGet(facade::RoutingBoard& board, int64_t contentStamp, const Key& key);
  void put(facade::RoutingBoard& board, int64_t contentStamp, const Key& key, const Entry& entry);

  static int obstacleIndex(facade::RoutingBoard& board, model::items::Item* obstacle);
  static bool supported(const geometry::planar::TileShape& shape,
                        const geometry::planar::Direction* dir, const std::vector<int>* nets);

 private:
  struct KeyHash {
    size_t operator()(const Key& key) const { return static_cast<size_t>(static_cast<uint32_t>(key.hashCode())); }
  };

  void reset(facade::RoutingBoard& board, int64_t contentStamp);

  std::unordered_map<Key, Entry, KeyHash> entries_;
  uint64_t ownerSerial_ = 0;
  int64_t stamp_ = INT64_MIN;
  int64_t hits_ = 0;
  int64_t misses_ = 0;
};

}  // namespace freerouting::board::optimize
