// Port of app.freerouting.board.optimize.ShoveCheckCache

#include "freerouting/FastCast.hpp"
#include "freerouting/board/optimize/ShoveCheckCache.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"

#include <bit>
#include <climits>
#include <cstdlib>

namespace freerouting::board::optimize {

using namespace geometry::planar;

namespace {

int64_t gcd(int64_t a, int64_t b) {
  while (b != 0) {
    int64_t t = b;
    b = a % b;
    a = t;
  }
  return a;
}

std::pair<int, int> primitive(int x, int y) {
  int g = static_cast<int>(gcd(std::llabs(static_cast<int64_t>(x)), std::llabs(static_cast<int64_t>(y))));
  if (g == 0) return {0, 0};
  return {x / g, y / g};
}

/// Java Double.doubleToLongBits (canonical NaN).
int64_t doubleToLongBits(double value) {
  if (value != value) return 0x7ff8000000000000LL;
  return std::bit_cast<int64_t>(value);
}

int longHashCode(int64_t value) {
  return static_cast<int>(static_cast<uint32_t>(static_cast<uint64_t>(value) ^ (static_cast<uint64_t>(value) >> 32)));
}

int arraysHashCode(const std::vector<int>& a) {
  int result = 1;
  for (int element : a) result = 31 * result + element;
  return result;
}

bool integerSimplex(const TileShape& shape) {
  auto* s = fastCast<const Simplex>(&shape);
  if (s == nullptr) return false;
  int n = s->borderLineCount();
  // Line end points are always IntPoints in the port.
  return n != 0 && n <= ShoveCheckCache::MAX_LINES;
}

}  // namespace

ShoveCheckCache::Key::Key(const TileShape& shape, const model::structure::ShapeEntrySide* fromSide,
                          const Direction* dir, int layer, const std::vector<int>* nets,
                          int clearanceClass, int depth, int viaDepth, int springOverDepth,
                          bool timed) {
  if (auto* o = fastCast<const IntOctagon>(&shape)) {
    kind_ = 1;
    lineCount_ = 0;
    coords_ = {o->leftX,
               o->bottomY,
               o->rightX,
               o->topY,
               o->upperLeftDiagonalX,
               o->lowerRightDiagonalX,
               o->lowerLeftDiagonalX,
               o->upperRightDiagonalX};
  } else if (auto* b = fastCast<const IntBox>(&shape)) {
    kind_ = 2;
    lineCount_ = 0;
    coords_ = {b->ll->x, b->ll->y, b->ur->x, b->ur->y};
  } else {
    const auto& x = dynamic_cast<const Simplex&>(shape);
    kind_ = 3;
    lineCount_ = x.borderLineCount();
    coords_.resize(static_cast<size_t>(4 * lineCount_));
    for (int i = 0; i < lineCount_; i++) {
      LinePtr line = x.borderLine(i);
      coords_[static_cast<size_t>(4 * i)] = line->a->x;
      coords_[static_cast<size_t>(4 * i + 1)] = line->a->y;
      coords_[static_cast<size_t>(4 * i + 2)] = line->b->x;
      coords_[static_cast<size_t>(4 * i + 3)] = line->b->y;
    }
  }
  if (fromSide == nullptr) {
    sideNo_ = INT_MIN;
    sideX_ = 0;
    sideY_ = 0;
    sideHasPoint_ = false;
  } else {
    sideNo_ = fromSide->no;
    sideHasPoint_ = fromSide->borderIntersection.has_value();
    sideX_ = sideHasPoint_ ? doubleToLongBits(fromSide->borderIntersection->x) : 0;
    sideY_ = sideHasPoint_ ? doubleToLongBits(fromSide->borderIntersection->y) : 0;
  }
  if (auto* d = dynamic_cast<const IntDirection*>(dir)) {
    auto [px, py] = primitive(d->x, d->y);
    dirX_ = px;
    dirY_ = py;
  } else {
    dirX_ = 0;
    dirY_ = 0;
  }
  netCount_ = nets == nullptr ? 0 : static_cast<int>(nets->size());
  net0_ = (nets != nullptr && !nets->empty()) ? (*nets)[0] : 0;
  net1_ = (nets != nullptr && nets->size() > 1) ? (*nets)[1] : 0;
  layer_ = layer;
  clearanceClass_ = clearanceClass;
  depth_ = depth;
  viaDepth_ = viaDepth;
  springOverDepth_ = springOverDepth;
  timed_ = timed;
  int h = 17;
  h = 31 * h + kind_;
  h = 31 * h + lineCount_;
  h = 31 * h + arraysHashCode(coords_);
  h = 31 * h + sideNo_;
  h = 31 * h + longHashCode(sideX_);
  h = 31 * h + longHashCode(sideY_);
  h = 31 * h + (sideHasPoint_ ? 1 : 0);
  h = 31 * h + dirX_;
  h = 31 * h + dirY_;
  h = 31 * h + netCount_;
  h = 31 * h + net0_;
  h = 31 * h + net1_;
  h = 31 * h + layer_;
  h = 31 * h + clearanceClass_;
  h = 31 * h + depth_;
  h = 31 * h + viaDepth_;
  h = 31 * h + springOverDepth_;
  h = 31 * h + (timed_ ? 1 : 0);
  hash_ = h;
}

bool ShoveCheckCache::Key::operator==(const Key& o) const {
  return hash_ == o.hash_ && kind_ == o.kind_ && lineCount_ == o.lineCount_ &&
         coords_ == o.coords_ && sideNo_ == o.sideNo_ && sideX_ == o.sideX_ &&
         sideY_ == o.sideY_ && sideHasPoint_ == o.sideHasPoint_ && dirX_ == o.dirX_ &&
         dirY_ == o.dirY_ && netCount_ == o.netCount_ && net0_ == o.net0_ && net1_ == o.net1_ &&
         layer_ == o.layer_ && clearanceClass_ == o.clearanceClass_ && depth_ == o.depth_ &&
         viaDepth_ == o.viaDepth_ && springOverDepth_ == o.springOverDepth_ && timed_ == o.timed_;
}

ShoveCheckCache& ShoveCheckCache::forThread() {
  thread_local ShoveCheckCache current;
  return current;
}

const ShoveCheckCache::Entry* ShoveCheckCache::tryGet(facade::RoutingBoard& board,
                                                      int64_t contentStamp, const Key& key) {
  reset(board, contentStamp);
  auto it = entries_.find(key);
  return it == entries_.end() ? nullptr : &it->second;
}

void ShoveCheckCache::put(facade::RoutingBoard& board, int64_t contentStamp, const Key& key,
                          const Entry& entry) {
  reset(board, contentStamp);
  if (static_cast<int>(entries_.size()) >= MAX_ENTRIES) {
    entries_.clear();
    board.getShoveCacheObstacles().clear();
    return;
  }
  entries_.insert_or_assign(key, entry);
}

int ShoveCheckCache::obstacleIndex(facade::RoutingBoard& board, model::items::Item* obstacle) {
  std::vector<model::items::Item*>& table = board.getShoveCacheObstacles();
  int index = static_cast<int>(table.size()) - 1;
  if (index >= 0 && table[static_cast<size_t>(index)] == obstacle) return index;
  table.push_back(obstacle);
  return static_cast<int>(table.size()) - 1;
}

void ShoveCheckCache::reset(facade::RoutingBoard& board, int64_t contentStamp) {
  if (contentStamp == stamp_ && ownerSerial_ == board.instanceSerial()) return;
  if (!entries_.empty()) entries_.clear();
  board.getShoveCacheObstacles().clear();
  stamp_ = contentStamp;
  ownerSerial_ = board.instanceSerial();
}

bool ShoveCheckCache::supported(const TileShape& shape, const Direction* dir,
                                const std::vector<int>* nets) {
  return (fastCast<const IntOctagon>(&shape) != nullptr ||
          fastCast<const IntBox>(&shape) != nullptr || integerSimplex(shape)) &&
         (dir == nullptr || dynamic_cast<const IntDirection*>(dir) != nullptr) &&
         (nets == nullptr || nets->size() <= 2);
}

}  // namespace freerouting::board::optimize
