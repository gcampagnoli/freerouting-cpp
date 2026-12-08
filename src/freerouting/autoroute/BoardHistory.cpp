#include "freerouting/autoroute/BoardHistory.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"

#include <algorithm>
#include <climits>

namespace freerouting::autoroute {

using board::facade::RoutingBoard;

BoardHistory::BoardHistory(std::shared_ptr<const settings::RouterSettings> routerSettings, int maxHistorySize)
    : maxHistorySize_(maxHistorySize), routerSettings_(std::move(routerSettings)) {}

BoardHistory::Entry BoardHistory::makeEntry(RoutingBoard& board) {
  Entry entry;
  entry.board = board.deserializedCopy();
  entry.hash = board.getHash();
  entry.score = core::scoring::BoardStatistics(board).getRouterScore(routerSettings_.get());
  entry.clearanceBaseline = board.clearanceBaseline;
  return entry;
}

void BoardHistory::add(RoutingBoard& board) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (contains(board)) {
    return;
  }
  if (static_cast<int>(boards_.size()) >= maxHistorySize_) {
    float newScore = core::scoring::BoardStatistics(board).getRouterScore(routerSettings_.get());
    size_t worstIndex = 0;
    float worstScore = boards_[0].score;
    for (size_t i = 1; i < boards_.size(); i++) {
      if (boards_[i].score < worstScore) {
        worstScore = boards_[i].score;
        worstIndex = i;
      }
    }
    if (newScore <= worstScore) {
      return;
    }
    boards_.erase(boards_.begin() + static_cast<std::ptrdiff_t>(worstIndex));
  }
  boards_.push_back(makeEntry(board));
}

void BoardHistory::clear() {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  boards_.clear();
}

bool BoardHistory::containsHash(const std::string& hash) const {
  for (const Entry& entry : boards_) {
    if (entry.hash == hash) {
      return true;
    }
  }
  return false;
}

bool BoardHistory::contains(RoutingBoard& board) {
  std::string hash = board.getHash();
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  return containsHash(hash);
}

void BoardHistory::remove(RoutingBoard& board) {
  std::string hash = board.getHash();
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  for (size_t i = 0; i < boards_.size(); i++) {
    if (boards_[i].hash == hash) {
      boards_.erase(boards_.begin() + static_cast<std::ptrdiff_t>(i));
      return;
    }
  }
}

float BoardHistory::getMaxScore() {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  float maxScore = 0;
  for (const Entry& entry : boards_) {
    if (entry.score > maxScore) {
      maxScore = entry.score;
    }
  }
  return maxScore;
}

std::shared_ptr<RoutingBoard> BoardHistory::restoreBoard(int maxAllowedRestoreCount) {
  if (maxAllowedRestoreCount <= 0) {
    maxAllowedRestoreCount = INT_MAX;
  }
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  // Java List.sort is stable; Float.compare(o2.score, o1.score) sorts descending.
  std::stable_sort(boards_.begin(), boards_.end(), [](const Entry& a, const Entry& b) { return a.score > b.score; });
  for (Entry& entry : boards_) {
    if (entry.restoreCount <= maxAllowedRestoreCount) {
      entry.restoreCount++;
      std::shared_ptr<RoutingBoard> restored = entry.board->deserializedCopy();
      restored->clearanceBaseline = entry.clearanceBaseline;
      return restored;
    }
  }
  return nullptr;
}

int BoardHistory::size() {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  return static_cast<int>(boards_.size());
}

int BoardHistory::getRank(RoutingBoard& board) {
  std::string hash = board.getHash();
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  for (size_t i = 0; i < boards_.size(); i++) {
    if (boards_[i].hash == hash) {
      return static_cast<int>(i) + 1;
    }
  }
  return -1;
}

}  // namespace freerouting::autoroute
