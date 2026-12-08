#pragma once
// Port of app.freerouting.board.actions.ItemIdGenerator

#include "freerouting/datastructures/IdGenerator.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <climits>
#include <cstdint>
#include <string>

namespace freerouting::board::actions {

/// Creates unique item identification numbers (wraps around at INT_MAX / 2).
class ItemIdGenerator : public datastructures::IdGenerator {
 public:
  int newId() override {
    if (lastGeneratedId_ >= kMaxId) {
      wrapAroundCount_++;
      logger::FRLogger::warn(
          "IdGenerator: ID counter reached " + std::to_string(kMaxId) +
          " and wrapped around to 1 (wrap #" + std::to_string(wrapAroundCount_) +
          "). IDs that were previously assigned to now-deleted items may be assigned again to "
          "newly created items. Consider restarting the router to regenerate IDs from scratch.");
      lastGeneratedId_ = 0;
    }
    return ++lastGeneratedId_;
  }
  int maxGeneratedId() const override { return lastGeneratedId_; }

 private:
  static constexpr int kMaxId = INT_MAX / 2;
  int lastGeneratedId_ = 0;
  int64_t wrapAroundCount_ = 0;
};

}  // namespace freerouting::board::actions
