#pragma once
// Port of app.freerouting.datastructures.ArrayStack

#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace freerouting::datastructures {

/// Stack with a growable backing array (growing by 4x up to MAX_STACK_DEPTH). T is usually a
/// pointer type; pop() on an empty stack returns T{} (Java null).
template <class T>
class ArrayStack {
 public:
  static constexpr int MAX_STACK_DEPTH = 40'000;

  explicit ArrayStack(int maxStackDepth) : nodeArr_(static_cast<size_t>(maxStackDepth)) {}

  void reset() {
    for (int i = 0; i <= level_; i++) nodeArr_[static_cast<size_t>(i)] = T{};
    level_ = -1;
  }

  void push(T element) {
    ++level_;
    if (level_ >= static_cast<int>(nodeArr_.size())) reallocate();
    nodeArr_[static_cast<size_t>(level_)] = std::move(element);
  }

  T pop() {
    if (level_ < 0) return T{};
    T result = std::move(nodeArr_[static_cast<size_t>(level_)]);
    nodeArr_[static_cast<size_t>(level_)] = T{};
    --level_;
    return result;
  }

 private:
  void reallocate() {
    int oldLength = static_cast<int>(nodeArr_.size());
    if (oldLength >= MAX_STACK_DEPTH) {
      throw std::logic_error("ArrayStack maximum depth of " + std::to_string(MAX_STACK_DEPTH) +
                             " exceeded");
    }
    int newLength = std::min(MAX_STACK_DEPTH, 4 * oldLength);
    logger::FRLogger::debug("ArrayStack capacity grew from " + std::to_string(oldLength) +
                            " to " + std::to_string(newLength));
    nodeArr_.resize(static_cast<size_t>(newLength));
  }

  int level_ = -1;
  std::vector<T> nodeArr_;
};

}  // namespace freerouting::datastructures
