#pragma once
// Port of app.freerouting.datastructures.TimeLimit

#include <chrono>
#include <cstdint>
#include <limits>

namespace freerouting::datastructures {

/// Used to cancel a performance critical algorithm after a time limit is exceeded.
class TimeLimit {
 public:
  /// Creates a new instance with a time limit of milliSeconds milliseconds.
  explicit TimeLimit(int milliSeconds)
      : timeStamp_(std::chrono::steady_clock::now()), timeLimit_(milliSeconds) {}

  /// Returns true, if the time limit provided in the constructor is exceeded.
  bool limitExceeded() const {
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::steady_clock::now() - timeStamp_)
                       .count();
    return elapsed > timeLimit_;
  }

  /// Multiplies this TimeLimit by factor.
  void multiply(double factor) {
    if (factor <= 0) return;
    double newLimit = factor * timeLimit_;
    if (newLimit > std::numeric_limits<int>::max()) newLimit = std::numeric_limits<int>::max();
    timeLimit_ = static_cast<int>(newLimit);
  }

 private:
  std::chrono::steady_clock::time_point timeStamp_;
  int timeLimit_;
};

}  // namespace freerouting::datastructures
