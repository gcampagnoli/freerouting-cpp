#pragma once
// Port of app.freerouting.core.StoppableThread
//
// The C++ port runs the routing job synchronously on the calling thread; only the stop request
// state of the Java thread is kept (atomic, as the Java methods are synchronized).

#include "freerouting/datastructures/Stoppable.hpp"

#include <atomic>

namespace freerouting::core {

class StoppableThread : public datastructures::Stoppable {
 public:
  void requestStop() override { state_.store(ALL); }
  bool isStopRequested() const override { return state_.load() == ALL; }
  void requestStopAutoRouter() {
    int expected = NONE;
    state_.compare_exchange_strong(expected, AUTO_ROUTER_ONLY);
  }
  bool isStopAutoRouterRequested() const { return state_.load() != NONE; }
  void resetAutoRouterStopRequest() {
    int expected = AUTO_ROUTER_ONLY;
    state_.compare_exchange_strong(expected, NONE);
  }
  void resetStopAutoRouterRequest() { resetAutoRouterStopRequest(); }

 private:
  static constexpr int NONE = 0;
  static constexpr int AUTO_ROUTER_ONLY = 1;
  static constexpr int ALL = 2;
  std::atomic<int> state_{NONE};
};

}  // namespace freerouting::core
