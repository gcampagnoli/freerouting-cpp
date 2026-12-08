#pragma once
// Lightweight replacement for std::once_flag / std::call_once for the lazily computed caches of
// the geometry classes (Line direction, polyline corners, bounding shapes...).
//
// Same contract as std::call_once: the function runs exactly once, other threads that arrive
// meanwhile wait until it has finished, and an exception resets the flag. It needs no operating
// system object: with MinGW (winpthread) every std::once_flag creates and closes a kernel event
// on first use, which cost several percent of the autorouter time because new geometry objects
// are created all the time.

#include <atomic>
#include <thread>
#include <utility>

namespace freerouting::datastructures {

class OnceFlag {
 public:
  OnceFlag() = default;
  OnceFlag(const OnceFlag&) = delete;
  OnceFlag& operator=(const OnceFlag&) = delete;

 private:
  template <class F>
  friend void callOnce(OnceFlag& flag, F&& function);

  static constexpr unsigned char EMPTY = 0;
  static constexpr unsigned char RUNNING = 1;
  static constexpr unsigned char DONE = 2;
  std::atomic<unsigned char> state_{EMPTY};
};

template <class F>
void callOnce(OnceFlag& flag, F&& function) {
  if (flag.state_.load(std::memory_order_acquire) == OnceFlag::DONE) {
    return;
  }
  unsigned char expected = OnceFlag::EMPTY;
  if (flag.state_.compare_exchange_strong(expected, OnceFlag::RUNNING, std::memory_order_acquire)) {
    try {
      std::forward<F>(function)();
    } catch (...) {
      flag.state_.store(OnceFlag::EMPTY, std::memory_order_release);
      throw;
    }
    flag.state_.store(OnceFlag::DONE, std::memory_order_release);
    return;
  }
  // Another thread runs the function (or it failed and the flag is empty again: retry).
  for (;;) {
    unsigned char state = flag.state_.load(std::memory_order_acquire);
    if (state == OnceFlag::DONE) {
      return;
    }
    if (state == OnceFlag::EMPTY) {
      callOnce(flag, std::forward<F>(function));
      return;
    }
    std::this_thread::yield();
  }
}

}  // namespace freerouting::datastructures
