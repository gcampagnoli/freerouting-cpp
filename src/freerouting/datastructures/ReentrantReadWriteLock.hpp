#pragma once
// Replacement for java.util.concurrent.locks.ReentrantReadWriteLock (used by ShapeTree).
//
// Semantics kept from Java:
//   - the write lock is reentrant for its owner thread;
//   - the read lock is reentrant per thread;
//   - the write-lock owner may also acquire the read lock (no blocking).
// As in Java, upgrading a held read lock to a write lock deadlocks; don't do it.

#include <atomic>
#include <shared_mutex>
#include <thread>
#include <unordered_map>

namespace freerouting::datastructures {

class ReentrantReadWriteLock {
 public:
  ReentrantReadWriteLock() = default;
  ReentrantReadWriteLock(const ReentrantReadWriteLock&) = delete;
  ReentrantReadWriteLock& operator=(const ReentrantReadWriteLock&) = delete;

  void lockWrite() {
    const auto me = std::this_thread::get_id();
    if (writer_.load(std::memory_order_acquire) == me) {
      ++writeHolds_;
      return;
    }
    mutex_.lock();
    writer_.store(me, std::memory_order_release);
    writeHolds_ = 1;
  }

  void unlockWrite() {
    if (--writeHolds_ == 0) {
      writer_.store(std::thread::id(), std::memory_order_release);
      mutex_.unlock();
    }
  }

  void lockRead() {
    ReadHold& hold = readHolds()[this];
    if (hold.count++ > 0) return;  // reentrant read
    if (writer_.load(std::memory_order_acquire) == std::this_thread::get_id()) {
      hold.shared = false;  // covered by our own write lock
      return;
    }
    mutex_.lock_shared();
    hold.shared = true;
  }

  void unlockRead() {
    auto& holds = readHolds();
    auto it = holds.find(this);
    if (it == holds.end()) return;
    if (--it->second.count == 0) {
      bool shared = it->second.shared;
      holds.erase(it);
      if (shared) mutex_.unlock_shared();
    }
  }

  /// RAII read lock.
  class ReadGuard {
   public:
    explicit ReadGuard(ReentrantReadWriteLock& l) : l_(l) { l_.lockRead(); }
    ~ReadGuard() { l_.unlockRead(); }
    ReadGuard(const ReadGuard&) = delete;
    ReadGuard& operator=(const ReadGuard&) = delete;

   private:
    ReentrantReadWriteLock& l_;
  };

  /// RAII write lock.
  class WriteGuard {
   public:
    explicit WriteGuard(ReentrantReadWriteLock& l) : l_(l) { l_.lockWrite(); }
    ~WriteGuard() { l_.unlockWrite(); }
    WriteGuard(const WriteGuard&) = delete;
    WriteGuard& operator=(const WriteGuard&) = delete;

   private:
    ReentrantReadWriteLock& l_;
  };

 private:
  struct ReadHold {
    int count = 0;
    bool shared = false;
  };

  static std::unordered_map<const ReentrantReadWriteLock*, ReadHold>& readHolds() {
    thread_local std::unordered_map<const ReentrantReadWriteLock*, ReadHold> holds;
    return holds;
  }

  std::shared_mutex mutex_;
  std::atomic<std::thread::id> writer_{};
  int writeHolds_ = 0;  // only accessed by the writer thread
};

}  // namespace freerouting::datastructures
