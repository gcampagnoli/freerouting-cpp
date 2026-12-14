#pragma once
// The job timeout of the Java RoutingJobScheduler: when the time of a running job is up, the job is
// TIMED_OUT and its thread is asked to stop (fanout, autorouter and optimizer stop at their next
// check and keep the board they have). The C++ pipeline reads job.state and the thread, but nothing
// set them on time: RoutingJob::timeoutAt and router.job_timeout were never enforced.

#include "freerouting/core/RoutingJob.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace freerouting::core {

/// "HH:MM:SS", "MM:SS" or "SS" to seconds; nullopt if it is not one of them.
std::optional<long long> parseJobTimeout(const std::string& text);

/// Watches a job while it runs (RAII). The deadline is the earlier of job.timeoutAt and now +
/// router.job_timeout; job.timeoutAt is set to it. Without a deadline nothing is started.
class TimeoutWatch {
 public:
  explicit TimeoutWatch(RoutingJob& job);
  ~TimeoutWatch();
  TimeoutWatch(const TimeoutWatch&) = delete;
  TimeoutWatch& operator=(const TimeoutWatch&) = delete;

  /// The time ran out and the job was stopped.
  bool fired() const { return fired_.load(); }

 private:
  std::mutex mutex_;
  std::condition_variable wake_;
  bool done_ = false;
  std::atomic<bool> fired_{false};
  std::thread watcher_;
};

}  // namespace freerouting::core
