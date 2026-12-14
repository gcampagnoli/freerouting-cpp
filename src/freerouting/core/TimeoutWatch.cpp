#include "freerouting/core/TimeoutWatch.hpp"

#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <cctype>
#include <vector>

namespace freerouting::core {

std::optional<long long> parseJobTimeout(const std::string& text) {
  std::vector<long long> parts;
  std::string current;
  for (char c : text) {
    if (c == ':') {
      if (current.empty()) return std::nullopt;
      parts.push_back(std::stoll(current));
      current.clear();
    } else if (std::isdigit(static_cast<unsigned char>(c))) {
      current += c;
    } else if (!std::isspace(static_cast<unsigned char>(c))) {
      return std::nullopt;
    }
  }
  if (current.empty() || parts.size() > 2) return std::nullopt;
  parts.push_back(std::stoll(current));
  long long seconds = 0;
  for (long long p : parts) seconds = seconds * 60 + p;
  return seconds;
}

TimeoutWatch::TimeoutWatch(RoutingJob& job) {
  std::optional<std::chrono::steady_clock::time_point> deadline = job.timeoutAt;
  if (job.routerSettings && job.routerSettings->jobTimeoutString) {
    if (std::optional<long long> seconds = parseJobTimeout(*job.routerSettings->jobTimeoutString);
        seconds && *seconds > 0) {
      auto byJob = std::chrono::steady_clock::now() + std::chrono::seconds(*seconds);
      if (!deadline || byJob < *deadline) deadline = byJob;
    }
  }
  if (!deadline) return;
  job.timeoutAt = deadline;
  RoutingJob* watched = &job;
  auto until = *deadline;
  watcher_ = std::thread([this, watched, until]() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (wake_.wait_until(lock, until, [this]() { return done_; })) return;
    fired_ = true;
    watched->logInfo("The job timeout was reached: stopping.");
    watched->state = RoutingJobState::TIMED_OUT;
    if (watched->thread) watched->thread->requestStop();
  });
}

TimeoutWatch::~TimeoutWatch() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    done_ = true;
  }
  wake_.notify_all();
  if (watcher_.joinable()) watcher_.join();
}

}  // namespace freerouting::core
