#pragma once
// Port of app.freerouting.datastructures.Stoppable

namespace freerouting::datastructures {

/// Interface for stoppable threads.
class Stoppable {
 public:
  virtual ~Stoppable() = default;

  /// Requests this thread to be stopped.
  virtual void requestStop() = 0;

  /// Returns true, if this thread is requested to be stopped.
  virtual bool isStopRequested() const = 0;
};

}  // namespace freerouting::datastructures
