#pragma once
// Port of app.freerouting.autoroute.pipeline.NamedAlgorithm, NamedAlgorithmType, TaskState and the
// autoroute.events classes (listeners are std::function; the Java event source is the algorithm).
//
// The board is a shared_ptr: the batch loop replaces it by restored copies (Java reassigns the
// field and lets the GC collect the old board).

#include "freerouting/core/RouterCounters.hpp"
#include "freerouting/core/StoppableThread.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::core::scoring {
class BoardStatistics;
}

namespace freerouting::autoroute::pipeline {

enum class NamedAlgorithmType { ROUTER, OPTIMIZER };

enum class TaskState { IDLE, STARTED, RUNNING, FINISHED, CANCELLED, TIMED_OUT };

class NamedAlgorithm;

struct BoardSnapshotEvent {
  NamedAlgorithm* source;
  board::facade::RoutingBoard* board;
};

struct BoardUpdatedEvent {
  NamedAlgorithm* source;
  const core::scoring::BoardStatistics* boardStatistics;
  const core::RouterCounters* routerCounters;
  board::facade::RoutingBoard* board;
};

struct TaskStateChangedEvent {
  NamedAlgorithm* source;
  TaskState taskState;
  int passNumber;
  std::string boardHash;
};

struct BoardUpdatedEventListener {
  std::function<void(const BoardUpdatedEvent&)> onBoardUpdatedEvent;
  /// Java BoardUpdatedEventListener.readsBoardStatistics() (default true).
  bool readsBoardStatistics = true;
};

using BoardSnapshotEventListener = std::function<void(const BoardSnapshotEvent&)>;
using TaskStateChangedEventListener = std::function<void(const TaskStateChangedEvent&)>;

class NamedAlgorithm {
 public:
  virtual ~NamedAlgorithm() = default;

  virtual std::string getId() const = 0;
  virtual std::string getName() const = 0;
  virtual std::string getVersion() const = 0;
  virtual std::string getDescription() const = 0;
  virtual NamedAlgorithmType getType() const = 0;

  void addBoardSnapshotEventListener(BoardSnapshotEventListener listener) {
    boardSnapshotEventListeners_.push_back(std::move(listener));
  }
  void fireBoardSnapshotEvent(board::facade::RoutingBoard* snapshotBoard) {
    BoardSnapshotEvent event{this, snapshotBoard};
    for (const auto& listener : boardSnapshotEventListeners_) listener(event);
  }
  void copyListenersFrom(const NamedAlgorithm& source) {
    boardSnapshotEventListeners_.insert(boardSnapshotEventListeners_.end(), source.boardSnapshotEventListeners_.begin(),
                                        source.boardSnapshotEventListeners_.end());
    boardUpdatedEventListeners_.insert(boardUpdatedEventListeners_.end(), source.boardUpdatedEventListeners_.begin(),
                                       source.boardUpdatedEventListeners_.end());
    taskStateChangedEventListeners_.insert(taskStateChangedEventListeners_.end(),
                                           source.taskStateChangedEventListeners_.begin(),
                                           source.taskStateChangedEventListeners_.end());
  }
  void addBoardUpdatedEventListener(BoardUpdatedEventListener listener) {
    boardUpdatedEventListeners_.push_back(std::move(listener));
  }
  bool hasBoardUpdatedEventListeners() const { return !boardUpdatedEventListeners_.empty(); }
  bool hasBoardStatisticsReaders() const {
    for (const auto& listener : boardUpdatedEventListeners_) {
      if (listener.readsBoardStatistics) return true;
    }
    return false;
  }
  void fireBoardUpdatedEvent(const core::scoring::BoardStatistics* boardStatistics,
                             const core::RouterCounters& routerCounters, board::facade::RoutingBoard* updatedBoard) {
    BoardUpdatedEvent event{this, boardStatistics, &routerCounters, updatedBoard};
    for (const auto& listener : boardUpdatedEventListeners_) {
      if (listener.onBoardUpdatedEvent) listener.onBoardUpdatedEvent(event);
    }
  }
  void addTaskStateChangedEventListener(TaskStateChangedEventListener listener) {
    taskStateChangedEventListeners_.push_back(std::move(listener));
  }
  void fireTaskStateChangedEvent(const TaskStateChangedEvent& event) {
    for (const auto& listener : taskStateChangedEventListeners_) listener(event);
  }

  // --- protected in Java (package code of the pipeline uses them) --------------------------------
  std::shared_ptr<core::StoppableThread> thread;
  std::shared_ptr<settings::RouterSettings> settings;
  std::shared_ptr<board::facade::RoutingBoard> board;

 protected:
  NamedAlgorithm(std::shared_ptr<core::StoppableThread> thread, std::shared_ptr<board::facade::RoutingBoard> board,
                 std::shared_ptr<settings::RouterSettings> settings)
      : thread(std::move(thread)), settings(std::move(settings)), board(std::move(board)) {}

 private:
  std::vector<BoardSnapshotEventListener> boardSnapshotEventListeners_;
  std::vector<BoardUpdatedEventListener> boardUpdatedEventListeners_;
  std::vector<TaskStateChangedEventListener> taskStateChangedEventListeners_;
};

}  // namespace freerouting::autoroute::pipeline
