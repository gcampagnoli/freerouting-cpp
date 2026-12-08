#pragma once
// Port of app.freerouting.autoroute.pipeline.RoutingPipeline: runs the routing stage (batch
// autorouter, fallback strategies, exploration), the optimization stage and the clean-up steps
// on the board of a routing job.
//
// The input board of the fallback strategies is kept as RoutingBoard::deserializedCopy() instead
// of the Java serialized bytes.

#include "freerouting/autoroute/pipeline/NamedAlgorithm.hpp"

#include <functional>
#include <memory>
#include <vector>

namespace freerouting::core {
class RoutingJob;
}

namespace freerouting::autoroute::pipeline {

class BatchAutorouter;
class BatchOptimizer;

class RoutingPipeline {
 public:
  /// Java StageListener (all callbacks optional).
  struct StageListener {
    std::function<void(BatchAutorouter&)> afterRouting;
    std::function<void(BatchOptimizer&)> beforeOptimization;
    std::function<void(BatchOptimizer&)> afterOptimization;
  };

  static std::unique_ptr<RoutingPipeline> create(core::RoutingJob& job);
  static std::unique_ptr<RoutingPipeline> createForGui(core::RoutingJob& job) { return create(job); }
  static std::unique_ptr<RoutingPipeline> createForHeadless(core::RoutingJob& job) { return create(job); }
  ~RoutingPipeline();

  BatchAutorouter* getAutorouter() const { return autorouter_.get(); }
  BatchOptimizer* getOptimizer() const { return optimizer_.get(); }
  void addStageListener(StageListener listener) { stageListeners_.push_back(std::move(listener)); }
  void addBoardUpdatedEventListener(const BoardUpdatedEventListener& listener);
  void addTaskStateChangedEventListener(const TaskStateChangedEventListener& listener);
  void run();

 private:
  explicit RoutingPipeline(core::RoutingJob& job);
  void removeDanglingCopper();
  void releaseExitStubs();
  void runRoutingStage();
  void runOptimizationStage();
  static std::string knownStrategyNames();
  static void normalizeRouterAlgorithm(core::RoutingJob& job);

  core::RoutingJob& job_;
  std::shared_ptr<BatchAutorouter> autorouter_;
  std::unique_ptr<BatchOptimizer> optimizer_;
  std::vector<StageListener> stageListeners_;
  std::vector<int> exitStubItems_;
};

}  // namespace freerouting::autoroute::pipeline
