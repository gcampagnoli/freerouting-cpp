#include "freerouting/autoroute/pipeline/RoutingPipeline.hpp"

#include "freerouting/autoroute/zoned/ZonedRouter.hpp"
#include "freerouting/autoroute/pipeline/BallFields.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"
#include "freerouting/autoroute/pipeline/BatchOptimizer.hpp"
#include "freerouting/autoroute/pipeline/DanglingCopper.hpp"
#include "freerouting/autoroute/pipeline/ExitStubs.hpp"
#include "freerouting/autoroute/pipeline/RoutingFallback.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/RoutingJob.hpp"

#include <stdexcept>

namespace freerouting::autoroute::pipeline {

RoutingPipeline::RoutingPipeline(core::RoutingJob& job) : job_(job) {
  normalizeRouterAlgorithm(job);
  autorouter_ = std::make_shared<BatchAutorouter>(job);
  if (job.routerSettings->getRunOptimizer()) {
    optimizer_ = BatchOptimizer::create(job);
  }
}

RoutingPipeline::~RoutingPipeline() = default;

std::unique_ptr<RoutingPipeline> RoutingPipeline::create(core::RoutingJob& job) {
  return std::unique_ptr<RoutingPipeline>(new RoutingPipeline(job));
}

void RoutingPipeline::addBoardUpdatedEventListener(const BoardUpdatedEventListener& listener) {
  autorouter_->addBoardUpdatedEventListener(listener);
  if (optimizer_) {
    optimizer_->addBoardUpdatedEventListener(listener);
  }
}

void RoutingPipeline::addTaskStateChangedEventListener(const TaskStateChangedEventListener& listener) {
  autorouter_->addTaskStateChangedEventListener(listener);
  if (optimizer_) {
    optimizer_->addTaskStateChangedEventListener(listener);
  }
}

void RoutingPipeline::run() {
  if (job_.board != nullptr) {
    job_.board->awaitPostLoad();
    std::optional<std::string> chosen = TwoLayerBga::apply(*job_.routerSettings, *job_.board);
    if (chosen) {
      job_.logInfo(*chosen);
    }
    std::optional<std::string> stubs = ExitStubs::apply(*job_.routerSettings, *job_.board, exitStubItems_);
    if (stubs) {
      job_.logInfo(*stubs);
    }
  }
  runRoutingStage();
  runOptimizationStage();
  releaseExitStubs();
  removeDanglingCopper();
  job_.stage = core::RoutingStage::IDLE;
}

void RoutingPipeline::removeDanglingCopper() {
  bool routerRan = job_.routerSettings != nullptr && job_.routerSettings->getRunRouter() &&
                   (!job_.routerSettings->autorouter->maxPasses || *job_.routerSettings->autorouter->maxPasses > 0);
  if (routerRan && job_.board != nullptr) {
    std::optional<std::string> line = DanglingCopper::remove(*job_.board, "the last stage");
    if (line) {
      job_.logInfo(*line);
    }
  }
}

void RoutingPipeline::releaseExitStubs() {
  if (!exitStubItems_.empty() && job_.board != nullptr) {
    std::optional<std::string> stubLine = ExitStubs::release(*job_.board, exitStubItems_);
    if (stubLine) {
      job_.logInfo(*stubLine);
    }
    exitStubItems_.clear();
  }
}

void RoutingPipeline::runRoutingStage() {
  settings::RouterSettings& rs = *job_.routerSettings;
  // getRunRouter() creates the autorouter settings when missing (Java autorouter()).
  bool routerEnabled = rs.getRunRouter() && (!rs.autorouter->maxPasses || *rs.autorouter->maxPasses >= 0);
  if (routerEnabled || rs.isFanoutEnabled()) {
    job_.stage = core::RoutingStage::ROUTING;
  }
  if (routerEnabled && !job_.thread->isStopAutoRouterRequested()) {
    std::unique_ptr<zoned::ZonedRouter> zonedRouter;
    if (rs.autorouter->zoned == std::optional<bool>(true) && job_.board != nullptr) {
      zonedRouter = std::make_unique<zoned::ZonedRouter>(job_);
      zonedRouter->routeZones();
    }
    std::vector<const RoutingFallback::Strategy*> strategies = RoutingFallback::parse(rs, [this](const std::string& name) {
      job_.logWarning("Unknown routing fallback strategy '" + name + "' ignored; known strategies: " +
                      knownStrategyNames() + ".");
    });
    std::shared_ptr<board::facade::RoutingBoard> input;
    if (!strategies.empty() && job_.board != nullptr) {
      try {
        input = job_.board->deserializedCopy();
      } catch (const std::exception& e) {
        job_.logWarning(std::string("Routing fallback disabled; the input board could not be saved: ") + e.what());
      }
    }
    autorouter_->runBatchLoop();
    RoutingFallbackRunner fallback(autorouter_.get());
    if (input != nullptr) {
      autorouter_ = fallback.run(job_, autorouter_, strategies, input);
    }
    if (RoutingSupervisor::explores(rs)) {
      autorouter_ = fallback.explore(job_, autorouter_);
    }
    if (zonedRouter) zonedRouter->cleanupStubs();
  } else if (rs.isFanoutEnabled() && !job_.thread->isStopAutoRouterRequested()) {
    std::optional<int> originalMaxPasses = rs.autorouter->maxPasses;
    try {
      rs.autorouter->maxPasses = 0;
      autorouter_->runBatchLoop();
    } catch (...) {
      rs.autorouter->maxPasses = originalMaxPasses;
      throw;
    }
    rs.autorouter->maxPasses = originalMaxPasses;
  }
  job_.board->finishAutoroute();
  for (const StageListener& listener : stageListeners_) {
    if (listener.afterRouting) listener.afterRouting(*autorouter_);
  }
}

void RoutingPipeline::runOptimizationStage() {
  if (!optimizer_ || job_.thread->isStopRequested()) {
    return;
  }
  job_.stage = core::RoutingStage::OPTIMIZATION;
  for (const StageListener& listener : stageListeners_) {
    if (listener.beforeOptimization) listener.beforeOptimization(*optimizer_);
  }
  optimizer_->runBatchLoop();
  for (const StageListener& listener : stageListeners_) {
    if (listener.afterOptimization) listener.afterOptimization(*optimizer_);
  }
}

std::string RoutingPipeline::knownStrategyNames() {
  std::string names;
  for (const RoutingFallback::Strategy& strategy : RoutingFallback::known()) {
    if (!names.empty()) {
      names += ", ";
    }
    names += strategy.name;
  }
  return names;
}

void RoutingPipeline::normalizeRouterAlgorithm(core::RoutingJob& job) {
  settings::RouterSettings& rs = *job.routerSettings;
  if (!rs.autorouter) {
    rs.autorouter.emplace();
  }
  const std::optional<std::string>& algorithm = rs.autorouter->algorithm;
  if (algorithm != std::optional<std::string>(settings::RouterSettings::ALGORITHM_CURRENT)) {
    job.logWarning("The algorithm '" + algorithm.value_or("null") + "' is not supported. The default algorithm '" +
                   settings::RouterSettings::ALGORITHM_CURRENT + "' will be used instead.");
    rs.autorouter->algorithm = settings::RouterSettings::ALGORITHM_CURRENT;
  }
}

}  // namespace freerouting::autoroute::pipeline
