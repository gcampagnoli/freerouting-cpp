#include "freerouting/core/RoutingJob.hpp"

#include "freerouting/core/scoring/BoardStatistics.hpp"

namespace freerouting::core {

PhaseSnapshot PhaseSnapshot::fromBoardStatistics(std::shared_ptr<scoring::BoardStatistics> statistics,
                                                 const settings::RouterSettings* settings, std::string scoreSource) {
  PhaseSnapshot snapshot;
  snapshot.boardStatistics = std::move(statistics);
  snapshot.scoreSource = std::move(scoreSource);
  if (snapshot.boardStatistics != nullptr && settings != nullptr) {
    snapshot.routerScore = snapshot.boardStatistics->getRouterScore(settings);
    snapshot.optimizerScore = snapshot.boardStatistics->getOptimizerScore(settings);
  }
  return snapshot;
}

}  // namespace freerouting::core
