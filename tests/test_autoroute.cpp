// Smoke tests for the maze autorouter (RoutingBoard::autoroute).
#include <boost/test/unit_test.hpp>

#include "freerouting/autoroute/AutorouteAttemptResult.hpp"
#include "freerouting/autoroute/pipeline/BatchAutorouter.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Trace.hpp"
#include "freerouting/core/scoring/BoardStatistics.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/io/specctra/DsnReader.hpp"
#include "freerouting/settings/sources/DefaultSettings.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>

using namespace freerouting;
using autoroute::AutorouteAttemptState;

namespace {

io::BoardReadResult readBoardFile(const std::string& relative) {
  std::ifstream in(std::filesystem::path(FREEROUTING_REPO_ROOT) / relative, std::ios::binary);
  BOOST_REQUIRE_MESSAGE(in.good(), "cannot open " + relative);
  return io::specctra::DsnReader::readBoard(in, nullptr, nullptr, relative);
}

int traceCount(board::facade::RoutingBoard& board) {
  int result = 0;
  for (board::model::items::Item* item : board.getItems()) {
    if (dynamic_cast<board::model::items::Trace*>(item) != nullptr) {
      result++;
    }
  }
  return result;
}

}  // namespace

BOOST_AUTO_TEST_SUITE(autoroute_smoke)

BOOST_AUTO_TEST_CASE(routes_pins_of_fixture) {
  io::BoardReadResult result = readBoardFile("fixtures/Issue034-Green14SegLED.dsn");
  BOOST_REQUIRE_MESSAGE(result.isSuccess(), "read failed: " + result.detail);
  board::facade::RoutingBoard& board = *result.board;
  settings::RouterSettings routerSettings;
  routerSettings.setLayerCount(board.getLayerCount());
  routerSettings.tracePullTightAccuracy = 500;

  std::vector<board::model::items::Pin*> pins;
  for (board::model::items::Item* item : board.getItems()) {
    if (auto* pin = dynamic_cast<board::model::items::Pin*>(item); pin != nullptr && pin->netCount() > 0) {
      pins.push_back(pin);
    }
  }
  BOOST_REQUIRE(!pins.empty());
  int tracesBefore = traceCount(board);
  std::map<AutorouteAttemptState, int> states;
  int attempts = 0;
  for (board::model::items::Pin* pin : pins) {
    if (attempts >= 20) {
      break;
    }
    attempts++;
    autoroute::AutorouteAttemptResult attempt =
        board.autoroute(*pin, routerSettings, routerSettings.getViaCosts(), nullptr, nullptr);
    states[attempt.state]++;
  }
  board.finishAutoroute();
  int routed = states[AutorouteAttemptState::ROUTED];
  BOOST_TEST_MESSAGE("attempts=" << attempts << " routed=" << routed
                                 << " failed=" << states[AutorouteAttemptState::FAILED]
                                 << " alreadyConnected=" << states[AutorouteAttemptState::ALREADY_CONNECTED]
                                 << " traces " << tracesBefore << " -> " << traceCount(board));
  BOOST_CHECK_GT(routed, 0);
  BOOST_CHECK_GT(traceCount(board), tracesBefore);

  core::scoring::BoardStatistics stats(board);
  settings::RouterSettings defaults = settings::sources::DefaultSettings::getSettings();
  BOOST_TEST_MESSAGE("stats: max=" << stats.connections.maximumCount.value_or(-1)
                                   << " incomplete=" << stats.connections.incompleteCount.value_or(-1)
                                   << " violations=" << stats.clearanceViolations.totalCount.value_or(-1)
                                   << " lengthMm=" << stats.traces.totalLengthMm.value_or(-1)
                                   << " minLengthMm=" << stats.bounds.minTraceLengthMm.value_or(-1)
                                   << " routerScore=" << stats.getRouterScore(&defaults)
                                   << " optimizerScore=" << stats.getOptimizerScore(&defaults));
  BOOST_CHECK_EQUAL(stats.traces.totalCount.value_or(0), traceCount(board));
  BOOST_CHECK_GT(stats.connections.maximumCount.value_or(0), 0);
  BOOST_CHECK_GT(stats.getRouterScore(&defaults), 0.0F);
}

BOOST_AUTO_TEST_CASE(deep_copy_routes_like_the_original) {
  io::BoardReadResult result = readBoardFile("fixtures/Issue034-Green14SegLED.dsn");
  BOOST_REQUIRE_MESSAGE(result.isSuccess(), "read failed: " + result.detail);
  board::facade::RoutingBoard& original = *result.board;
  settings::RouterSettings routerSettings;
  routerSettings.setLayerCount(original.getLayerCount());
  routerSettings.tracePullTightAccuracy = 500;

  auto routePins = [&](board::facade::RoutingBoard& board, size_t from, size_t to) {
    std::vector<int> pinIds;
    for (board::model::items::Item* item : board.getItems()) {
      if (auto* pin = dynamic_cast<board::model::items::Pin*>(item); pin != nullptr && pin->netCount() > 0) {
        pinIds.push_back(pin->getId());
      }
    }
    for (size_t i = from; i < std::min(to, pinIds.size()); i++) {
      auto* pin = dynamic_cast<board::model::items::Pin*>(board.getItem(pinIds[i]));
      BOOST_REQUIRE(pin != nullptr);
      board.autoroute(*pin, routerSettings, routerSettings.getViaCosts(), nullptr, nullptr);
    }
    board.finishAutoroute();
  };

  routePins(original, 0, 10);
  std::shared_ptr<board::facade::RoutingBoard> copy = original.deepCopy();
  BOOST_REQUIRE(copy != nullptr);
  BOOST_CHECK_EQUAL(copy->getHash(), original.getHash());
  BOOST_CHECK_EQUAL(copy->getItems().size(), original.getItems().size());
  BOOST_CHECK_EQUAL(copy->routingLedger().incompleteCount(), original.routingLedger().incompleteCount());

  // The search trees of a copy are rebuilt (Java readObject), so two copies route alike.
  std::shared_ptr<board::facade::RoutingBoard> second = original.deepCopy();
  routePins(*copy, 10, 25);
  routePins(*second, 10, 25);
  routePins(original, 10, 25);
  BOOST_TEST_MESSAGE("after routing: traces original=" << traceCount(original) << " copy=" << traceCount(*copy)
                                                       << " second=" << traceCount(*second));
  BOOST_CHECK_EQUAL(copy->getHash(), second->getHash());
  BOOST_CHECK_EQUAL(traceCount(*copy), traceCount(*second));
}

namespace {

struct BatchRun {
  std::string hash;
  int incomplete = -1;
  int initialUnrouted = -1;
  int traces = 0;
  std::string stopReason;
};

BatchRun runBatchAutorouter(int maxPasses, const std::string& fixture = "fixtures/Issue034-Green14SegLED.dsn",
                            bool fanout = false) {
  io::BoardReadResult result = readBoardFile(fixture);
  BOOST_REQUIRE_MESSAGE(result.isSuccess(), "read failed: " + result.detail);
  auto settings = std::make_shared<settings::RouterSettings>(settings::sources::DefaultSettings::getSettings());
  settings->setLayerCount(result.board->getLayerCount());
  settings->fanout->enabled = fanout;
  settings->setMaxPasses(maxPasses);
  core::RoutingJob job;
  job.shortName = "test";
  job.board = result.board;
  job.routerSettings = settings;
  job.state = core::RoutingJobState::RUNNING;
  autoroute::pipeline::BatchAutorouter router(job);
  router.runBatchLoop();
  BatchRun run;
  run.hash = job.board->getHash();
  run.incomplete = job.board->routingLedger().incompleteCount();
  run.initialUnrouted = router.getInitialUnroutedCount();
  run.traces = traceCount(*job.board);
  run.stopReason = router.lastStopReason ? autoroute::pipeline::BatchAutorouter::toString(*router.lastStopReason)
                                         : "none";
  return run;
}

}  // namespace

BOOST_AUTO_TEST_CASE(batch_autorouter_routes_fixture_deterministically) {
  BatchRun first = runBatchAutorouter(6);
  BOOST_TEST_MESSAGE("batch: unrouted " << first.initialUnrouted << " -> " << first.incomplete << ", traces="
                                        << first.traces << ", stop=" << first.stopReason << ", hash=" << first.hash);
  BOOST_CHECK_LT(first.incomplete, first.initialUnrouted);
  BOOST_CHECK_GT(first.traces, 0);
  BatchRun second = runBatchAutorouter(6);
  BOOST_CHECK_EQUAL(first.hash, second.hash);
  BOOST_CHECK_EQUAL(first.incomplete, second.incomplete);
}

/// Full pipeline with the fanout stage (BGA escape included). Slow in Debug builds, so it runs only
/// when FREEROUTING_SLOW_TESTS is set.
BOOST_AUTO_TEST_CASE(batch_autorouter_with_fanout) {
  if (std::getenv("FREEROUTING_SLOW_TESTS") == nullptr) {
    BOOST_TEST_MESSAGE("skipped (set FREEROUTING_SLOW_TESTS to run)");
    return;
  }
  const char* fixture = std::getenv("FREEROUTING_FANOUT_FIXTURE");
  BatchRun run = runBatchAutorouter(3, fixture != nullptr ? fixture : "fixtures/BGA_Escape_Test_HARD_v2.dsn", true);
  BOOST_TEST_MESSAGE("fanout batch: unrouted " << run.initialUnrouted << " -> " << run.incomplete
                                               << ", traces=" << run.traces << ", stop=" << run.stopReason
                                               << ", hash=" << run.hash);
  BOOST_CHECK_LE(run.incomplete, run.initialUnrouted);
}

BOOST_AUTO_TEST_SUITE_END()
