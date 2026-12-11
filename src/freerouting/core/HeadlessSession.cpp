#include "freerouting/core/HeadlessSession.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/BoardSettingsApplier.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/drc/ClearanceBaseline.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/io/BoardReadResult.hpp"
#include "freerouting/io/specctra/DsnReader.hpp"
#include "freerouting/rules/DifferentialPairDetector.hpp"
#include "freerouting/settings/SettingsMerger.hpp"

#include <memory>
#include <sstream>

namespace freerouting::core {

namespace {

/// HeadlessRoutingSession.prepareBoardConnectivity (DSN design).
void prepareBoardConnectivity(board::facade::RoutingBoard& board, const settings::RouterSettings& routerSettings) {
  board.expandBoundingBoxToIncludeAllItems();
  board.reduceNetsOfRouteItems();
  bool fixKicadFootprints = routerSettings.fixKicadFootprints.value_or(false);
  int tiePads[1] = {0};
  board.connectNetlessPads(false, fixKicadFootprints, tiePads);
  board.clusterNetTies();
  rules::DifferentialPairDetector::detectAndRegister(*board.rules);
}

/// HeadlessRoutingSession.captureInitialClearanceBaseline.
void captureInitialClearanceBaseline(board::facade::RoutingBoard& board) {
  std::vector<drc::ClearanceViolation> initialViolations = drc::DesignRulesChecker(board).getAllClearanceViolations();
  board.preExistingClearanceViolationsCount = static_cast<int>(initialViolations.size());
  int unfixable = 0;
  for (const drc::ClearanceViolation& v : initialViolations) {
    if (v.isUnfixable()) {
      unfixable++;
    }
  }
  board.unfixableClearanceViolationsCount = unfixable;
  board.clearanceBaseline = std::make_shared<drc::ClearanceBaseline>(initialViolations);
}

}  // namespace

bool prepareDsnJob(RoutingJob& job, const std::string& designBytes, const std::string& designName,
                   const std::vector<std::string>& settingsArgs, std::string& error) {
  // Settings: defaults < DSN file < command line.
  settings::SettingsMerger merger;
  merger.addOrReplaceSource(std::make_shared<settings::sources::DefaultSettingsSource>());
  {
    std::istringstream dsnStream(designBytes);
    merger.addOrReplaceSource(std::make_shared<settings::sources::DsnFileSettings>(dsnStream, designName));
  }
  merger.addOrReplaceSource(std::make_shared<settings::sources::CliSettings>(settingsArgs));
  auto routerSettings = std::make_shared<settings::RouterSettings>(merger.merge());
  job.routerSettings = routerSettings;

  io::BoardReadResult readResult = io::specctra::DsnReader::readBoard(designBytes, nullptr, nullptr, designName);
  if (!readResult.isSuccess() || readResult.board == nullptr) {
    error = readResult.detail;
    return false;
  }
  std::shared_ptr<board::facade::RoutingBoard> board = readResult.board;
  job.board = board;

  int boardLayerCount = board->getLayerCount();
  if (routerSettings->getLayerCount() != boardLayerCount) {
    routerSettings->setLayerCount(boardLayerCount);
  }
  routerSettings->applyBoardSpecificOptimizations(*board);
  routerSettings->applyNetClassExclusions(board.get());
  BoardSettingsApplier().applyAll(board.get(), &job);
  prepareBoardConnectivity(*board, *routerSettings);
  captureInitialClearanceBaseline(*board);
  return true;
}

}  // namespace freerouting::core
