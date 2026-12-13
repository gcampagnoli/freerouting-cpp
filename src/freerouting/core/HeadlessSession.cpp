#include "freerouting/core/HeadlessSession.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/core/BoardSettingsApplier.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/drc/ClearanceBaseline.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/io/BoardReadResult.hpp"
#include "freerouting/io/specctra/DsnReader.hpp"
#include "freerouting/rules/DifferentialPairDetector.hpp"
#include "freerouting/settings/SettingsMerger.hpp"

#include <memory>
#include <set>
#include <vector>
#include <sstream>

namespace freerouting::core {

namespace {

/// prefer_inner_planes: the outer-layer conduction areas of the nets that have one on an inner
/// layer are taken out. A CAD fill on an outer layer is cut into islands by the parts; counted as
/// one area it leaves pads unconnected in the CAD tool. Without it the pads reach the inner plane
/// by a via. Returns the areas taken out.
int dropOuterFillsOfPlaneNets(board::facade::RoutingBoard& board) {
  using board::model::items::ConductionArea;
  const int layers = board.getLayerCount();
  if (layers < 3) return 0;
  std::set<int> planeNets;
  std::vector<ConductionArea*> areas;
  for (auto* item : board.getItems()) {
    auto* area = dynamic_cast<ConductionArea*>(item);
    if (area == nullptr || area->netCount() != 1) continue;
    areas.push_back(area);
    int layer = area->getLayer();
    if (layer > 0 && layer < layers - 1) planeNets.insert(area->getNetNumber(0));
  }
  int dropped = 0;
  for (ConductionArea* area : areas) {
    int layer = area->getLayer();
    if ((layer == 0 || layer == layers - 1) && planeNets.count(area->getNetNumber(0)) > 0) {
      board.removeItem(*area);
      dropped++;
    }
  }
  return dropped;
}

/// HeadlessRoutingSession.prepareBoardConnectivity (DSN design).
void prepareBoardConnectivity(board::facade::RoutingBoard& board, const settings::RouterSettings& routerSettings) {
  if (routerSettings.autorouter && routerSettings.autorouter->preferInnerPlanes.value_or(false)) {
    int dropped = dropOuterFillsOfPlaneNets(board);
    logger::FRLogger::info("prefer_inner_planes: " + std::to_string(dropped) +
                           " outer-layer fill(s) of nets with an inner plane taken out.");
  }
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
