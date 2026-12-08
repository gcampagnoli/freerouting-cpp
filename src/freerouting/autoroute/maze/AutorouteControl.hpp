#pragma once
// Port of app.freerouting.autoroute.maze.AutorouteControl
//
// Java Set<Integer> netsNotToRip is a std::set<int>; Java null Point fanoutStartPinCenter is a
// nullptr PointPtr.

#include "freerouting/autoroute/maze/ExpansionCostFactor.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::settings {
class RouterSettings;
}

namespace freerouting::autoroute::maze {

/// Structure for controlling the autoroute algorithm.
class AutorouteControl {
 public:
  struct ViaCost {
    explicit ViaCost(int layerCount) : toLayer(static_cast<size_t>(layerCount), 0) {}
    std::vector<int> toLayer;
  };

  struct ViaMask {
    int fromLayer;
    int toLayer;
    bool attachSmdAllowed;
  };

  /// Uses the trace and via costs of settings.
  AutorouteControl(board::facade::RoutingBoard& board, int netNumber, settings::RouterSettings* settings);
  AutorouteControl(board::facade::RoutingBoard& board, int netNumber, settings::RouterSettings* settings,
                   int viaCosts, std::vector<ExpansionCostFactor> traceCosts);

  settings::RouterSettings* const settings;
  const std::vector<ExpansionCostFactor> traceCosts;
  std::vector<double> bendCosts;
  const bool withNeckdown;
  std::vector<bool> layerActive;
  const int layerCount;
  std::vector<int> traceHalfWidth;
  std::vector<int> compensatedTraceHalfWidth;
  std::vector<int> traceClearanceOffset;
  std::vector<double> viaRadii;
  std::vector<ViaCost> addViaCosts;
  int traceClearanceClassIndex = 0;
  bool viasAllowed;
  bool attachSmdAllowed = false;
  const bool viaInPad;
  const bool viaTouchingPad;
  const bool centreOfGravityViaCandidate;
  const double fanoutViaPadGap;
  double minNormalViaCost = 0;
  bool ripupAllowed = false;
  int ripupCosts = 1000;
  int ripupPassNo = 1;
  std::set<int> netsNotToRip;
  bool isFanout = false;
  std::optional<std::string> fanoutStartPinName;
  geometry::planar::PointPtr fanoutStartPinCenter;
  int fanoutStartPinLayer = -1;
  bool ignoreEscapeWindow = false;
  bool removeUnconnectedVias = true;
  rules::ViaRulePtr viaRule;
  int netNumber = 0;
  int viaClearanceClass = 0;
  std::vector<ViaMask> viaInfos;
  int viaLowerBound = 0;
  int viaUpperBound = 0;
  double maxViaRadius = 0;
  int tidyRegionWidth;
  int pullTightAccuracy = 500;
  int maxShoveTraceRecursionDepth = 20;
  int maxShoveViaRecursionDepth = 8;
  int maxSpringOverRecursionDepth = 8;
  double minCheapViaCost = 0;

  bool viaAttachAllowed(const rules::ViaInfo& viaInfo) const;
  bool viaHoleAllowed(board::facade::RoutingBoard& board, const rules::ViaInfo& viaInfo,
                      const geometry::planar::PointPtr& location,
                      const std::vector<int>& netNumbers) const;
  int getTraceClearanceOffset(int layer) const;
  void updateTraceClearanceOffset(int layer, board::facade::RoutingBoard* board);
  void rebuildViaInfo(board::facade::RoutingBoard& board, int viaCosts, int netNumber);
  /// Half width of a necked trace.
  static int neckHalfWidth(board::facade::RoutingBoard& board, const settings::RouterSettings& settings);

 private:
  AutorouteControl(board::facade::RoutingBoard& board, settings::RouterSettings* settings,
                   std::vector<ExpansionCostFactor> traceCosts);
  void initNet(int netNumber, board::facade::RoutingBoard& board, int viaCosts);
  void applySignalLayerViaSurcharge(board::facade::RoutingBoard& board, int viaCosts, int netNumber,
                                    double viaCostFactor);
  static bool isPureSmdNet(board::facade::RoutingBoard& board, int netNumber);
  static bool hasSmdPin(board::facade::RoutingBoard& board, int netNumber);
};

}  // namespace freerouting::autoroute::maze
