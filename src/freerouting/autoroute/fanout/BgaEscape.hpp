#pragma once
// Ports of app.freerouting.autoroute.fanout.BgaEscapeDescriptor, BgaEscapeSolver,
// BgaFootprintDetector and BgaEscapeCommitter (the BGA escape pre-pass of the fanout stage).
//
// Java null results are nullopt; the Consumer<String> info loggers are std::function (may be empty).
// The Java interrupt checks of the committer are not ported (C++ threads have no interrupt flag;
// the fanout stage checks its stop request between packages).

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::board::model::items {
class Pin;
}
namespace freerouting::board::model::structure {
class Component;
}
namespace freerouting::settings {
class RouterSettings;
}

namespace freerouting::autoroute::fanout {

using InfoLogger = std::function<void(const std::string&)>;

struct BgaEscapeDescriptor {
  enum class LatticeClass { ORTHOGONAL_GRID, DEPOPULATED_CAVITY_GRID };
  enum class PinDisposition { PASSIVE_OBSTACLE, PLANE_DROP, SIGNAL_ESCAPE };

  struct BgaPinDescriptor {
    board::model::items::Pin* pin;
    double localU;
    double localV;
    int ring;
    int canonicalIndex;
    PinDisposition disposition;
    int netNo;
    int clearanceClassIdx;
    int targetLayer = 0;
    int breakoutSector = 0;
  };

  board::model::structure::Component* component;
  double rotationDeg;
  double pitchUm;
  double pitchBoardUnits;
  LatticeClass latticeClass;
  std::vector<BgaPinDescriptor> pins;
  double minX;
  double maxX;
  double minY;
  double maxY;
  int maxRing;

  static const char* toString(LatticeClass latticeClass);
};

class BgaEscapeSolver {
 public:
  struct PinEscapeProposal {
    BgaEscapeDescriptor::BgaPinDescriptor pinDescriptor;
    geometry::planar::IntPointPtr viaCenter;  // nullptr for Java null
    int targetLayer;
    int cost;
    bool escaped;
  };

  static int computeGridStep(board::facade::RoutingBoard& board, double pitchUm, double pitchBoardUnits);
  static std::vector<PinEscapeProposal> solve(board::facade::RoutingBoard& board, const BgaEscapeDescriptor& bga,
                                              const InfoLogger& infoLogger = {});
  static std::vector<PinEscapeProposal> executeDeterministicWavefront(const BgaEscapeDescriptor& bga,
                                                                      int gridStepBoardUnits);
};

class BgaFootprintDetector {
 public:
  static constexpr double MIN_COMMON_PADSTACK_SHARE = 0.9;
  static constexpr double MAX_BALL_PAD_ASPECT_RATIO = 1.2;

  /// settings may be nullptr.
  static std::vector<BgaEscapeDescriptor> detect(board::facade::RoutingBoard& board,
                                                 const settings::RouterSettings* settings,
                                                 const InfoLogger& infoLogger = {});
  static std::optional<BgaEscapeDescriptor> analyzeComponent(board::facade::RoutingBoard& board,
                                                             board::model::structure::Component& comp,
                                                             const std::vector<board::model::items::Pin*>& pins,
                                                             const settings::RouterSettings* settings);
  static std::vector<board::model::items::Pin*> onePadPerPin(const std::vector<board::model::items::Pin*>* pads);
  static bool hasUniformBallPads(const std::vector<board::model::items::Pin*>& pins);
};

class BgaEscapeCommitter {
 public:
  static constexpr double MIN_ESCAPED_PIN_SHARE = 0.5;

  struct CommitResult {
    int pinsAttempted = 0;
    int pinsCommitted = 0;
    int viasInserted = 0;
    int tracesInserted = 0;
    int drcRejections = 0;
    std::set<board::model::items::Pin*> committedPins;
  };

  static CommitResult commit(board::facade::RoutingBoard& board, const BgaEscapeDescriptor& bga,
                             const std::vector<BgaEscapeSolver::PinEscapeProposal>& proposals);
};

}  // namespace freerouting::autoroute::fanout
