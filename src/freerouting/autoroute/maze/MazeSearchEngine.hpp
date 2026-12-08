#pragma once
// Port of app.freerouting.autoroute.maze.MazeSearchEngine
//
// The package private members of Java used by MazeExpansionEngine, MazeRipupResolver and
// MazeTraceShover are public here. The Java TreeSet mazeExpansionList (consistent total order of
// MazeListElement.compareTo) is a std::set; its overridden add (fanout escape window filter) is
// addToExpansionList. The ROOM_*/RAW_SECTION debug traces of Java are dropped (logging only).

#include "freerouting/autoroute/FailureReason.hpp"
#include "freerouting/autoroute/maze/DestinationDistance.hpp"
#include "freerouting/autoroute/maze/MazeFanoutDiagnostics.hpp"
#include "freerouting/autoroute/maze/MazeListElement.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/java_compat.hpp"

#include <memory>
#include <optional>
#include <set>
#include <string>

namespace freerouting::board::searchtree {
class ShapeSearchTree;
}
namespace freerouting::autoroute::expansion {
class ExpansionDoor;
class ObstacleExpansionRoom;
class TargetItemExpansionDoor;
}  // namespace freerouting::autoroute::expansion
namespace freerouting::autoroute::drill {
class DrillPage;
class ExpansionDrill;
}  // namespace freerouting::autoroute::drill

namespace freerouting::autoroute::maze {

class AutorouteControl;
class AutorouteEngine;
class MazeExpansionEngine;
class MazeRipupResolver;

/// The maze search algorithm of the autorouter.
class MazeSearchEngine {
 public:
  static constexpr int ALREADY_RIPPED_COSTS = 1;

  struct Result {
    expansion::ExpandableObjectPtr destinationDoor;
    int sectionNoOfDoor;
  };

  struct ListElementLess {
    bool operator()(const MazeListElement& a, const MazeListElement& b) const { return a.compareTo(b) < 0; }
  };

  MazeSearchEngine(AutorouteEngine& autorouteEngine, AutorouteControl& ctrl);
  ~MazeSearchEngine();
  MazeSearchEngine(const MazeSearchEngine&) = delete;
  MazeSearchEngine& operator=(const MazeSearchEngine&) = delete;

  /// Creates an instance and initializes it; check isInitialized.
  static std::unique_ptr<MazeSearchEngine> create(const board::model::items::ItemSet& startItems,
                                                  const board::model::items::ItemSet& destinationItems,
                                                  AutorouteEngine& autorouteDatabase, AutorouteControl& ctrl);
  /// nullptr if the initialization failed.
  static std::unique_ptr<MazeSearchEngine> getInstance(const board::model::items::ItemSet& startItems,
                                                       const board::model::items::ItemSet& destinationItems,
                                                       AutorouteEngine& autorouteDatabase, AutorouteControl& ctrl);
  bool isInitialized() const { return initialized_; }
  /// Java null if no connection was found.
  std::optional<Result> findConnection();
  const std::optional<FailureReason>& getFailureReason() const { return failureReason_; }
  /// Expands the next element of the expansion list; false if nothing is left to expand.
  bool occupyNextElement();

  // --- package private in Java ----------------------------------------------------------------
  AutorouteEngine& autorouteEngine;
  AutorouteControl& ctrl;
  std::set<MazeListElement, ListElementLess> mazeExpansionList;
  DestinationDistance destinationDistance;
  board::searchtree::ShapeSearchTree& searchTree;
  JavaRandom randomGenerator;
  MazeFanoutDiagnostics fanoutDiagnostics;
  int viaExpansionAttempts = 0;
  int viaExpansionSuccesses = 0;
  int obstacleRoomsBlockedByRipupDisabled = 0;
  int obstacleRoomsBlockedByProtectedOrFixed = 0;
  int rippableRoomsAccepted = 0;

  /// The Java mazeExpansionList.add: false if element was rejected or already contained.
  bool addToExpansionList(MazeListElement element);
  FailureReason classifyExhaustedFailure() const;
  /// nullptr if there is no usable connection shape.
  geometry::planar::TileShapePtr getWidthSafeTargetShape(const expansion::TargetItemExpansionDoor* targetDoor);
  static std::string describeExpandable(const expansion::ExpandableObject* door);
  static std::string describeRoom(const expansion::CompleteExpansionRoom* room);
  static bool closesBacktrackCycle(const MazeListElement& listElement, const MazeSearchElement& section);

 private:
  bool init(const board::model::items::ItemSet& startItems, const board::model::items::ItemSet& destinationItems);
  bool fanoutMayStopAt(const MazeListElement& listElement);
  bool isFarFromFirstPlaneDrill(const MazeListElement& listElement) const;
  bool everyViaThroughPlaneReachesAnActiveLayer(int fromLayer, int planeLayer) const;
  bool expandToRoomDoors(const MazeListElement& listElement);
  bool expandToTargetDoors(const MazeListElement& listElement, bool nextRoomIsThick, bool currentDoorIsSmall,
                           const geometry::planar::FloatPoint& shapeEntryMiddle);
  bool expandToDoor(const std::shared_ptr<expansion::ExpansionDoor>& toDoor, const MazeListElement& listElement,
                    int addCosts, bool nextRoomIsThick, MazeSearchElement::Adjustment adjustment);
  bool doorIsSmall(const expansion::ExpansionDoor& door, double traceWidth) const;
  bool expandToDoorSection(const expansion::ExpandableObjectPtr& door, int sectionIndex,
                           const std::optional<geometry::planar::FloatLine>& shapeEntry,
                           const MazeListElement& fromElement, int addCosts,
                           MazeSearchElement::Adjustment adjustment);
  bool roomShapeIsThick(expansion::ObstacleExpansionRoom& obstacleRoom);
  bool shoveTraceRoom(const MazeListElement& listElement, expansion::ObstacleExpansionRoom& obstacleRoom);
  double checkNeckDownAtDestPin(const expansion::CompleteExpansionRoom& room) const;

  std::optional<MazeListElement> firstPlaneDrill_;
  std::unique_ptr<MazeExpansionEngine> expansionEngine_;
  std::unique_ptr<MazeRipupResolver> ripupResolver_;
  expansion::ExpandableObjectPtr destinationDoor_;
  int sectionNoOfDestinationDoor_ = 0;
  std::optional<FailureReason> failureReason_;
  bool initialized_ = false;
};

/// Port of MazeExpansionEngine: the via / drill expansion of the maze search.
class MazeExpansionEngine {
 public:
  explicit MazeExpansionEngine(MazeSearchEngine& search) : search_(search) {}

  void expandToDrill(const std::shared_ptr<drill::ExpansionDrill>& drill, const MazeListElement& fromElement,
                     int addCosts);
  void expandToDrillPage(const std::shared_ptr<drill::DrillPage>& drillPage, const MazeListElement& fromElement);
  void expandToDrillsOfPage(const MazeListElement& fromElement);
  void expandToOtherLayers(const MazeListElement& listElement);

 private:
  MazeSearchEngine& search_;
};

/// Port of MazeRipupResolver: the rip-up cost calculation of the maze search.
class MazeRipupResolver {
 public:
  explicit MazeRipupResolver(MazeSearchEngine& search) : search_(search) {}

  static double calcFanoutViaRipupCostFactor(board::model::items::Trace& trace);
  /// The rip-up costs of obstacleItem; -1 if it cannot be ripped.
  int checkRipup(const MazeListElement& listElement, board::model::items::Item& obstacleItem, bool doorIsSmall);
  bool checkLeavingRippedItem(const MazeListElement& listElement);

 private:
  bool enterThroughSmallDoor(const MazeListElement& listElement, board::model::items::Item& ignoreItem);
  static constexpr double FANOUT_COST_CONSTANT = 20000;
  MazeSearchEngine& search_;
};

}  // namespace freerouting::autoroute::maze
