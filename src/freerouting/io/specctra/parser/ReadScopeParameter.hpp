#pragma once
// Port of app.freerouting.io.specctra.parser.ReadScopeParameter (and of its board callback
// BoardParserCallback / MinimalBoardManager).
//
// The board created while reading is owned here until releaseBoard(). The observers and the id
// generator are moved into the board's Communication when the board is created.
// getCurrentRoutingJob() of the Java callback always returns null and is not ported.

#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/ComponentPlacement.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/NetList.hpp"
#include "freerouting/io/specctra/parser/PartLibrary.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <array>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
class RoutingBoard;
}  // namespace freerouting::board::facade
namespace freerouting::board::model::items {
class ConductionArea;
}
namespace freerouting::board::model::structure {
class LayerStructure;
}
namespace freerouting::board::state {
class BoardObservers;
}
namespace freerouting::datastructures {
class IdGenerator;
}
namespace freerouting::rules {
class BoardRules;
}

namespace freerouting::io::specctra::parser {

/// Java MinimalBoardManager (BoardParserCallback).
class BoardHandling {
 public:
  BoardHandling();
  ~BoardHandling();
  board::facade::RoutingBoard* getRoutingBoard() const { return board_.get(); }
  void createBoard(geometry::planar::IntBoxPtr boundingBox,
                   std::shared_ptr<const board::model::structure::LayerStructure> layerStructure,
                   const std::vector<geometry::planar::PolylineShapePtr>& outlineShapes,
                   const std::optional<std::string>& outlineClearanceClassName,
                   std::unique_ptr<rules::BoardRules> rules,
                   std::unique_ptr<board::state::Communication> boardCommunication);
  std::unique_ptr<board::facade::RoutingBoard> releaseBoard();

 private:
  std::unique_ptr<board::facade::RoutingBoard> board_;
};

/// Default parameter type used while reading a Specctra dsn file.
class ReadScopeParameter {
 public:
  struct PlaneInfo {
    /// nullopt where Java has a null area.
    std::optional<Shape::ReadAreaScopeResult> area;
    std::string netName;
  };

  IJFlexScanner& scanner;
  BoardHandling boardHandling;
  NetList netlist;
  /// Moved into the board communication when the board is created.
  std::unique_ptr<board::state::BoardObservers> observers;
  std::unique_ptr<datastructures::IdGenerator> idGenerator;
  const bool canonicalPlacementOrder;
  std::vector<std::string> warnings;
  std::list<PlaneInfo> planeList;
  /// Java LinkedHashMap<String, LinkedHashSet<String>>: layer name → net names, insertion order.
  std::vector<std::pair<std::string, std::vector<std::string>>> polygonWireNetsByLayer;
  bool wiringIsRead = true;
  std::vector<board::model::items::ConductionArea*> planesWithInheritedClearance;
  std::list<ComponentPlacement> placementList;
  std::list<std::array<std::string, 2>> constants;
  /// nullopt where Java has null.
  std::optional<std::list<std::string>> viaPadstackNames;
  bool viaAtSmdAllowed = false;
  board::model::structure::AngleRestriction snapAngle =
      board::model::structure::AngleRestriction::FORTYFIVE_DEGREE;
  std::list<PartLibrary::LogicalPartMapping> logicalPartMappings;
  std::list<PartLibrary::LogicalPart> logicalParts;
  std::string stringQuote = "\"";
  std::optional<std::string> hostCad;
  std::optional<std::string> hostVersion;
  bool dsnFileGeneratedByHost = true;
  bool boardOutlineOk = true;
  std::optional<board::state::Communication::SpecctraParserInfo::WriteResolution> writeResolution;
  std::optional<CoordinateTransform> coordinateTransform;
  std::unique_ptr<LayerStructure> layerStructure;
  std::optional<settings::RouterSettings> autorouteSettings;
  board::model::structure::Unit unit = board::model::structure::Unit::MIL;
  int resolution = 100;

  ReadScopeParameter(IJFlexScanner& scanner, std::unique_ptr<board::state::BoardObservers> observers,
                     std::unique_ptr<datastructures::IdGenerator> idGenerator,
                     bool canonicalPlacementOrder = true);
  ~ReadScopeParameter();

  board::facade::BasicBoard* getBoard() const;
  const std::vector<std::string>& getWarnings() const { return warnings; }

  /// The net names of polygon wires on the layer; nullptr if none.
  const std::vector<std::string>* polygonWireNets(const std::string& layerName) const {
    for (const auto& [layer, nets] : polygonWireNetsByLayer) {
      if (layer == layerName) return &nets;
    }
    return nullptr;
  }
};

}  // namespace freerouting::io::specctra::parser
