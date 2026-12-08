#pragma once
// Port of app.freerouting.board.state.Communication

#include "freerouting/board/actions/ItemIdGenerator.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/datastructures/IdGenerator.hpp"
#include "freerouting/java_string.hpp"

#include <array>
#include <cctype>
#include <memory>
#include <stdexcept>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::state {

/// Communication information to host systems or host design formats.
class Communication {
 public:
  using Unit = model::structure::Unit;

  /// Information from the Specctra parser needed for writing the session file.
  struct SpecctraParserInfo {
    struct WriteResolution {
      std::string charName;
      int positiveInt;
    };
    /// Character for quoting strings in the dsn file.
    std::string stringQuote;
    std::optional<std::string> hostCad;
    std::optional<std::string> hostVersion;
    /// (constant name, value) pairs from the dsn file.
    std::vector<std::array<std::string, 2>> constants;
    std::optional<WriteResolution> writeResolution;
    /// True if the dsn file was created by the host system (not by freerouting).
    bool dsnFileGeneratedByHost;
  };

  Communication(Unit unit, int resolution, SpecctraParserInfo specctraParserInfo,
                std::optional<io::CoordinateTransform> coordinateTransform,
                std::unique_ptr<datastructures::IdGenerator> idGenerator,
                std::unique_ptr<BoardObservers> observers)
      : coordinateTransform(std::move(coordinateTransform)),
        unit(unit),
        resolution(resolution),
        specctraParserInfo(std::move(specctraParserInfo)),
        idGenerator(std::move(idGenerator)),
        observers(std::move(observers)) {}

  /// Copy for RoutingBoard::deepCopy: same id counter, fresh observers (Java transient field,
  /// reset to a BoardObserverAdaptor by readObject).
  std::unique_ptr<Communication> copyForBoard() const {
    std::unique_ptr<datastructures::IdGenerator> generatorCopy;
    if (const auto* itemIds = dynamic_cast<const actions::ItemIdGenerator*>(idGenerator.get())) {
      generatorCopy = std::make_unique<actions::ItemIdGenerator>(*itemIds);
    } else {
      throw std::logic_error("Communication.copyForBoard: unsupported id generator");
    }
    return std::make_unique<Communication>(unit, resolution, specctraParserInfo, coordinateTransform,
                                           std::move(generatorCopy), std::make_unique<BoardObserverAdaptor>());
  }

  /// Default communication: mil, resolution 1, no host CAD.
  Communication()
      : Communication(Unit::MIL, 1, SpecctraParserInfo{"\"", {}, {}, {}, {}, false},
                      io::CoordinateTransform(1, 0, 0),
                      std::make_unique<actions::ItemIdGenerator>(),
                      std::make_unique<BoardObserverAdaptor>()) {}

  /// For transforming coordinates between the user and the board coordinate space.
  const std::optional<io::CoordinateTransform> coordinateTransform;
  /// The unit used for communication with the host system.
  const Unit unit;
  /// The resolution (unit parts per unit) used for communication with the host system.
  const int resolution;
  const SpecctraParserInfo specctraParserInfo;
  const std::unique_ptr<datastructures::IdGenerator> idGenerator;
  std::unique_ptr<BoardObservers> observers;

  bool hostCadIsFusion() const {
    if (!specctraParserInfo.hostCad) return false;
    std::string cad = javaToLowerCase(*specctraParserInfo.hostCad);
    return cad.find("fusion") != std::string::npos || cad.find("cadsoft") != std::string::npos ||
           cad.find("eagle") != std::string::npos;
  }

  bool hostCadIsKiCad() const {
    return specctraParserInfo.hostCad &&
           javaToLowerCase(*specctraParserInfo.hostCad).find("kicad") != std::string::npos;
  }

  /// True for KiCad version 5 or older.
  bool hostIsOldKicad() const {
    if (!specctraParserInfo.hostCad || !specctraParserInfo.hostVersion) return false;
    if (javaToLowerCase(*specctraParserInfo.hostCad).find("kicad") == std::string::npos) {
      return false;
    }
    const std::string& v = *specctraParserInfo.hostVersion;
    size_t b = 0;
    while (b < v.size() && !std::isdigit(static_cast<unsigned char>(v[b]))) ++b;
    if (b == v.size()) return false;
    size_t e = b;
    while (e < v.size() && std::isdigit(static_cast<unsigned char>(v[e]))) ++e;
    std::string digits = v.substr(b, e - b);
    // Java Integer.parseInt would throw for numbers beyond int; treat those as new versions.
    if (digits.size() > 9) return false;
    return std::stoi(digits) <= 5;
  }

  bool hostCadExists() const { return specctraParserInfo.hostCad.has_value(); }

  /// Resolution of the board in the given unit.
  double getResolution(Unit u) const {
    if (coordinateTransform) {
      return model::structure::scale(coordinateTransform->dsnToBoard(1), u, this->unit);
    }
    return model::structure::scale(resolution, u, this->unit);
  }

  /// Converts a physical value in unit to board units.
  double physicalToBoard(double value, Unit u) const {
    if (coordinateTransform) {
      return model::structure::scale(value * coordinateTransform->dsnToBoard(1), u, this->unit);
    }
    return model::structure::scale(value * resolution, u, this->unit);
  }
};

}  // namespace freerouting::board::state
