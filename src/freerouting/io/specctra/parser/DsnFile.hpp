#pragma once
// Port of app.freerouting.io.specctra.parser.DsnFile: helpers for reading Specctra DSN files and
// post-processing of the board read.

#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::io::specctra::parser {

class DsnFile {
 public:
  static constexpr char CLASS_CLEARANCE_SEPARATOR = '-';

  enum class ReadResult { OK, OUTLINE_MISSING, ERROR };

  /// Converts board keepouts lying inside through-hole pads (plated slots) into via keepouts.
  static int convertPlatedSlotKeepouts(board::facade::BasicBoard* routingBoard);
  /// Removes unnamed board keepouts enclosing the center of a routable SMD pin.
  static int removePinEnclosingKeepouts(board::facade::BasicBoard* routingBoard);
  /// Marks large copper pours on signal layers as planes; true if a net was changed.
  static bool adjustPlaneAutorouteSettings(board::facade::BasicBoard* routingBoard);

  static bool readOnOffScope(IJFlexScanner& scanner);
  static int readIntegerScope(IJFlexScanner& scanner);
  static double readFloatScope(IJFlexScanner& scanner);
  /// Java never returns null here (IOException cannot happen).
  static std::string readStringScope(IJFlexScanner& scanner);
  /// nullopt where Java returns null.
  static std::optional<std::vector<std::string>> readStringListScope(IJFlexScanner& scanner);

  DsnFile() = delete;
};

}  // namespace freerouting::io::specctra::parser
