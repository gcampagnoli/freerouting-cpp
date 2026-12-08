#pragma once
// Port of app.freerouting.io.specctra.SesWriter

#include <ostream>
#include <string>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::io::specctra {

/// Writes a Specctra session (.ses) file with the placement and the routes of a board.
class SesWriter {
 public:
  SesWriter() = delete;

  /// Throws SesNumberError (Java IOException) if a coordinate cannot be encoded.
  static void write(board::facade::BasicBoard& board, std::ostream& out, const std::string& designName);

  /// BigDecimal.valueOf(degrees).stripTrailingZeros().toPlainString()
  static std::string formatPlacementRotation(double degrees);
};

}  // namespace freerouting::io::specctra
