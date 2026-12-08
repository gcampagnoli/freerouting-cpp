#pragma once
// Port of app.freerouting.io.BoardReadResult and app.freerouting.io.BoardMetadata

#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/settings/RouterSettings.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::io {

/// Header data of a design file (BoardMetadata record).
struct BoardMetadata {
  std::optional<std::string> hostCad;
  std::optional<std::string> hostVersion;
  int layerCount = 0;
  board::model::structure::Unit unit = board::model::structure::Unit::MIL;
  int resolution = 0;
  board::model::structure::AngleRestriction snapAngle = board::model::structure::AngleRestriction::FORTYFIVE_DEGREE;
  std::optional<settings::RouterSettings> routerSettings;
};

/// Result of reading a board (Java sealed interface with the records Success, OutlineMissing,
/// ParseError and IoError). The result owns the board.
struct BoardReadResult {
  enum class Kind { SUCCESS, OUTLINE_MISSING, PARSE_ERROR, IO_ERROR };

  Kind kind = Kind::PARSE_ERROR;
  /// SUCCESS / OUTLINE_MISSING: the board (may be null for OUTLINE_MISSING and metadata reads).
  std::shared_ptr<board::facade::RoutingBoard> board;
  std::optional<BoardMetadata> metadata;
  std::vector<std::string> warnings;
  /// PARSE_ERROR: location and detail.
  std::string location;
  std::string detail;
  /// IO_ERROR: the error message.
  std::string ioError;

  bool isSuccess() const { return kind == Kind::SUCCESS; }

  static BoardReadResult success(std::shared_ptr<board::facade::RoutingBoard> board,
                                 std::optional<BoardMetadata> metadata, std::vector<std::string> warnings) {
    BoardReadResult r;
    r.kind = Kind::SUCCESS;
    r.board = std::move(board);
    r.metadata = std::move(metadata);
    r.warnings = std::move(warnings);
    return r;
  }
  static BoardReadResult outlineMissing(std::shared_ptr<board::facade::RoutingBoard> board,
                                        std::optional<BoardMetadata> metadata, std::vector<std::string> warnings) {
    BoardReadResult r = success(std::move(board), std::move(metadata), std::move(warnings));
    r.kind = Kind::OUTLINE_MISSING;
    return r;
  }
  static BoardReadResult parseError(std::string location, std::string detail) {
    BoardReadResult r;
    r.kind = Kind::PARSE_ERROR;
    r.location = std::move(location);
    r.detail = std::move(detail);
    return r;
  }
  static BoardReadResult ioErrorResult(std::string message) {
    BoardReadResult r;
    r.kind = Kind::IO_ERROR;
    r.ioError = std::move(message);
    return r;
  }
};

}  // namespace freerouting::io
