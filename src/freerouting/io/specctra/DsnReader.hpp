#pragma once
// Port of app.freerouting.io.specctra.DsnReader and DsnReadOptions

#include "freerouting/io/BoardReadResult.hpp"

#include <istream>
#include <memory>
#include <optional>
#include <string>

namespace freerouting::board::state {
class BoardObservers;
}
namespace freerouting::datastructures {
class IdGenerator;
}

namespace freerouting::io::specctra {

/// DsnReadOptions record.
struct DsnReadOptions {
  /// If true, components are inserted ordered by reference name (deterministic across exporters).
  bool canonicalPlacementOrder = true;

  static DsnReadOptions INPUT_ORDER() { return {false}; }
  static DsnReadOptions REFERENCE_NAME() { return {true}; }
  static DsnReadOptions DEFAULT() { return REFERENCE_NAME(); }
};

/// Reads Specctra DSN files into a routing board.
class DsnReader {
 public:
  DsnReader() = delete;

  /// Reads the whole stream. observers / idGenerator may be null (defaults are created).
  static BoardReadResult readBoard(std::istream& input, std::unique_ptr<board::state::BoardObservers> observers,
                                   std::unique_ptr<datastructures::IdGenerator> idGenerator,
                                   const std::optional<std::string>& designName = std::nullopt,
                                   const DsnReadOptions& options = DsnReadOptions::DEFAULT());
  /// Reads the DSN text.
  static BoardReadResult readBoard(const std::string& dsnText,
                                   std::unique_ptr<board::state::BoardObservers> observers,
                                   std::unique_ptr<datastructures::IdGenerator> idGenerator,
                                   const std::optional<std::string>& designName = std::nullopt,
                                   const DsnReadOptions& options = DsnReadOptions::DEFAULT());
  /// Reads only the header scopes (parser, resolution, structure) for metadata.
  static BoardReadResult readMetadata(std::istream& input);
};

}  // namespace freerouting::io::specctra
