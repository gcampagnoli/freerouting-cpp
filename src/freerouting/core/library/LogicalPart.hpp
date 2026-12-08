#pragma once
// Port of app.freerouting.core.library.LogicalPart and LogicalParts

#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace freerouting::core::library {

/// Describes a logical part (gate and pin swap information). printInfo (GUI) is not ported yet.
class LogicalPart {
 public:
  /// Describes a pin of a logical part.
  struct PartPin {
    int pinIndex;
    std::string pinName;
    std::string gateName;
    /// Gates with the same nonzero swap code are swappable.
    int gateSwapCode;
    std::string gatePinName;
    /// Pins of a gate with the same nonzero swap code are swappable.
    int gatePinSwapCode;

    int compareTo(const PartPin& other) const { return this->pinIndex - other.pinIndex; }
  };

  LogicalPart(std::string name, int id, std::vector<PartPin> partPinArr)
      : name(std::move(name)), id(id), partPinArr_(std::move(partPinArr)) {}

  const std::string name;
  const int id;

  int pinCount() const { return static_cast<int>(partPinArr_.size()); }

  /// Pin number pinIndex; nullptr if out of range.
  const PartPin* getPin(int pinIndex) const {
    if (pinIndex < 0 || pinIndex >= pinCount()) {
      logger::FRLogger::warn("LogicalPart.getPin: pinIndex out of range");
      return nullptr;
    }
    return &partPinArr_[static_cast<size_t>(pinIndex)];
  }

 private:
  const std::vector<PartPin> partPinArr_;
};

/// The logical parts of a board. Owns them.
class LogicalParts {
 public:
  /// Adds a logical part; the pins are sorted by pin index.
  LogicalPart* add(const std::string& name, std::vector<LogicalPart::PartPin> partPinArr);

  /// Part with name (exact match first, then ignoring case); nullptr if none.
  LogicalPart* get(const std::string& name) const;
  /// Part with partId (1-based); nullptr if out of range.
  LogicalPart* get(int partId) const;

  int count() const { return static_cast<int>(partArr_.size()); }

 private:
  std::vector<std::unique_ptr<LogicalPart>> partArr_;
};

}  // namespace freerouting::core::library
