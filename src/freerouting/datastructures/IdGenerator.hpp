#pragma once
// Port of app.freerouting.datastructures.IdGenerator

namespace freerouting::datastructures {

/// Interface for creating unique identification numbers.
class IdGenerator {
 public:
  virtual ~IdGenerator() = default;

  /// Creates a new unique identification number.
  virtual int newId() = 0;

  /// Returns the maximum generated ID number so far.
  virtual int maxGeneratedId() const = 0;
};

}  // namespace freerouting::datastructures
