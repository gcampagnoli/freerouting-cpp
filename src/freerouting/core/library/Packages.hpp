#pragma once
// Port of app.freerouting.core.library.Packages

#include "freerouting/core/library/Package.hpp"

#include <memory>
#include <string>
#include <vector>

namespace freerouting::core::library {

class Padstacks;

/// Describes a library of component packages. Owns them.
class Packages {
 public:
  explicit Packages(Padstacks& padstackList) : padstackList(padstackList) {}
  Packages(const Packages&) = delete;
  Packages& operator=(const Packages&) = delete;

  Padstacks& padstackList;

  /// Package with name and side. Falls back to the other side, to a case-insensitive match and
  /// to the base name without a "::<n>" suffix, as in Java. nullptr if none.
  Package* get(const std::string& name, bool isFront) const;
  /// Package with packageId (1-based). Throws std::out_of_range if out of range (as Java).
  Package* get(int packageId) const;

  int count() const { return static_cast<int>(packages_.size()); }

  Package* add(const std::string& name, std::vector<Package::Pin> pins,
               std::vector<geometry::planar::ShapePtr> outline, std::vector<double> outlineWidths,
               std::vector<bool> outlineIsClosed, std::vector<Package::Keepout> keepouts,
               std::vector<Package::Keepout> viaKeepouts,
               std::vector<Package::Keepout> placeKeepoutArr, bool isFront);
  /// Adds a package with a generated name ("Package#n") and no outline or keepouts.
  Package* add(std::vector<Package::Pin> pins);

 private:
  std::vector<std::unique_ptr<Package>> packages_;
};

}  // namespace freerouting::core::library
