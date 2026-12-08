#pragma once
// Port of app.freerouting.core.library.Package

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <string>
#include <vector>

namespace freerouting::core::library {

class Packages;

/// Component package templates describing the padstacks and relative locations of the pins and
/// the outline and keepouts. Owned by Packages. printInfo (GUI) is not ported yet.
class Package {
 public:
  /// Describes a pin padstack of a package.
  class Pin {
   public:
    Pin(std::string name, int padstackId, const geometry::planar::Vector& relativeLocation,
        double rotationInDegree);
    Pin(std::string name, int padstackId, geometry::planar::FloatPoint relativeLocation,
        double rotationInDegree);

    /// The name of the pin.
    std::string name;
    /// The id of the padstack of the pin.
    int padstackId;
    /// The (rounded) location of the pin relative to its package.
    geometry::planar::VectorPtr relativeLocation;
    /// The rotation of the pin relative to its package.
    double rotationInDegree;

    /// Exact (unrounded) relative location.
    geometry::planar::FloatPoint getExactRelativeLocation() const { return exactRelativeLocation_; }

   private:
    geometry::planar::FloatPoint exactRelativeLocation_;
  };

  /// Copper or via keepout of a package.
  struct Keepout {
    std::string name;
    geometry::planar::AreaPtr area;
    int layer;
  };

  const std::string name;
  /// The unique id of the package.
  const int id;
  /// The outline of the component (may be empty).
  const std::vector<geometry::planar::ShapePtr> outline;
  /// Line widths of the outline shapes (parallel to outline; may be empty).
  const std::vector<double> outlineWidths;
  /// Whether the outline shapes are closed (parallel to outline; may be empty).
  const std::vector<bool> outlineIsClosed;
  const std::vector<Keepout> keepouts;
  const std::vector<Keepout> viaKeepouts;
  const std::vector<Keepout> placeKeepoutArr;
  /// If false, the package is placed on the back side of the board.
  const bool isFront;

  Package(std::string name, int id, std::vector<Pin> pins,
          std::vector<geometry::planar::ShapePtr> outline, std::vector<double> outlineWidths,
          std::vector<bool> outlineIsClosed, std::vector<Keepout> keepouts,
          std::vector<Keepout> viaKeepouts, std::vector<Keepout> placeKeepoutArr, bool isFront,
          const Packages& packageList);

  /// Java Comparable<Package>: name ignoring case, then name, then id.
  int compareTo(const Package& other) const;

  /// Pin number pinIndex; nullptr if out of range.
  const Pin* getPin(int pinIndex) const;
  /// Index of the pin with the given name; -1 if not found.
  int getPinIndex(const std::string& name) const;
  int pinCount() const { return static_cast<int>(pins_.size()); }

  std::string toString() const { return name; }

  const Packages& packageList() const { return packageList_; }

 private:
  const std::vector<Pin> pins_;
  const Packages& packageList_;
};

}  // namespace freerouting::core::library
