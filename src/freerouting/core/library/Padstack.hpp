#pragma once
// Port of app.freerouting.core.library.Padstack

#include "freerouting/core/library/PadOval.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <optional>
#include <string>
#include <vector>

namespace freerouting::core::library {

class Padstacks;

/// Describes padstack masks for pins or vias located at the origin.
///
/// Owned by Padstacks; referenced elsewhere by pointer. printInfo (GUI) is not ported yet.
class Padstack {
 public:
  const std::string name;
  const int id;
  const bool attachAllowed;
  /// If false, the layers of the padstack are mirrored, if it is placed on the back side.
  const bool placedAbsolute;
  /// True if the original pad geometry is not convex (e.g. custom polygon pads).
  bool hasNonConvexGeometry = false;
  /// True for mechanical holes without copper.
  bool holeOnly = false;
  /// Drill radius from the DSN, if given.
  std::optional<double> explicitDrillRadius;

  /// Java Comparable<Padstack>: name ignoring case, then name, then id.
  int compareTo(const Padstack& other) const;

  std::optional<double> getExplicitDrillRadius() const { return explicitDrillRadius; }
  void setExplicitDrillRadius(std::optional<double> r) {
    explicitDrillRadius = r;
    cachedDrillRadius_.reset();
  }

  /// Drill radius: explicit, or derived from the KiCad padstack name ("..._outer:drill_..."),
  /// or 0.45 * the smallest pad radius.
  double getDrillRadius() const;

  /// Shape on layer; nullptr if none or out of range.
  geometry::planar::ConvexShapePtr getShape(int layer) const;
  /// Oval on layer; nullptr if none.
  const PadOval* getOval(int layer) const;
  void setOvals(std::vector<std::optional<PadOval>> ovals) { ovals_ = std::move(ovals); }

  /// Auxiliary shapes on layer (non-convex pads split into convex pieces); empty if none.
  const std::vector<geometry::planar::ConvexShapePtr>& getAuxiliaryShapes(int layer) const;
  bool hasAuxiliaryShapes() const;
  bool hasNonConvexGeometryOrAux() const { return hasNonConvexGeometry || hasAuxiliaryShapes(); }

  /// First layer with a shape.
  int fromLayer() const;
  /// Last layer with a shape.
  int toLayer() const;
  /// Number of layers of the board (length of the shape array).
  int boardLayerCount() const { return static_cast<int>(shapes_.size()); }

  std::string toString() const { return name; }

  /// Preferred exit directions of traces on layer (only for box and octagon shapes).
  std::vector<geometry::planar::DirectionPtr> getTraceExitDirections(int layer,
                                                                     double factor) const;

  const Padstacks& padstackList() const { return padstackList_; }

 private:
  friend class Padstacks;
  Padstack(std::string name, int id, std::vector<geometry::planar::ConvexShapePtr> shapes,
           std::vector<std::vector<geometry::planar::ConvexShapePtr>> auxiliaryShapes,
           bool isDrillable, bool placedAbsolute, const Padstacks& padstackList);

  double getSmallestRadius() const;

  const std::vector<geometry::planar::ConvexShapePtr> shapes_;
  const std::vector<std::vector<geometry::planar::ConvexShapePtr>> auxiliaryShapes_;
  std::vector<std::optional<PadOval>> ovals_;
  const Padstacks& padstackList_;
  mutable std::optional<double> cachedDrillRadius_;
};

}  // namespace freerouting::core::library
