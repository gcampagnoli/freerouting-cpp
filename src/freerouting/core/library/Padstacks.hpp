#pragma once
// Port of app.freerouting.core.library.Padstacks

#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/core/library/Padstack.hpp"

#include <memory>
#include <string>
#include <vector>

namespace freerouting::core::library {

/// Describes a library of padstacks for pins or vias. Owns its padstacks.
class Padstacks {
 public:
  explicit Padstacks(board::model::structure::LayerStructurePtr layerStructure)
      : boardLayerStructure(std::move(layerStructure)) {}
  Padstacks(const Padstacks&) = delete;
  Padstacks& operator=(const Padstacks&) = delete;

  const board::model::structure::LayerStructurePtr boardLayerStructure;

  /// Padstack with the given name (exact match first, then ignoring case); nullptr if none.
  Padstack* get(const std::string& name) const;
  /// Padstack with the given id (1-based); nullptr if out of range.
  Padstack* get(int padstackId) const;

  int count() const { return static_cast<int>(padstacks_.size()); }

  double getMaxDrillRadius() const;

  Padstack* add(const std::string& name, std::vector<geometry::planar::ConvexShapePtr> shapes,
                std::vector<std::vector<geometry::planar::ConvexShapePtr>> auxiliaryShapes,
                bool drillAllowed, bool placedAbsolute);
  Padstack* add(const std::string& name, std::vector<geometry::planar::ConvexShapePtr> shapes,
                bool drillAllowed, bool placedAbsolute);
  /// Adds a padstack with a generated name ("padstack#n").
  Padstack* add(std::vector<geometry::planar::ConvexShapePtr> shapes);
  Padstack* add(std::vector<geometry::planar::ConvexShapePtr> shapes,
                std::vector<std::vector<geometry::planar::ConvexShapePtr>> auxiliaryShapes);
  /// Adds a padstack with the same shape on the layers fromLayer..toLayer.
  Padstack* add(const geometry::planar::ConvexShapePtr& shape, int fromLayer, int toLayer);

 private:
  std::vector<std::unique_ptr<Padstack>> padstacks_;
};

}  // namespace freerouting::core::library
