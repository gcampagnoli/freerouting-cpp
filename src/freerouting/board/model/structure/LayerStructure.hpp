#pragma once
// Port of app.freerouting.board.model.structure.LayerStructure

#include "freerouting/board/model/structure/Layer.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::model::structure {

/// Describes the layer structure of the board. Layers are compared by identity, as in Java;
/// the vector is const, so the addresses of its elements are stable.
class LayerStructure {
 public:
  explicit LayerStructure(std::vector<Layer> layers) : layers(std::move(layers)) {}
  LayerStructure(const LayerStructure&) = delete;
  LayerStructure& operator=(const LayerStructure&) = delete;

  const std::vector<Layer> layers;

  int count() const { return static_cast<int>(layers.size()); }

  /// Index of the layer with the given name; -1 if not found.
  int getNo(const std::string& name) const;
  /// Index of layer (identity); -1 if not found.
  int getNo(const Layer& layer) const;

  int signalLayerCount() const;
  /// Signal layer number no; the last layer if no is out of range (as in Java).
  const Layer& getSignalLayer(int no) const;
  /// Number of signal layers before layer; -1 if not found.
  int getSignalLayerNo(const Layer& layer) const;
  /// Layer index of the signal layer with number signalLayerNo.
  int getLayerNo(int signalLayerNo) const;

  std::optional<double> getLayerZMm(int layerNo) const;
  /// Physical length of a via between two layers in mm (0 if unknown).
  double viaLengthMm(int firstLayer, int lastLayer) const;
};

using LayerStructurePtr = std::shared_ptr<const LayerStructure>;

}  // namespace freerouting::board::model::structure
