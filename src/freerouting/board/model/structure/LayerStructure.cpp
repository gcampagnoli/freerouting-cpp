// Port of app.freerouting.board.model.structure.LayerStructure
#include "freerouting/board/model/structure/LayerStructure.hpp"

#include <cmath>

namespace freerouting::board::model::structure {

int LayerStructure::getNo(const std::string& name) const {
  for (size_t i = 0; i < layers.size(); i++) {
    if (name == layers[i].name) return static_cast<int>(i);
  }
  return -1;
}

int LayerStructure::getNo(const Layer& layer) const {
  for (size_t i = 0; i < layers.size(); i++) {
    if (&layer == &layers[i]) return static_cast<int>(i);
  }
  return -1;
}

int LayerStructure::signalLayerCount() const {
  int foundSignalLayers = 0;
  for (const Layer& l : layers) {
    if (l.isSignal) ++foundSignalLayers;
  }
  return foundSignalLayers;
}

const Layer& LayerStructure::getSignalLayer(int no) const {
  int foundSignalLayers = 0;
  for (const Layer& l : layers) {
    if (l.isSignal) {
      if (no == foundSignalLayers) return l;
      ++foundSignalLayers;
    }
  }
  return layers.back();
}

int LayerStructure::getSignalLayerNo(const Layer& layer) const {
  int foundSignalLayers = 0;
  for (const Layer& l : layers) {
    if (&l == &layer) return foundSignalLayers;
    if (l.isSignal) ++foundSignalLayers;
  }
  return -1;
}

int LayerStructure::getLayerNo(int signalLayerNo) const {
  return getNo(getSignalLayer(signalLayerNo));
}

std::optional<double> LayerStructure::getLayerZMm(int layerNo) const {
  if (layerNo < 0 || layerNo >= count()) return std::nullopt;
  return layers[static_cast<size_t>(layerNo)].zMm;
}

double LayerStructure::viaLengthMm(int firstLayer, int lastLayer) const {
  if (firstLayer < 0 || firstLayer >= count() || lastLayer < 0 || lastLayer >= count() ||
      firstLayer == lastLayer) {
    return 0.0;
  }
  const auto& zFirst = layers[static_cast<size_t>(firstLayer)].zMm;
  const auto& zLast = layers[static_cast<size_t>(lastLayer)].zMm;
  if (!zFirst || !zLast) return 0.0;
  return std::abs(*zLast - *zFirst);
}

}  // namespace freerouting::board::model::structure
