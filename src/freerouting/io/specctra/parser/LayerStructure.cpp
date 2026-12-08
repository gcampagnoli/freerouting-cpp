#include "freerouting/io/specctra/parser/LayerStructure.hpp"

#include "freerouting/board/model/structure/LayerStructure.hpp"

#include <algorithm>

namespace freerouting::io::specctra::parser {

const LayerPtr Layer::PCB = std::make_shared<Layer>("pcb", -1, false);
const LayerPtr Layer::SIGNAL = std::make_shared<Layer>("signal", -1, true);

LayerStructure::LayerStructure(const board::model::structure::LayerStructure& boardLayerStructure) {
  for (std::size_t i = 0; i < boardLayerStructure.layers.size(); i++) {
    const auto& boardLayer = boardLayerStructure.layers[i];
    layers.push_back(std::make_shared<Layer>(boardLayer.name, static_cast<int>(i), boardLayer.isSignal,
                                             std::list<std::string>{}, boardLayer.zMm));
  }
}

int LayerStructure::getNo(const std::string& name) const {
  for (std::size_t i = 0; i < layers.size(); i++) {
    if (name == layers[i]->name) {
      return static_cast<int>(i);
    }
  }
  if (name.find("Top") != std::string::npos) {
    return 0;
  }
  if (name.find("Bottom") != std::string::npos) {
    return static_cast<int>(layers.size()) - 1;
  }
  return -1;
}

int LayerStructure::signalLayerCount() const {
  int result = 0;
  for (const auto& layer : layers) {
    if (layer->isSignal) ++result;
  }
  return result;
}

bool LayerStructure::containsPlane(const std::string& netName) const {
  for (const auto& layer : layers) {
    if (!layer->isSignal &&
        std::find(layer->netNames.begin(), layer->netNames.end(), netName) != layer->netNames.end()) {
      return true;
    }
  }
  return false;
}

}  // namespace freerouting::io::specctra::parser
