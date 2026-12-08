#pragma once
// Port of app.freerouting.io.specctra.parser.LayerStructure

#include "freerouting/io/specctra/parser/Layer.hpp"

#include <string>
#include <vector>

namespace freerouting::board::model::structure {
class LayerStructure;
}

namespace freerouting::io::specctra::parser {

class LayerStructure {
 public:
  std::vector<LayerPtr> layers;

  explicit LayerStructure(std::vector<LayerPtr> layerList) : layers(std::move(layerList)) {}
  explicit LayerStructure(const board::model::structure::LayerStructure& boardLayerStructure);

  /// Index of the layer with the given name; "Top"/"Bottom" substrings map to the outer layers;
  /// -1 if not found.
  int getNo(const std::string& name) const;
  int signalLayerCount() const;
  bool containsPlane(const std::string& netName) const;
};

}  // namespace freerouting::io::specctra::parser
