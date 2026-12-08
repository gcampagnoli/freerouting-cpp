#pragma once
// Port of app.freerouting.io.specctra.parser.Layer (layer data of a Specctra DSN file).
// Deferred with the DSN writer: writeScope.

#include <list>
#include <memory>
#include <optional>
#include <string>

namespace freerouting::io::specctra::parser {

class Layer;
/// Java Layer references are shared and compared by identity.
using LayerPtr = std::shared_ptr<Layer>;

class Layer {
 public:
  static const LayerPtr PCB;
  static const LayerPtr SIGNAL;

  const std::string name;
  const int no;
  const bool isSignal;
  /// Mutable, as the Java collection (Structure adds the plane net names).
  std::list<std::string> netNames;
  const std::optional<double> zMm;

  Layer(std::string name, int no, bool isSignal, std::list<std::string> netNames = {},
        std::optional<double> zMm = std::nullopt)
      : name(std::move(name)), no(no), isSignal(isSignal), netNames(std::move(netNames)), zMm(zMm) {}
};

}  // namespace freerouting::io::specctra::parser
