#pragma once
// Port of app.freerouting.io.specctra.parser.Net (net of a Specctra DSN netlist).
// Deferred with the DSN writer: writeScope, writeCircuit, writeMeanderProperties, writePin.

#include "freerouting/java_string.hpp"

#include <optional>
#include <set>
#include <string>

namespace freerouting::datastructures {
class IdentifierType;
class IndentFileWriter;
}  // namespace freerouting::datastructures

namespace freerouting::rules {
class Net;
}

namespace freerouting::io::specctra::parser {

class Net {
 public:
  struct Id {
    std::string name;
    int subnetNumber;

    Id(std::string name, int subnetNumber) : name(std::move(name)), subnetNumber(subnetNumber) {}
    int compareTo(const Id& other) const {
      int result = javaCompareTo(name, other.name);
      if (result == 0) result = subnetNumber - other.subnetNumber;
      return result;
    }
    bool operator<(const Id& other) const { return compareTo(other) < 0; }
  };

  struct Pin {
    std::string componentName;
    std::string pinName;

    Pin(std::string componentName, std::string pinName)
        : componentName(std::move(componentName)), pinName(std::move(pinName)) {}
    int compareTo(const Pin& other) const {
      int result = javaCompareTo(componentName, other.componentName);
      if (result == 0) result = javaCompareTo(pinName, other.pinName);
      return result;
    }
    bool operator<(const Pin& other) const { return compareTo(other) < 0; }
    std::string toString() const { return "Pin{" + componentName + '-' + pinName + '}'; }
  };

  const Id id;

  explicit Net(Id netId) : id(std::move(netId)) {}

  /// nullptr where Java returns null (pins never set).
  const std::set<Pin>* getPins() const { return pinList_ ? &*pinList_ : nullptr; }
  template <class Collection>
  void setPins(const Collection& pins) {
    pinList_.emplace(pins.begin(), pins.end());
  }

  static void writeNetId(const rules::Net& net, datastructures::IndentFileWriter& file,
                         const datastructures::IdentifierType& identifierType);

 private:
  std::optional<std::set<Pin>> pinList_;
};

}  // namespace freerouting::io::specctra::parser
