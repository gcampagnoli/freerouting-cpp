#pragma once
// Port of app.freerouting.io.specctra.parser.NetList

#include "freerouting/io/specctra/parser/Net.hpp"

#include <list>
#include <map>
#include <memory>

namespace freerouting::io::specctra::parser {

class NetList {
 public:
  bool contains(const Net::Id& netId) const { return nets_.count(netId) > 0; }
  /// The new net; nullptr if a net with this id already exists.
  Net* addNet(const Net::Id& netId) {
    if (nets_.count(netId) > 0) {
      return nullptr;
    }
    auto net = std::make_unique<Net>(netId);
    Net* result = net.get();
    nets_.emplace(netId, std::move(net));
    return result;
  }
  Net* getNet(const Net::Id& netId) const {
    auto it = nets_.find(netId);
    return it == nets_.end() ? nullptr : it->second.get();
  }
  std::list<Net*> getNets(const std::string& componentName, const std::string& pinName) const {
    std::list<Net*> result;
    Net::Pin searchPin(componentName, pinName);
    for (const auto& [id, net] : nets_) {
      const std::set<Net::Pin>* netPins = net->getPins();
      if (netPins != nullptr && netPins->count(searchPin) > 0) {
        result.push_back(net.get());
      }
    }
    return result;
  }

 private:
  std::map<Net::Id, std::unique_ptr<Net>> nets_;
};

}  // namespace freerouting::io::specctra::parser
