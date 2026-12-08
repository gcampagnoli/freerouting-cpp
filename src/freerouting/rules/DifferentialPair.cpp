// Port of app.freerouting.rules.DifferentialPair and DifferentialPairs
#include "freerouting/rules/DifferentialPair.hpp"

#include "freerouting/java_string.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <stdexcept>

namespace freerouting::rules {

DifferentialPair::DifferentialPair(Net* positiveNet, Net* negativeNet, std::string baseName,
                                   double coupledSpacing, double maxSkew)
    : positiveNet_(positiveNet),
      negativeNet_(negativeNet),
      baseName_(std::move(baseName)),
      coupledSpacing_(coupledSpacing < 0.0 ? 0.0 : coupledSpacing),
      maxSkew_(maxSkew < 0.0 ? 0.0 : maxSkew) {
  if (positiveNet == nullptr) throw std::invalid_argument("positiveNet cannot be null");
  if (negativeNet == nullptr) throw std::invalid_argument("negativeNet cannot be null");
  if (positiveNet == negativeNet) {
    throw std::invalid_argument("positiveNet and negativeNet cannot be the same net: " +
                                positiveNet->name);
  }
}

bool DifferentialPair::contains(const Net* net) const {
  if (net == nullptr) return false;
  return positiveNet_ == net || negativeNet_ == net || positiveNet_->name == net->name ||
         negativeNet_->name == net->name;
}

Net* DifferentialPair::getPartner(const Net* net) const {
  if (net == nullptr) return nullptr;
  if (positiveNet_ == net || positiveNet_->name == net->name) return negativeNet_;
  if (negativeNet_ == net || negativeNet_->name == net->name) return positiveNet_;
  return nullptr;
}

bool DifferentialPair::isPositive(const Net* net) const {
  return net != nullptr && (positiveNet_ == net || positiveNet_->name == net->name);
}

bool DifferentialPair::isNegative(const Net* net) const {
  return net != nullptr && (negativeNet_ == net || negativeNet_->name == net->name);
}

// ---------------------------------------------------------------- DifferentialPairs

bool DifferentialPairs::hasSameIdentity(const DifferentialPair& a, const DifferentialPair& b) {
  return a.baseName() == b.baseName() && a.positiveNet() == b.positiveNet() &&
         a.negativeNet() == b.negativeNet();
}

const DifferentialPair* DifferentialPairs::findByName(const std::string& baseName) const {
  for (const auto& [key, pair] : pairsByName_) {
    if (key == baseName) return &pair;
  }
  return nullptr;
}

void DifferentialPairs::add(const DifferentialPair& pair) {
  std::lock_guard lock(mutex_);
  const DifferentialPair* existingByName = findByName(pair.baseName());
  if (existingByName != nullptr && !hasSameIdentity(*existingByName, pair)) {
    throw std::invalid_argument("Differential pair " + pair.baseName() +
                                " is already registered with different nets (" +
                                existingByName->positiveNet()->name + ", " +
                                existingByName->negativeNet()->name + ")");
  }
  checkNetAvailability(pair.positiveNet(), pair);
  checkNetAvailability(pair.negativeNet(), pair);
  bool replaced = false;
  for (auto& [key, p] : pairsByName_) {
    if (key == pair.baseName()) {
      p = pair;  // LinkedHashMap.put keeps the insertion position
      replaced = true;
      break;
    }
  }
  if (!replaced) pairsByName_.emplace_back(pair.baseName(), pair);
  indexSubnets(pair.positiveNet(), pair.baseName());
  indexSubnets(pair.negativeNet(), pair.baseName());
}

void DifferentialPairs::checkNetAvailability(const Net* net, const DifferentialPair& pair) const {
  if (net == nullptr) return;
  auto check = [this, &pair](const Net* n) {
    auto it = pairsByNetNumber_.find(n->netNumber);
    if (it == pairsByNetNumber_.end()) return;
    const DifferentialPair* existing = findByName(it->second);
    if (existing != nullptr && !hasSameIdentity(*existing, pair)) {
      throw std::invalid_argument("Net " + n->name + " is already registered in pair " +
                                  existing->baseName());
    }
  };
  check(net);
  if (net->netList != nullptr) {
    for (const Net* subnet : net->netList->get(net->name)) check(subnet);
  }
}

void DifferentialPairs::indexSubnets(const Net* net, const std::string& baseName) {
  if (net == nullptr) return;
  pairsByNetNumber_[net->netNumber] = baseName;
  if (net->netList != nullptr) {
    for (const Net* subnet : net->netList->get(net->name)) {
      pairsByNetNumber_[subnet->netNumber] = baseName;
    }
  }
}

void DifferentialPairs::removeSubnets(const Net* net) {
  if (net == nullptr) return;
  pairsByNetNumber_.erase(net->netNumber);
  if (net->netList != nullptr) {
    for (const Net* subnet : net->netList->get(net->name)) pairsByNetNumber_.erase(subnet->netNumber);
  }
}

const DifferentialPair* DifferentialPairs::get(const std::string& baseName) const {
  std::lock_guard lock(mutex_);
  if (const DifferentialPair* exact = findByName(baseName)) return exact;
  for (const auto& [key, pair] : pairsByName_) {
    if (javaEqualsIgnoreCase(key, baseName)) return &pair;
  }
  return nullptr;
}

const DifferentialPair* DifferentialPairs::findForNet(const Net* net) const {
  if (net == nullptr) return nullptr;
  return findForNet(net->netNumber);
}

const DifferentialPair* DifferentialPairs::findForNet(int netNumber) const {
  std::lock_guard lock(mutex_);
  auto it = pairsByNetNumber_.find(netNumber);
  return it == pairsByNetNumber_.end() ? nullptr : findByName(it->second);
}

bool DifferentialPairs::remove(const DifferentialPair& pair) {
  std::lock_guard lock(mutex_);
  for (auto it = pairsByName_.begin(); it != pairsByName_.end(); ++it) {
    if (it->first == pair.baseName() && hasSameIdentity(it->second, pair)) {
      DifferentialPair existing = it->second;
      pairsByName_.erase(it);
      removeSubnets(existing.positiveNet());
      removeSubnets(existing.negativeNet());
      return true;
    }
  }
  return false;
}

std::vector<DifferentialPair> DifferentialPairs::all() const {
  std::lock_guard lock(mutex_);
  std::vector<DifferentialPair> result;
  for (const auto& [key, pair] : pairsByName_) result.push_back(pair);
  return result;
}

int DifferentialPairs::count() const {
  std::lock_guard lock(mutex_);
  return static_cast<int>(pairsByName_.size());
}

bool DifferentialPairs::isEmpty() const { return count() == 0; }

void DifferentialPairs::clear() {
  std::lock_guard lock(mutex_);
  pairsByName_.clear();
  pairsByNetNumber_.clear();
}

}  // namespace freerouting::rules
