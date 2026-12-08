// Port of app.freerouting.rules.Net and Nets (the board queries of Net are implemented in
// board/facade/NetBoardQueries.cpp).
#include "freerouting/rules/Net.hpp"

#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"
#include "freerouting/rules/NetClass.hpp"

namespace freerouting::rules {

using logger::FRLogger;

namespace {
int compareInt(int a, int b) { return (a < b) ? -1 : ((a == b) ? 0 : 1); }
}  // namespace

Net::Net(std::string name, int subnetNumber, int number, Nets* netList, bool containsPlane)
    : name(std::move(name)),
      subnetNumber(subnetNumber),
      netNumber(number),
      netList(netList),
      containsPlane_(containsPlane),
      netClass_(netList->rules()->getDefaultNetClass()) {}

int Net::compareTo(const Net& other) const {
  int res = javaCompareToIgnoreCase(name, other.name);
  if (res != 0) return res;
  res = javaCompareTo(name, other.name);
  if (res != 0) return res;
  res = compareInt(subnetNumber, other.subnetNumber);
  if (res != 0) return res;
  return compareInt(netNumber, other.netNumber);
}

bool Net::isRoutedFirst() const { return netClass_ != nullptr && netClass_->isRoutedFirst; }

double Net::getMinimumTraceLength() const {
  if (lengthConstraint_ && lengthConstraint_->hasMin()) return lengthConstraint_->minLength;
  return netClass_ != nullptr ? netClass_->getMinimumTraceLength() : 0.0;
}

void Net::setMinimumTraceLength(double value) {
  double currentMax = lengthConstraint_ ? lengthConstraint_->maxLength : 0.0;
  lengthConstraint_ = NetLengthConstraint{value, currentMax};
}

double Net::getMaximumTraceLength() const {
  if (lengthConstraint_ && lengthConstraint_->hasMax()) return lengthConstraint_->maxLength;
  return netClass_ != nullptr ? netClass_->getMaximumTraceLength() : 0.0;
}

void Net::setMaximumTraceLength(double value) {
  double currentMin = lengthConstraint_ ? lengthConstraint_->minLength : 0.0;
  lengthConstraint_ = NetLengthConstraint{currentMin, value};
}

NetMeanderConstraint Net::getMeanderConstraint() const {
  if (meanderConstraint_ && meanderConstraint_->isConstrained()) return *meanderConstraint_;
  if (netClass_ != nullptr && netClass_->hasMeanderConstraint()) {
    return netClass_->getMeanderConstraint();
  }
  if (netList != nullptr && netList->rules() != nullptr) {
    return netList->rules()->getMeanderConstraint(this);
  }
  return NetMeanderConstraint::UNCONSTRAINED();
}

// ---------------------------------------------------------------- Nets

Net* Nets::get(const std::string& name, int subnetNumber) const {
  for (const auto& n : nets_) {
    if (n != nullptr && n->subnetNumber == subnetNumber && name == n->name) return n.get();
  }
  return nullptr;
}

std::vector<Net*> Nets::get(const std::string& name) const {
  std::vector<Net*> result;
  for (const auto& n : nets_) {
    if (n != nullptr && name == n->name) result.push_back(n.get());
  }
  return result;
}

Net* Nets::get(int netNumber) const {
  if (netNumber < 1 || netNumber > maxNetNumber()) return nullptr;
  Net* result = nets_[static_cast<size_t>(netNumber - 1)].get();
  if (result != nullptr && result->netNumber != netNumber) {
    FRLogger::warn("Nets.get: inconsistent netNumber");
  }
  return result;
}

Net* Nets::newNet() {
  // Java uses the localized text "net#" from the NetClasses resource bundle.
  return add("net#" + std::to_string(nets_.size() + 1), 1, false);
}

Net* Nets::add(const std::string& name, int subnetNumber, bool containsPlane) {
  int newNetNo = maxNetNumber() + 1;
  if (newNetNo >= max_legal_net_number) FRLogger::warn("Nets.add_net: maxNetNo out of range");
  nets_.push_back(std::make_unique<Net>(name, subnetNumber, newNetNo, this, containsPlane));
  return nets_.back().get();
}

}  // namespace freerouting::rules
