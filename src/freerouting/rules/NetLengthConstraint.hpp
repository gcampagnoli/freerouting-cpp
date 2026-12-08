#pragma once
// Port of app.freerouting.rules.NetLengthConstraint

namespace freerouting::rules {

/// Minimum / maximum trace length of a net (0 = unconstrained).
struct NetLengthConstraint {
  double minLength = 0.0;
  double maxLength = 0.0;

  static constexpr NetLengthConstraint UNCONSTRAINED() { return {0.0, 0.0}; }

  bool hasMin() const { return minLength > 0.0; }
  bool hasMax() const { return maxLength > 0.0; }
  bool isConstrained() const { return hasMin() || hasMax(); }

  double targetLength() const {
    if (hasMin() && hasMax()) return (minLength + maxLength) / 2.0;
    if (hasMin()) return minLength;
    if (hasMax()) return maxLength;
    return 0.0;
  }

  bool isSatisfied(double currentLength) const {
    if (hasMin() && currentLength < minLength) return false;
    if (hasMax() && currentLength > maxLength) return false;
    return true;
  }

  bool operator==(const NetLengthConstraint&) const = default;
};

}  // namespace freerouting::rules
