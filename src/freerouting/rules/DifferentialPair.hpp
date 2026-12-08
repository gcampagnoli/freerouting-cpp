#pragma once
// Port of app.freerouting.rules.DifferentialPair and DifferentialPairs

#include <list>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace freerouting::rules {

class Net;

/// A differential pair of two nets.
class DifferentialPair {
 public:
  /// Throws std::invalid_argument if a net is null or both nets are the same.
  DifferentialPair(Net* positiveNet, Net* negativeNet, std::string baseName,
                   double coupledSpacing = 0.0, double maxSkew = 0.0);

  Net* positiveNet() const { return positiveNet_; }
  Net* negativeNet() const { return negativeNet_; }
  const std::string& baseName() const { return baseName_; }
  double coupledSpacing() const { return coupledSpacing_; }
  double maxSkew() const { return maxSkew_; }

  /// True if net is one of the nets of the pair (by identity or by name).
  bool contains(const Net* net) const;
  /// The other net of the pair; nullptr if net is not in the pair.
  Net* getPartner(const Net* net) const;
  bool isPositive(const Net* net) const;
  bool isNegative(const Net* net) const;
  bool hasCoupledSpacing() const { return coupledSpacing_ > 0.0; }
  bool hasMaxSkew() const { return maxSkew_ > 0.0; }

  DifferentialPair withCoupledSpacing(double newSpacing) const {
    return {positiveNet_, negativeNet_, baseName_, newSpacing, maxSkew_};
  }
  DifferentialPair withMaxSkew(double newMaxSkew) const {
    return {positiveNet_, negativeNet_, baseName_, coupledSpacing_, newMaxSkew};
  }

  bool operator==(const DifferentialPair&) const = default;

 private:
  Net* positiveNet_;
  Net* negativeNet_;
  std::string baseName_;
  double coupledSpacing_;
  double maxSkew_;
};

/// The differential pairs of a board, indexed by base name (insertion ordered) and net number.
class DifferentialPairs {
 public:
  /// Registers pair; throws std::invalid_argument if its name or nets are used by another pair.
  void add(const DifferentialPair& pair);
  /// Pair with baseName (exact, then ignoring case); nullptr if none.
  const DifferentialPair* get(const std::string& baseName) const;
  const DifferentialPair* findForNet(const Net* net) const;
  const DifferentialPair* findForNet(int netNumber) const;
  bool remove(const DifferentialPair& pair);
  /// All pairs in insertion order.
  std::vector<DifferentialPair> all() const;
  int count() const;
  bool isEmpty() const;
  void clear();

 private:
  static bool hasSameIdentity(const DifferentialPair& a, const DifferentialPair& b);
  void checkNetAvailability(const Net* net, const DifferentialPair& pair) const;
  void indexSubnets(const Net* net, const std::string& baseName);
  void removeSubnets(const Net* net);
  const DifferentialPair* findByName(const std::string& baseName) const;

  mutable std::recursive_mutex mutex_;
  /// Java LinkedHashMap<String, DifferentialPair>: insertion ordered; std::list keeps the
  /// addresses returned by get()/findForNet() valid until the pair is removed or replaced.
  std::list<std::pair<std::string, DifferentialPair>> pairsByName_;
  /// net number -> base name of the pair.
  std::map<int, std::string> pairsByNetNumber_;
};

}  // namespace freerouting::rules
