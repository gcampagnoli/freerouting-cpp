#pragma once
// Port of app.freerouting.rules.Net and Nets

#include "freerouting/rules/NetLengthConstraint.hpp"
#include "freerouting/rules/NetMeanderConstraint.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
class Pin;
}  // namespace freerouting::board::model::items

namespace freerouting::rules {

class BoardRules;
class NetClass;
class Nets;

/// Describes an electrical net on the board. Owned by Nets. printInfo is not ported yet.
class Net {
 public:
  /// The name of the net.
  const std::string name;
  /// Used only if a net is divided internally because of fromto rules for example.
  const int subnetNumber;
  /// The unique strict positive number of the net.
  const int netNumber;
  /// The net list this net belongs to.
  Nets* const netList;

  Net(std::string name, int subnetNumber, int number, Nets* netList, bool containsPlane);

  std::string toString() const {
    return "Net #" + std::to_string(netNumber) + " (" + name + ")";
  }

  /// Java Comparable<Net>: name ignoring case, name, subnet number, net number.
  int compareTo(const Net& other) const;

  NetClass* getNetClass() const { return netClass_; }
  bool isRoutedFirst() const;
  bool isIgnoredByAutorouter() const { return ignoredByAutorouter_; }
  void setIgnoredByAutorouter(bool value) { ignoredByAutorouter_ = value; }
  void setClass(NetClass* netClass) { netClass_ = netClass; }

  double getMinimumTraceLength() const;
  void setMinimumTraceLength(double value);
  double getMaximumTraceLength() const;
  void setMaximumTraceLength(double value);
  NetLengthConstraint getLengthConstraint() const {
    return {getMinimumTraceLength(), getMaximumTraceLength()};
  }
  void setLengthConstraint(std::optional<NetLengthConstraint> constraint) {
    lengthConstraint_ = constraint;
  }
  bool hasExplicitLengthConstraint() const {
    return lengthConstraint_ && lengthConstraint_->isConstrained();
  }
  const std::optional<NetLengthConstraint>& getExplicitLengthConstraint() const {
    return lengthConstraint_;
  }

  /// Explicit constraint, else the net class constraint, else the board default.
  NetMeanderConstraint getMeanderConstraint() const;
  void setMeanderConstraint(std::optional<NetMeanderConstraint> constraint) {
    meanderConstraint_ = constraint;
  }
  bool hasExplicitMeanderConstraint() const {
    return meanderConstraint_ && meanderConstraint_->isConstrained();
  }
  const std::optional<NetMeanderConstraint>& getExplicitMeanderConstraint() const {
    return meanderConstraint_;
  }

  // ---- board queries (implemented with the board package) ----
  /// The connectable, non-routable items of this net (pins, conduction areas).
  std::vector<board::model::items::Item*> getTerminalItems() const;
  std::vector<board::model::items::Pin*> getPins() const;
  std::vector<board::model::items::Item*> getItems() const;
  /// Cumulative length of the traces of this net.
  double getTraceLength() const;
  int getViaCount() const;

  void setContainsPlane(bool value) { containsPlane_ = value; }
  /// For BoardRules::deepCopy: copies the mutable state of source, with netClass as class.
  void copyStateFrom(const Net& source, NetClass* netClass) {
    containsPlane_ = source.containsPlane_;
    ignoredByAutorouter_ = source.ignoredByAutorouter_;
    netClass_ = netClass;
    lengthConstraint_ = source.lengthConstraint_;
    meanderConstraint_ = source.meanderConstraint_;
  }
  bool containsPlane() const { return containsPlane_; }

 private:
  bool containsPlane_;
  bool ignoredByAutorouter_ = false;
  NetClass* netClass_;
  std::optional<NetLengthConstraint> lengthConstraint_;
  std::optional<NetMeanderConstraint> meanderConstraint_;
};

/// Describes the electrical nets on a board. Owns them.
///
/// Java reaches the rules through getBoard().rules; here Nets also keeps a pointer to the
/// BoardRules that own it (they are the board's rules).
class Nets {
 public:
  /// The maximum legal net number for nets.
  static constexpr int max_legal_net_number = 9999999;
  /// The net number used for internal purposes.
  static constexpr int hidden_net_number = 10000001;

  explicit Nets(BoardRules* rules) : rules_(rules) {}
  Nets(const Nets&) = delete;
  Nets& operator=(const Nets&) = delete;

  static bool isNormalNetNumber(int netNumber) {
    return netNumber > 0 && netNumber <= max_legal_net_number;
  }

  int maxNetNumber() const { return static_cast<int>(nets_.size()); }

  /// Net with name and subnet number; nullptr if none.
  Net* get(const std::string& name, int subnetNumber) const;
  /// All subnets with name.
  std::vector<Net*> get(const std::string& name) const;
  /// Net with netNumber; nullptr if out of range.
  Net* get(int netNumber) const;

  /// Generates a new net with a generated name ("net#<n>").
  Net* newNet();
  /// Adds a new net with the given name and subnet number.
  Net* add(const std::string& name, int subnetNumber, bool containsPlane);

  board::facade::BasicBoard* getBoard() const { return board_; }
  void setBoard(board::facade::BasicBoard* board) { board_ = board; }
  BoardRules* rules() const { return rules_; }

 private:
  std::vector<std::unique_ptr<Net>> nets_;
  board::facade::BasicBoard* board_ = nullptr;
  BoardRules* rules_;
};

}  // namespace freerouting::rules
