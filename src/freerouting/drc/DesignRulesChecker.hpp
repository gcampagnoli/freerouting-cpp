#pragma once
// Partial port of app.freerouting.drc.DesignRulesChecker: clearance violations, incompletes
// (ratsnest), length violations and airlines. The report / summary / zone island parts (KiCad DRC
// JSON) are not ported yet; DesignRulesCheckerSettings is not used by the ported part.

#include "freerouting/drc/ClearanceViolation.hpp"
#include "freerouting/drc/NetIncompletes.hpp"

#include <memory>
#include <set>
#include <vector>

namespace freerouting::board::facade {
class BasicBoard;
}
namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::drc {

class DesignRulesChecker {
 public:
  explicit DesignRulesChecker(board::facade::BasicBoard& board) : board_(board) {}

  /// All clearance violations of the board (A-B and B-A counted once).
  std::vector<ClearanceViolation> getAllClearanceViolations();
  void calculateAllIncompletes();
  void recalculateNetIncompletes(int netNumber);
  void recalculateNetIncompletes(int netNumber, const std::vector<board::model::items::Item*>& itemList);
  int getIncompleteCount();
  std::set<int> incompleteNetNumbers();
  int getIncompleteCount(int netNumber);
  int getLengthViolationCount();
  double getLengthViolation(int netNumber);
  bool recalculateLengthViolations();
  std::vector<AirLine> getAllAirlines();
  /// nullptr for an invalid net number.
  NetIncompletes* getNetIncompletes(int netNumber);

  int maxConnections = 0;

 private:
  board::facade::BasicBoard& board_;
  std::vector<std::unique_ptr<NetIncompletes>> netIncompletes_;
  bool calculated_ = false;
};

}  // namespace freerouting::drc
