#include "freerouting/autoroute/pipeline/DanglingCopper.hpp"

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/drc/NetIncompletes.hpp"

#include <set>
#include <vector>

namespace freerouting::autoroute::pipeline {

using board::model::items::Item;

namespace {

int open(board::facade::RoutingBoard& board, const std::set<int>& nets) {
  int count = 0;
  for (int net : nets) {
    count += drc::NetIncompletes(net, board.getConnectableItems(net), board).count();
  }
  return count;
}

}  // namespace

std::optional<std::string> DanglingCopper::remove(board::facade::RoutingBoard& board, const std::string& where) {
  std::vector<Item*> tails;
  for (Item* item : board.getItems()) {
    if (item->isRoutable() && item->netCount() == 1 && item->isTail()) tails.push_back(item);
  }
  if (tails.empty()) return std::nullopt;
  std::set<int> nets;  // distinct, sorted
  for (Item* tail : tails) nets.insert(tail->getNetNumber(0));
  int openBefore = open(board, nets);
  int viasBefore = static_cast<int>(board.getVias().size());
  int tracesBefore = static_cast<int>(board.getTraces().size());
  board.generateSnapshot();
  int passes = 0;
  while (passes < MAX_PASSES && board.removeTraceTails(-1, Item::StopConnectionOption::NONE)) passes++;
  int openAfter = open(board, nets);
  std::string tailCount = std::to_string(tails.size());
  if (openAfter > openBefore) {
    board.undo(nullptr);
    return "Dangling copper after " + where + ": " + tailCount +
           " tail(s) left as routed, removing them would open " + std::to_string(openAfter - openBefore) +
           " connection(s) of their nets (" + std::to_string(openBefore) + " open before).";
  }
  board.popSnapshot();
  return "Dangling copper after " + where + ": removed " +
         std::to_string(viasBefore - static_cast<int>(board.getVias().size())) + " via(s) and " +
         std::to_string(tracesBefore - static_cast<int>(board.getTraces().size())) + " trace piece(s) behind " +
         tailCount + " tail(s) in " + std::to_string(passes) + " pass(es); " + std::to_string(openAfter) +
         " connection(s) of their nets open, as before.";
}

}  // namespace freerouting::autoroute::pipeline
