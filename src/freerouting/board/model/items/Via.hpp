#pragma once
// Port of app.freerouting.board.model.items.Via

#include "freerouting/board/model/items/DrillItem.hpp"

namespace freerouting::autoroute::drill {
class ExpansionDrill;
}

namespace freerouting::board::model::items {

/// A via on the board.
class Via : public DrillItem {
 public:
  Via(core::library::Padstack* padstack, const geometry::planar::PointPtr& center,
      std::vector<int> netNumbers, int clearanceClassIndex, int id, int groupId,
      FixedState fixedState, bool attachAllowed, facade::BasicBoard* board);

  const bool attachAllowed;
  bool isEscapeVia = false;
  int escapeViaSmdLayer = -1;

  std::string className() const override { return "via"; }
  ItemPtr copy(int id) const override;
  std::vector<drc::ClearanceViolation> clearanceViolations() override;
  geometry::planar::ShapePtr getShape(int index) override;
  core::library::Padstack* getPadstack() const override { return padstack_; }
  void setPadstack(core::library::Padstack* padstack) { padstack_ = padstack; }
  bool isRoutable() const override { return !isUserFixed() && netCount() > 0; }
  bool isObstacle(const Item& other) const override;
  bool isTail() override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  /// Autoroute drill information (defined with the autoroute package).
  autoroute::drill::ExpansionDrill* getAutorouteDrillInfo(searchtree::ShapeSearchTree& autorouteTree);
  /// The drill information if already calculated; nullptr otherwise.
  autoroute::drill::ExpansionDrill* getAutorouteDrillInfoPur() const { return autorouteDrillInfo_.get(); }
  void clearDerivedData() override;
  void clearAutorouteInfo() override;
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;

 private:
  void addHoleToHoleViolations(std::vector<drc::ClearanceViolation>& violations);
  bool ownPadAllowedByRules(const Pin& pin) const;
  bool holeInPad(const Pin& pin) const;

  core::library::Padstack* padstack_;
  std::optional<std::vector<geometry::planar::ShapePtr>> precalculatedShapes_;
  std::shared_ptr<autoroute::drill::ExpansionDrill> autorouteDrillInfo_;
};

}  // namespace freerouting::board::model::items
