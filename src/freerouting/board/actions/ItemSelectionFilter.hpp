#pragma once
// Port of app.freerouting.board.actions.ItemSelectionFilter

#include <array>
#include <initializer_list>

namespace freerouting::board::actions {

/// Filter for selecting items on the board.
class ItemSelectionFilter {
 public:
  enum class SelectableChoices {
    TRACES,
    VIAS,
    PINS,
    CONDUCTION,
    KEEPOUT,
    VIA_KEEPOUT,
    COMPONENT_KEEPOUT,
    BOARD_OUTLINE,
    FIXED,
    UNFIXED
  };
  static constexpr size_t kChoiceCount = 10;

  /// Default filter: everything except keepouts, conduction areas and the board outline.
  ItemSelectionFilter() {
    values_.fill(true);
    setSelected(SelectableChoices::KEEPOUT, false);
    setSelected(SelectableChoices::VIA_KEEPOUT, false);
    setSelected(SelectableChoices::COMPONENT_KEEPOUT, false);
    setSelected(SelectableChoices::CONDUCTION, false);
    setSelected(SelectableChoices::BOARD_OUTLINE, false);
  }
  /// Filter selecting only the given item types (fixed and unfixed).
  ItemSelectionFilter(std::initializer_list<SelectableChoices> itemTypes) {
    values_.fill(false);
    for (SelectableChoices c : itemTypes) setSelected(c, true);
    setSelected(SelectableChoices::FIXED, true);
    setSelected(SelectableChoices::UNFIXED, true);
  }

  void setSelected(SelectableChoices choice, bool value) {
    values_[static_cast<size_t>(choice)] = value;
  }
  void selectAll() { values_.fill(true); }
  void deselectAll() { values_.fill(false); }
  bool isSelected(SelectableChoices choice) const { return values_[static_cast<size_t>(choice)]; }

 private:
  std::array<bool, kChoiceCount> values_{};
};

}  // namespace freerouting::board::actions
