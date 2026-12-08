#pragma once
// Port of app.freerouting.rules.DefaultItemClearanceClasses

#include <array>

namespace freerouting::rules {

/// Default clearance classes for new items, per item class.
class DefaultItemClearanceClasses {
 public:
  enum class ItemClass { NONE, TRACE, VIA, PIN, SMD, AREA };
  static constexpr int kItemClassCount = 6;
  static constexpr ItemClass kAllItemClasses[kItemClassCount] = {
      ItemClass::NONE, ItemClass::TRACE, ItemClass::VIA,
      ItemClass::PIN,  ItemClass::SMD,   ItemClass::AREA};

  DefaultItemClearanceClasses() { setAll(1); }

  int get(ItemClass itemClass) const { return clearanceClasses_[static_cast<size_t>(itemClass)]; }
  void set(ItemClass itemClass, int index) {
    clearanceClasses_[static_cast<size_t>(itemClass)] = index;
  }
  /// Sets all classes except NONE to index.
  void setAll(int index) {
    for (size_t i = 1; i < clearanceClasses_.size(); i++) clearanceClasses_[i] = index;
  }

 private:
  std::array<int, kItemClassCount> clearanceClasses_{};
};

}  // namespace freerouting::rules
