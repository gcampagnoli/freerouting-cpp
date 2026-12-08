#pragma once
// Port of app.freerouting.rules.PinClearanceSource

#include <optional>

namespace freerouting::rules {

/// Origin of the clearance class of a pin (for DRC reporting).
struct PinClearanceSource {
  int originalClass;
  int maskClearance;
  std::optional<int> localClearance;
};

}  // namespace freerouting::rules
