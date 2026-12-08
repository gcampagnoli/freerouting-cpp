#pragma once
// Port of app.freerouting.core.RouterCounters (Java Integer fields are std::optional<int>).

#include <optional>
#include <string>

namespace freerouting::core {

struct RouterCounters {
  std::optional<int> passCount;
  std::optional<int> queuedToBeRoutedCount;
  std::optional<int> routedCount;
  std::optional<int> skippedCount;
  std::optional<int> rippedCount;
  std::optional<int> failedToBeRoutedCount;
  std::optional<int> incompleteCount;
  std::optional<std::string> phase;
  std::optional<int> fanoutExtraViasCount;
};

}  // namespace freerouting::core
