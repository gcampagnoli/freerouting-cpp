#pragma once
// Port of app.freerouting.rules.DifferentialPairDetector

#include "freerouting/rules/DifferentialPair.hpp"

#include <optional>
#include <string>
#include <vector>

namespace freerouting::rules {

class BoardRules;

/// Detects differential pairs from net names (e.g. USB_D+/USB_D-, CLK_P/CLK_N).
class DifferentialPairDetector {
 public:
  enum class Polarity { POSITIVE, NEGATIVE };
  /// Ordered by preference (lower ordinal wins).
  enum class SuffixStyle {
    P_N,
    DP_DM,
    D_PLUS_MINUS,
    PLUS_MINUS,
    POS_NEG,
    BARE_D_PLUS_MINUS,
    P_N_UNDELIMITED
  };
  struct ExtractedNetInfo {
    std::string baseName;
    Polarity polarity;
    SuffixStyle style;
  };

  /// True for power and ground nets, which are never part of a pair.
  static bool isExcludedNet(const std::string& netName);
  /// Base name and polarity from a delimited suffix; std::nullopt if none.
  static std::optional<ExtractedNetInfo> extract(const std::string& netName);
  /// Detects new pairs among the nets not yet in a pair (not registered).
  static std::vector<DifferentialPair> detect(BoardRules& boardRules);
  /// Detects and registers new pairs.
  static std::vector<DifferentialPair> detectAndRegister(BoardRules& boardRules);

 private:
  static std::optional<ExtractedNetInfo> extractUndelimited(const std::string& netName);
};

}  // namespace freerouting::rules
