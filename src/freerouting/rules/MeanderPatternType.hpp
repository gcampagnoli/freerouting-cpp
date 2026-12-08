#pragma once
// Port of app.freerouting.rules.MeanderPatternType

#include "freerouting/java_string.hpp"

#include <algorithm>
#include <string>

namespace freerouting::rules {

enum class MeanderPatternType { SINGLE_TRACK, DIFF_PAIR, DIFF_PAIR_SKEW };

inline constexpr MeanderPatternType kAllMeanderPatternTypes[] = {
    MeanderPatternType::SINGLE_TRACK, MeanderPatternType::DIFF_PAIR,
    MeanderPatternType::DIFF_PAIR_SKEW};

/// MeanderPatternType.parse: SINGLE_TRACK for blank or unknown names.
inline MeanderPatternType parseMeanderPatternType(const std::string& name) {
  std::string s = name;
  while (!s.empty() && static_cast<unsigned char>(s.front()) <= ' ') s.erase(s.begin());
  while (!s.empty() && static_cast<unsigned char>(s.back()) <= ' ') s.pop_back();
  s = javaToUpperCase(s);
  std::replace(s.begin(), s.end(), '-', '_');
  if (s == "DIFF_PAIR" || s == "DIFFPAIR" || s == "DIFFERENTIAL_PAIR" || s == "DIFFERENTIAL") {
    return MeanderPatternType::DIFF_PAIR;
  }
  if (s == "DIFF_PAIR_SKEW" || s == "DIFFPAIR_SKEW" || s == "SKEW" ||
      s == "DIFFERENTIAL_PAIR_SKEW") {
    return MeanderPatternType::DIFF_PAIR_SKEW;
  }
  return MeanderPatternType::SINGLE_TRACK;
}

inline const char* toString(MeanderPatternType t) {
  switch (t) {
    case MeanderPatternType::SINGLE_TRACK: return "single_track";
    case MeanderPatternType::DIFF_PAIR: return "diff_pair";
    case MeanderPatternType::DIFF_PAIR_SKEW: return "diff_pair_skew";
  }
  return "";
}

}  // namespace freerouting::rules
