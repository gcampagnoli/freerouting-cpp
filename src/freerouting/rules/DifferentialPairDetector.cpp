// Port of app.freerouting.rules.DifferentialPairDetector
#include "freerouting/rules/DifferentialPairDetector.hpp"

#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <cctype>
#include <regex>
#include <set>

namespace freerouting::rules {

namespace {

std::string javaTrim(const std::string& s) {
  size_t b = 0;
  size_t e = s.size();
  while (b < e && static_cast<unsigned char>(s[b]) <= ' ') ++b;
  while (e > b && static_cast<unsigned char>(s[e - 1]) <= ' ') --e;
  return s.substr(b, e - b);
}

bool isBlank(const std::string& s) { return javaTrim(s).empty(); }

bool startsWith(const std::string& s, const std::string& p) { return s.rfind(p, 0) == 0; }
bool endsWith(const std::string& s, const std::string& p) {
  return s.size() >= p.size() && s.compare(s.size() - p.size(), p.size(), p) == 0;
}

/// Character.isLetterOrDigit; non-ASCII bytes (UTF-8) are treated as letters.
bool isLetterOrDigit(char c) {
  unsigned char u = static_cast<unsigned char>(c);
  return u >= 0x80 || std::isalnum(u);
}

std::string localPart(const std::string& upper) {
  size_t lastSlash = upper.rfind('/');
  return lastSlash != std::string::npos ? upper.substr(lastSlash + 1) : upper;
}

struct SuffixTokenPattern {
  const char* posToken;
  const char* negToken;
  DifferentialPairDetector::SuffixStyle style;
};

const SuffixTokenPattern kDelimitedPatterns[] = {
    {"POS", "NEG", DifferentialPairDetector::SuffixStyle::POS_NEG},
    {"DP", "DM", DifferentialPairDetector::SuffixStyle::DP_DM},
    {"D+", "D-", DifferentialPairDetector::SuffixStyle::D_PLUS_MINUS},
    {"P", "N", DifferentialPairDetector::SuffixStyle::P_N},
    {"+", "-", DifferentialPairDetector::SuffixStyle::PLUS_MINUS}};

std::optional<DifferentialPairDetector::ExtractedNetInfo> tryExtractDelimited(
    const std::string& trimmed, const std::string& upper, const std::string& posToken,
    const std::string& negToken, DifferentialPairDetector::SuffixStyle style) {
  DifferentialPairDetector::Polarity polarity;
  size_t tokenLen;
  if (endsWith(upper, posToken)) {
    polarity = DifferentialPairDetector::Polarity::POSITIVE;
    tokenLen = posToken.size();
  } else if (endsWith(upper, negToken)) {
    polarity = DifferentialPairDetector::Polarity::NEGATIVE;
    tokenLen = negToken.size();
  } else {
    return std::nullopt;
  }
  long delimIndex = static_cast<long>(trimmed.size()) - static_cast<long>(tokenLen) - 1;
  if (delimIndex >= 0) {
    char delim = trimmed[static_cast<size_t>(delimIndex)];
    if (delim == '_' || delim == '.') {
      std::string base = trimmed.substr(0, static_cast<size_t>(delimIndex));
      if (!base.empty() && !DifferentialPairDetector::isExcludedNet(base)) {
        return DifferentialPairDetector::ExtractedNetInfo{base, polarity, style};
      }
    }
  }
  return std::nullopt;
}

}  // namespace

bool DifferentialPairDetector::isExcludedNet(const std::string& netName) {
  if (isBlank(netName)) return true;
  std::string localName = localPart(javaToUpperCase(javaTrim(netName)));
  static const std::regex kPowerRailPattern("^[+-]?\\d+([.vV]\\d*)?[vV]?$", std::regex::icase);
  if (std::regex_match(localName, kPowerRailPattern)) return true;
  const std::string& n = localName;
  return n == "GND" || n == "GROUND" || startsWith(n, "GND_") || startsWith(n, "GND-") ||
         endsWith(n, "GND") || n == "VCC" || startsWith(n, "VCC_") || endsWith(n, "VCC") ||
         n == "VDD" || startsWith(n, "VDD_") || endsWith(n, "VDD") || n == "VSS" ||
         startsWith(n, "VSS_") || endsWith(n, "VSS") || n == "VBUS" || startsWith(n, "VBUS_") ||
         n == "VBAT" || startsWith(n, "VBAT_") || startsWith(n, "BAT") || n == "V+" ||
         n == "V-" || n == "VS+" || n == "VS-" || startsWith(n, "VIN") ||
         startsWith(n, "VOUT") || n == "PWR" || n == "POWER";
}

std::optional<DifferentialPairDetector::ExtractedNetInfo> DifferentialPairDetector::extract(
    const std::string& netName) {
  if (isBlank(netName) || isExcludedNet(netName)) return std::nullopt;
  std::string trimmed = javaTrim(netName);
  std::string upper = javaToUpperCase(trimmed);
  for (const SuffixTokenPattern& pattern : kDelimitedPatterns) {
    auto info = tryExtractDelimited(trimmed, upper, pattern.posToken, pattern.negToken,
                                    pattern.style);
    if (info) return info;
  }
  std::string localUpper = localPart(upper);
  if (localUpper == "D+") {
    return ExtractedNetInfo{trimmed.substr(0, trimmed.size() - 1), Polarity::POSITIVE,
                            SuffixStyle::BARE_D_PLUS_MINUS};
  }
  if (localUpper == "D-") {
    return ExtractedNetInfo{trimmed.substr(0, trimmed.size() - 1), Polarity::NEGATIVE,
                            SuffixStyle::BARE_D_PLUS_MINUS};
  }
  return std::nullopt;
}

std::optional<DifferentialPairDetector::ExtractedNetInfo>
DifferentialPairDetector::extractUndelimited(const std::string& netName) {
  if (isExcludedNet(netName)) return std::nullopt;
  std::string trimmed = javaTrim(netName);
  std::string upper = javaToUpperCase(trimmed);
  if (!endsWith(upper, "P") && !endsWith(upper, "N")) return std::nullopt;
  std::string base = trimmed.substr(0, trimmed.size() - 1);
  size_t lastSlash = base.rfind('/');
  size_t localStart = (lastSlash == std::string::npos) ? 0 : lastSlash + 1;
  if (base.size() < localStart + 1 || !isLetterOrDigit(base.back()) || isExcludedNet(base)) {
    return std::nullopt;
  }
  return ExtractedNetInfo{base, endsWith(upper, "P") ? Polarity::POSITIVE : Polarity::NEGATIVE,
                          SuffixStyle::P_N_UNDELIMITED};
}

namespace {
struct CandidateEntry {
  std::string baseName;
  DifferentialPairDetector::SuffixStyle style;
  Net* positiveNet = nullptr;
  Net* negativeNet = nullptr;
  bool ambiguous = false;
};
}  // namespace

std::vector<DifferentialPair> DifferentialPairDetector::detect(BoardRules& boardRules) {
  // Java LinkedHashMap<CandidateKey, CandidateEntry>: insertion ordered.
  std::vector<std::pair<std::pair<std::string, SuffixStyle>, CandidateEntry>> candidates;
  int maxNetNumber = boardRules.nets.maxNetNumber();
  for (int i = 1; i <= maxNetNumber; i++) {
    Net* net = boardRules.nets.get(i);
    if (net == nullptr || !Nets::isNormalNetNumber(net->netNumber)) continue;
    if (boardRules.differentialPairs.findForNet(net) != nullptr) continue;
    auto info = extract(net->name);
    if (!info) info = extractUndelimited(net->name);
    if (!info) continue;
    if (boardRules.differentialPairs.get(info->baseName) != nullptr) continue;
    std::pair<std::string, SuffixStyle> key{javaToLowerCase(info->baseName), info->style};
    CandidateEntry* entry = nullptr;
    for (auto& [k, e] : candidates) {
      if (k == key) {
        entry = &e;
        break;
      }
    }
    if (entry == nullptr) {
      candidates.push_back({key, CandidateEntry{info->baseName, info->style}});
      entry = &candidates.back().second;
    }
    Net*& slot = (info->polarity == Polarity::POSITIVE) ? entry->positiveNet : entry->negativeNet;
    if (slot != nullptr) {
      if (slot->name != net->name || slot->subnetNumber == net->subnetNumber) {
        entry->ambiguous = true;
      }
    } else {
      slot = net;
    }
  }
  std::vector<std::pair<std::string, CandidateEntry>> bestByBase;  // insertion ordered
  for (const auto& [key, entry] : candidates) {
    if (entry.ambiguous || entry.positiveNet == nullptr || entry.negativeNet == nullptr) continue;
    std::string baseKey = javaToLowerCase(entry.baseName);
    auto it = std::find_if(bestByBase.begin(), bestByBase.end(),
                           [&baseKey](const auto& p) { return p.first == baseKey; });
    if (it == bestByBase.end()) {
      bestByBase.emplace_back(baseKey, entry);
    } else if (static_cast<int>(entry.style) < static_cast<int>(it->second.style)) {
      it->second = entry;
    }
  }
  std::vector<DifferentialPair> result;
  std::set<const Net*> takenNets;
  for (const auto& [baseKey, entry] : bestByBase) {
    if (takenNets.count(entry.positiveNet) || takenNets.count(entry.negativeNet)) continue;
    if (boardRules.differentialPairs.findForNet(entry.positiveNet) == nullptr &&
        boardRules.differentialPairs.findForNet(entry.negativeNet) == nullptr &&
        boardRules.differentialPairs.get(entry.baseName) == nullptr) {
      result.emplace_back(entry.positiveNet, entry.negativeNet, entry.baseName);
      takenNets.insert(entry.positiveNet);
      takenNets.insert(entry.negativeNet);
    }
  }
  return result;
}

std::vector<DifferentialPair> DifferentialPairDetector::detectAndRegister(BoardRules& boardRules) {
  std::vector<DifferentialPair> detected = detect(boardRules);
  for (const DifferentialPair& pair : detected) {
    boardRules.differentialPairs.add(pair);
    logger::FRLogger::info("Auto-detected differential pair: " + pair.baseName() + " (" +
                           pair.positiveNet()->name + ", " + pair.negativeNet()->name + ")");
  }
  return detected;
}

}  // namespace freerouting::rules
