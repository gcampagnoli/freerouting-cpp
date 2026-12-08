#pragma once
// Helpers reproducing java.lang.String / Double semantics on std::string (UTF-8, mostly ASCII).

#include <algorithm>
#include <cctype>
#include <charconv>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace freerouting {

inline char javaToLowerAscii(char c) {
  return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
}
inline char javaToUpperAscii(char c) {
  return static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
}

inline std::string javaToLowerCase(std::string_view s) {
  std::string r(s);
  std::transform(r.begin(), r.end(), r.begin(), javaToLowerAscii);
  return r;
}
inline std::string javaToUpperCase(std::string_view s) {
  std::string r(s);
  std::transform(r.begin(), r.end(), r.begin(), javaToUpperAscii);
  return r;
}

/// String.compareTo: lexicographic by code unit (sign only is meaningful).
inline int javaCompareTo(std::string_view a, std::string_view b) {
  size_t n = std::min(a.size(), b.size());
  for (size_t i = 0; i < n; i++) {
    unsigned char ca = static_cast<unsigned char>(a[i]);
    unsigned char cb = static_cast<unsigned char>(b[i]);
    if (ca != cb) return static_cast<int>(ca) - static_cast<int>(cb);
  }
  return static_cast<int>(a.size()) - static_cast<int>(b.size());
}

/// String.compareToIgnoreCase (Character.toUpperCase then toLowerCase per character).
inline int javaCompareToIgnoreCase(std::string_view a, std::string_view b) {
  size_t n = std::min(a.size(), b.size());
  for (size_t i = 0; i < n; i++) {
    char ca = a[i];
    char cb = b[i];
    if (ca != cb) {
      ca = javaToUpperAscii(ca);
      cb = javaToUpperAscii(cb);
      if (ca != cb) {
        ca = javaToLowerAscii(ca);
        cb = javaToLowerAscii(cb);
        if (ca != cb) {
          return static_cast<int>(static_cast<unsigned char>(ca)) -
                 static_cast<int>(static_cast<unsigned char>(cb));
        }
      }
    }
  }
  return static_cast<int>(a.size()) - static_cast<int>(b.size());
}

inline bool javaEqualsIgnoreCase(std::string_view a, std::string_view b) {
  return a.size() == b.size() && javaCompareToIgnoreCase(a, b) == 0;
}

/// String.split(single literal char): trailing empty strings are removed, as in Java.
inline std::vector<std::string> javaSplit(std::string_view s, char sep) {
  std::vector<std::string> result;
  size_t start = 0;
  for (size_t i = 0; i <= s.size(); i++) {
    if (i == s.size() || s[i] == sep) {
      result.emplace_back(s.substr(start, i - start));
      start = i + 1;
    }
  }
  while (!result.empty() && result.back().empty()) result.pop_back();
  if (result.empty() && s.empty()) result.emplace_back();  // "".split(x) == [""]
  return result;
}

/// Double.parseDouble for plain decimal numbers (leading/trailing whitespace allowed);
/// std::nullopt where Java throws NumberFormatException.
inline std::optional<double> javaParseDouble(std::string_view s) {
  while (!s.empty() && static_cast<unsigned char>(s.front()) <= ' ') s.remove_prefix(1);
  while (!s.empty() && static_cast<unsigned char>(s.back()) <= ' ') s.remove_suffix(1);
  if (!s.empty() && s.front() == '+') s.remove_prefix(1);
  if (s.empty()) return std::nullopt;
  double value = 0;
  auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), value);
  if (ec != std::errc() || ptr != s.data() + s.size()) return std::nullopt;
  return value;
}

/// Keeps only the characters accepted by pred (replaceAll("[^...]", "")).
template <class Pred>
std::string javaKeepOnly(std::string_view s, Pred pred) {
  std::string r;
  for (char c : s) {
    if (pred(c)) r.push_back(c);
  }
  return r;
}

}  // namespace freerouting
