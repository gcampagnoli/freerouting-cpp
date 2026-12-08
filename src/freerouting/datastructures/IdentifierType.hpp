#pragma once
// Port of app.freerouting.datastructures.IdentifierType

#include "freerouting/logger/FRLogger.hpp"

#include <ostream>
#include <string>
#include <vector>

namespace freerouting::datastructures {

/// Describes legal identifiers together with the character used for string quotes. Strings are
/// UTF-8 std::strings.
class IdentifierType {
 public:
  IdentifierType(std::vector<std::string> reservedChars, std::string stringQuote)
      : stringQuote_(std::move(stringQuote)), reservedChars_(std::move(reservedChars)) {}

  /// Writes name to out, quoted if it contains reserved characters, non-ASCII or NUL bytes, is
  /// empty, or starts like a number.
  void write(std::string name, std::ostream& out) const {
    while (name.size() >= 2 && name.front() == '"' && name.back() == '"') {
      name = name.substr(1, name.size() - 2);
    }
    if (!stringQuote_.empty() && name.find(stringQuote_) != std::string::npos) {
      name = replaceAll(name, stringQuote_, "");
    }
    bool needQuotes = name.empty();
    for (const auto& reservedChar : reservedChars_) {
      if (name.find(reservedChar) != std::string::npos) {
        needQuotes = true;
        break;
      }
    }
    if (!needQuotes) {
      for (unsigned char ch : name) {
        // Java: (byte) ch <= 0, i.e. NUL or any byte of a multi-byte UTF-8 sequence.
        if (ch == 0 || ch >= 0x80) {
          needQuotes = true;
          break;
        }
      }
    }
    if (!needQuotes && startsLikeNumber(name)) needQuotes = true;
    if (needQuotes) name = stringQuote_ + name + stringQuote_;
    out << name;
    if (!out) logger::FRLogger::warn("IdentifierType.write: unable to write to file");
  }

 private:
  static std::string replaceAll(std::string s, const std::string& from, const std::string& to) {
    size_t pos = 0;
    while ((pos = s.find(from, pos)) != std::string::npos) {
      s.replace(pos, from.size(), to);
      pos += to.size();
    }
    return s;
  }

  /// Java name.matches("^-?\\d.*"): optional '-', an ASCII digit, then no line terminators.
  static bool startsLikeNumber(const std::string& s) {
    size_t i = 0;
    if (i < s.size() && s[i] == '-') ++i;
    if (i >= s.size() || s[i] < '0' || s[i] > '9') return false;
    for (size_t k = i + 1; k < s.size(); k++) {
      if (s[k] == '\n' || s[k] == '\r') return false;
    }
    return true;
  }

  std::string stringQuote_;
  std::vector<std::string> reservedChars_;
};

}  // namespace freerouting::datastructures
