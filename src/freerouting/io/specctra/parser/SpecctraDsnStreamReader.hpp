#pragma once
// Port of app.freerouting.io.specctra.parser.SpecctraDsnStreamReader (JFlex 1.4.1 generated
// scanner) and of its interface IJFlexScanner.
//
// The DFA tables of the generated Java scanner are reused unchanged (see
// SpecctraDsnStreamReaderTables.inc), so the tokenization is identical. Differences:
// - The whole input is read up front and decoded from UTF-8 into UTF-16 code units (Java's
//   InputStreamReader with the default UTF-8 charset; malformed input becomes U+FFFD). Buffer
//   positions are therefore absolute, where Java's are relative to the last buffer refill: this
//   only shows in the position printed by the "Non-ansi character" warning.
// - Tokens are Token values instead of Objects; strings are returned as UTF-8.
// - IOException cannot happen; a scan error (Java Error) is thrown as std::runtime_error, and an
//   integer literal out of range (Java NumberFormatException) as std::invalid_argument.

#include "freerouting/io/specctra/parser/Token.hpp"

#include <istream>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::io::specctra::parser {

class SpecctraDsnStreamReader {
 public:
  static constexpr int YYEOF = -1;
  static constexpr int COMPONENT_NAME = 5;
  static constexpr int IGNORE_QUOTE = 7;
  static constexpr int YYINITIAL = 0;
  static constexpr int SPEC_CHAR = 6;
  static constexpr int LAYER_NAME = 4;
  static constexpr int STRING2 = 2;
  static constexpr int STRING1 = 1;
  static constexpr int NAME = 3;

  /// Java static field scopeIdentifier (shared by all scanners).
  static std::string scopeIdentifier;

  explicit SpecctraDsnStreamReader(std::istream& in, bool exactNumbers = false);
  /// Scans the given UTF-8 text.
  static SpecctraDsnStreamReader fromString(const std::string& text, bool exactNumbers = false);

  std::string getScopeIdentifier() const { return scopeIdentifier; }
  void setScopeIdentifier(const std::string& identifier) { scopeIdentifier = identifier; }

  int yystate() const { return zzLexicalState_; }
  void yybegin(int newState) { zzLexicalState_ = newState; }
  std::string yytext() const;
  int yylength() const { return zzMarkedPos_ - zzStartRead_; }
  void yypushback(int number);

  /// The next token; a null Token at end of file.
  Token nextToken();

  std::string nextString() { return nextString(false, u' '); }
  std::string nextString(bool ignoreNewline) { return nextString(ignoreNewline, u' '); }
  std::string nextString(bool ignoreNewline, char16_t leading);
  std::vector<std::string> nextStringList() { return nextStringList(u' '); }
  std::vector<std::string> nextStringList(char16_t separator);
  /// nullopt where Java returns null.
  std::optional<double> nextDouble();
  bool nextClosingBracket();

 private:
  struct FromText {};
  SpecctraDsnStreamReader(FromText, const std::string& text, bool exactNumbers);

  /// Java zzRefill: the whole input is already buffered, so this only reports end of input.
  bool zzRefill() { return true; }
  [[noreturn]] void zzScanError(int errorCode) const;
  Token readFloatingToken();
  bool hasStringChar(int offset);
  std::string stringBufferText() const;

  std::u16string zzBuffer_;
  int zzState_ = 0;
  int zzLexicalState_ = YYINITIAL;
  int zzMarkedPos_ = 0;
  int zzCurrentPos_ = 0;
  int zzStartRead_ = 0;
  int zzEndRead_ = 0;
  bool zzAtEOF_ = false;
  bool exactNumbers_ = false;
  std::u16string stringBuffer_;
};

/// Java interface IJFlexScanner; SpecctraDsnStreamReader is its only implementation.
using IJFlexScanner = SpecctraDsnStreamReader;

/// UTF-8 → UTF-16 as Java's UTF-8 decoder (malformed sequences become U+FFFD).
std::u16string utf8ToUtf16(const std::string& text);
std::string utf16ToUtf8(std::u16string_view text);

}  // namespace freerouting::io::specctra::parser
