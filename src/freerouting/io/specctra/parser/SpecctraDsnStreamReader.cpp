#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <charconv>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

std::string SpecctraDsnStreamReader::scopeIdentifier;

namespace {

#include "freerouting/io/specctra/parser/SpecctraDsnStreamReaderTables.inc"

const char* const ZZ_ERROR_MSG[] = {"Unknown internal scanner error", "Error: could not match input",
                                    "Error: pushback value was too large"};
constexpr int ZZ_UNKNOWN_ERROR = 0;
constexpr int ZZ_NO_MATCH = 1;
constexpr int ZZ_PUSHBACK_2BIG = 2;

struct Tables {
  std::vector<int> action;
  std::vector<int> rowMap;
  std::vector<int> trans;
  std::vector<int> attribute;
  std::vector<char16_t> cmap;

  Tables()
      : action(ZZ_ACTION_SIZE),
        rowMap(ZZ_ROWMAP_SIZE),
        trans(ZZ_TRANS_SIZE),
        attribute(ZZ_ATTRIBUTE_SIZE),
        cmap(0x10000) {
    unpackRunLength(ZZ_ACTION_PACKED_0, ZZ_ACTION_PACKED_0_LEN, action, 0);
    {
      int j = 0;
      for (int i = 0; i < ZZ_ROWMAP_PACKED_0_LEN;) {
        int high = static_cast<int>(ZZ_ROWMAP_PACKED_0[i++]) << 16;
        rowMap[j++] = high | ZZ_ROWMAP_PACKED_0[i++];
      }
    }
    unpackRunLength(ZZ_TRANS_PACKED_0, ZZ_TRANS_PACKED_0_LEN, trans, -1);
    unpackRunLength(ZZ_ATTRIBUTE_PACKED_0, ZZ_ATTRIBUTE_PACKED_0_LEN, attribute, 0);
    {
      int j = 0;
      for (int i = 0; i < ZZ_CMAP_PACKED_USED;) {
        int count = ZZ_CMAP_PACKED[i++];
        char16_t value = ZZ_CMAP_PACKED[i++];
        do {
          cmap[j++] = value;
        } while (--count > 0);
      }
    }
  }

  static void unpackRunLength(const char16_t* packed, int length, std::vector<int>& result,
                              int valueDelta) {
    int j = 0;
    for (int i = 0; i < length;) {
      int count = packed[i++];
      int value = static_cast<int>(packed[i++]) + valueDelta;
      do {
        result[j++] = value;
      } while (--count > 0);
    }
  }
};

const Tables& tables() {
  static const Tables instance;
  return instance;
}

bool isNumberChar(char16_t c) { return c >= u'0' && c <= u'9'; }

/// Integer.valueOf: optional sign followed by decimal digits, within int range.
int javaIntegerValueOf(const std::string& s) {
  std::string_view v(s);
  if (!v.empty() && v.front() == '+') v.remove_prefix(1);
  int value = 0;
  auto [ptr, ec] = std::from_chars(v.data(), v.data() + v.size(), value);
  if (v.empty() || ec != std::errc() || ptr != v.data() + v.size()) {
    throw std::invalid_argument("For input string: \"" + s + "\"");
  }
  return value;
}

/// NumberFormat.getInstance(Locale.US).parse(s): parses the longest prefix of the form
/// [-]digits-with-',' -grouping[.digits]; ParseException (nullopt) if there is no digit.
std::optional<double> javaUsNumberFormatParse(const std::string& s) {
  std::size_t i = 0;
  bool negative = false;
  if (i < s.size() && s[i] == '-') {
    negative = true;
    ++i;
  }
  std::string digits;
  bool anyDigit = false;
  while (i < s.size()) {
    char c = s[i];
    if (c >= '0' && c <= '9') {
      digits.push_back(c);
      anyDigit = true;
      ++i;
    } else if (c == ',' && anyDigit) {
      // a grouping separator is only accepted when a digit follows
      if (i + 1 < s.size() && s[i + 1] >= '0' && s[i + 1] <= '9') {
        ++i;
      } else {
        break;
      }
    } else {
      break;
    }
  }
  if (i < s.size() && s[i] == '.') {
    std::size_t j = i + 1;
    std::string fraction;
    while (j < s.size() && s[j] >= '0' && s[j] <= '9') {
      fraction.push_back(s[j]);
      ++j;
    }
    if (!fraction.empty() || anyDigit) {
      digits += "." + fraction;
      anyDigit = anyDigit || !fraction.empty();
    }
  }
  if (!anyDigit) {
    return std::nullopt;
  }
  if (digits.front() == '.') digits.insert(digits.begin(), '0');
  if (digits.back() == '.') digits.pop_back();
  double value = 0;
  std::from_chars(digits.data(), digits.data() + digits.size(), value);
  return negative ? -value : value;
}

}  // namespace

std::u16string utf8ToUtf16(const std::string& text) {
  std::u16string result;
  result.reserve(text.size());
  const auto* s = reinterpret_cast<const unsigned char*>(text.data());
  std::size_t n = text.size();
  std::size_t i = 0;
  while (i < n) {
    unsigned char b0 = s[i];
    if (b0 < 0x80) {
      result.push_back(b0);
      ++i;
      continue;
    }
    int length = 0;
    char32_t cp = 0;
    unsigned char lo = 0x80;
    unsigned char hi = 0xBF;
    if (b0 >= 0xC2 && b0 <= 0xDF) {
      length = 2;
      cp = b0 & 0x1F;
    } else if (b0 >= 0xE0 && b0 <= 0xEF) {
      length = 3;
      cp = b0 & 0x0F;
      if (b0 == 0xE0) lo = 0xA0;
      if (b0 == 0xED) hi = 0x9F;
    } else if (b0 >= 0xF0 && b0 <= 0xF4) {
      length = 4;
      cp = b0 & 0x07;
      if (b0 == 0xF0) lo = 0x90;
      if (b0 == 0xF4) hi = 0x8F;
    } else {
      result.push_back(0xFFFD);
      ++i;
      continue;
    }
    std::size_t j = i + 1;
    bool ok = true;
    for (int k = 1; k < length; ++k, ++j) {
      unsigned char lower = k == 1 ? lo : 0x80;
      unsigned char upper = k == 1 ? hi : 0xBF;
      if (j >= n || s[j] < lower || s[j] > upper) {
        ok = false;
        break;
      }
      cp = (cp << 6) | (s[j] & 0x3F);
    }
    if (!ok) {
      result.push_back(0xFFFD);
      i = j;  // maximal subpart replaced by one U+FFFD
      continue;
    }
    if (cp >= 0x10000) {
      cp -= 0x10000;
      result.push_back(static_cast<char16_t>(0xD800 + (cp >> 10)));
      result.push_back(static_cast<char16_t>(0xDC00 + (cp & 0x3FF)));
    } else {
      result.push_back(static_cast<char16_t>(cp));
    }
    i = j;
  }
  return result;
}

std::string utf16ToUtf8(std::u16string_view text) {
  std::string result;
  result.reserve(text.size());
  for (std::size_t i = 0; i < text.size(); ++i) {
    char32_t cp = text[i];
    if (cp >= 0xD800 && cp <= 0xDBFF && i + 1 < text.size() && text[i + 1] >= 0xDC00 &&
        text[i + 1] <= 0xDFFF) {
      cp = 0x10000 + ((cp - 0xD800) << 10) + (text[i + 1] - 0xDC00);
      ++i;
    } else if (cp >= 0xD800 && cp <= 0xDFFF) {
      cp = '?';  // Java's encoder replaces unpaired surrogates with '?'
    }
    if (cp < 0x80) {
      result.push_back(static_cast<char>(cp));
    } else if (cp < 0x800) {
      result.push_back(static_cast<char>(0xC0 | (cp >> 6)));
      result.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp < 0x10000) {
      result.push_back(static_cast<char>(0xE0 | (cp >> 12)));
      result.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      result.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
      result.push_back(static_cast<char>(0xF0 | (cp >> 18)));
      result.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
      result.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      result.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
  }
  return result;
}

int Token::intValue() const {
  if (type_ == Type::INTEGER) return int_;
  if (type_ != Type::DOUBLE && type_ != Type::DECIMAL) throw std::logic_error("Token is not a Number");
  if (std::isnan(double_)) return 0;
  if (double_ >= 2147483647.0) return std::numeric_limits<int>::max();
  if (double_ <= -2147483648.0) return std::numeric_limits<int>::min();
  return static_cast<int>(double_);
}

SpecctraDsnStreamReader::SpecctraDsnStreamReader(std::istream& in, bool exactNumbers)
    : SpecctraDsnStreamReader(
          FromText{}, std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()),
          exactNumbers) {}

SpecctraDsnStreamReader::SpecctraDsnStreamReader(FromText, const std::string& text, bool exactNumbers)
    : zzBuffer_(utf8ToUtf16(text)), exactNumbers_(exactNumbers) {
  zzEndRead_ = static_cast<int>(zzBuffer_.size());
}

SpecctraDsnStreamReader SpecctraDsnStreamReader::fromString(const std::string& text, bool exactNumbers) {
  return SpecctraDsnStreamReader(FromText{}, text, exactNumbers);
}

std::string SpecctraDsnStreamReader::yytext() const {
  return utf16ToUtf8(std::u16string_view(zzBuffer_).substr(zzStartRead_, zzMarkedPos_ - zzStartRead_));
}

std::string SpecctraDsnStreamReader::stringBufferText() const { return utf16ToUtf8(stringBuffer_); }

void SpecctraDsnStreamReader::zzScanError(int errorCode) const {
  const char* message =
      errorCode >= 0 && errorCode <= 2 ? ZZ_ERROR_MSG[errorCode] : ZZ_ERROR_MSG[ZZ_UNKNOWN_ERROR];
  throw std::runtime_error(message);
}

void SpecctraDsnStreamReader::yypushback(int number) {
  if (number > yylength()) {
    zzScanError(ZZ_PUSHBACK_2BIG);
  }
  zzMarkedPos_ -= number;
}

Token SpecctraDsnStreamReader::nextToken() {
  const Tables& t = tables();
  int zzInput = 0;
  int zzAction;
  int zzCurrentPosL;
  int zzMarkedPosL;
  const int zzEndReadL = zzEndRead_;
  const char16_t* zzBufferL = zzBuffer_.data();
  const char16_t* zzCMapL = t.cmap.data();
  const int* zzTransL = t.trans.data();
  const int* zzRowMapL = t.rowMap.data();
  const int* zzAttrL = t.attribute.data();

  while (true) {
    zzMarkedPosL = zzMarkedPos_;
    zzAction = -1;
    zzCurrentPosL = zzCurrentPos_ = zzStartRead_ = zzMarkedPosL;
    zzState_ = zzLexicalState_;

    while (true) {
      if (zzCurrentPosL < zzEndReadL) {
        zzInput = zzBufferL[zzCurrentPosL++];
      } else if (zzAtEOF_) {
        zzInput = YYEOF;
        break;
      } else {
        zzCurrentPos_ = zzCurrentPosL;
        zzMarkedPos_ = zzMarkedPosL;
        bool eof = zzRefill();
        zzCurrentPosL = zzCurrentPos_;
        zzMarkedPosL = zzMarkedPos_;
        if (eof) {
          zzInput = YYEOF;
          break;
        }
        zzInput = zzBufferL[zzCurrentPosL++];
      }
      int zzNext = zzTransL[zzRowMapL[zzState_] + zzCMapL[zzInput]];
      if (zzNext == -1) {
        break;
      }
      zzState_ = zzNext;
      int zzAttributes = zzAttrL[zzState_];
      if ((zzAttributes & 1) == 1) {
        zzAction = zzState_;
        zzMarkedPosL = zzCurrentPosL;
        if ((zzAttributes & 8) == 8) {
          break;
        }
      }
    }
    zzMarkedPos_ = zzMarkedPosL;

    switch (zzAction < 0 ? zzAction : t.action[zzAction]) {
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReaderActions.inc"
      case 1: {
        yybegin(YYINITIAL);
        return Token::string(yytext());
      }
      case 2: {
        logger::warn("Non-ansi character '" + yytext() + "' found at position " +
                     std::to_string(zzCurrentPos_) + " just after '" + stringBufferText() + "'.");
        break;
      }
      case 3:
        break;  // ignore
      case 4:
        return Token::string(yytext());
      case 5: {
        std::string text = yytext();
        if (exactNumbers_) {
          return Token::decimal(text, javaParseDouble(text).value_or(0.0));
        }
        return Token::integer(javaIntegerValueOf(text));
      }
      case 6: {
        stringBuffer_.clear();
        yybegin(STRING1);
        break;
      }
      case 7: {
        stringBuffer_.clear();
        yybegin(STRING2);
        break;
      }
      case 10: {
        stringBuffer_.append(zzBuffer_, zzStartRead_, zzMarkedPos_ - zzStartRead_);
        break;
      }
      case 11: {
        yybegin(YYINITIAL);
        return Token::string(stringBufferText());
      }
      case 12: {
        stringBuffer_.push_back(u'\\');
        break;
      }
      case 15:
        return readFloatingToken();
      default:
        if (zzInput == YYEOF && zzStartRead_ == zzCurrentPos_) {
          zzAtEOF_ = true;
          return Token();
        }
        zzScanError(ZZ_NO_MATCH);
    }
  }
}

Token SpecctraDsnStreamReader::readFloatingToken() {
  bool hasExp = false;
  for (int i = zzStartRead_; i < zzMarkedPos_; i++) {
    char16_t c = zzBuffer_[i];
    if (c == u'e' || c == u'E') {
      hasExp = true;
      break;
    }
  }
  if (hasExp) {
    while (true) {
      if (zzMarkedPos_ >= zzEndRead_) {
        zzCurrentPos_ = zzMarkedPos_;
        if (zzAtEOF_ || zzRefill()) {
          break;
        }
      }
      char16_t c = zzBuffer_[zzMarkedPos_];
      if (!isNumberChar(c)) {
        break;
      }
      zzMarkedPos_++;
    }
  }
  std::string literal = yytext();
  std::optional<double> value = javaParseDouble(literal);
  if (!value) {
    throw std::invalid_argument("For input string: \"" + literal + "\"");
  }
  return exactNumbers_ ? Token::decimal(literal, *value) : Token::floating(*value);
}

bool SpecctraDsnStreamReader::hasStringChar(int offset) {
  // The whole input is buffered: a refill never adds characters.
  return zzMarkedPos_ + offset < zzEndRead_;
}

std::string SpecctraDsnStreamReader::nextString(bool ignoreNewline, char16_t leading) {
  stringBuffer_.clear();
  int i = 0;
  while (hasStringChar(i)) {
    char16_t c = zzBuffer_[zzMarkedPos_ + i];
    if (!(c == u' ' || c == u'\t' || c == u'\b' || c == leading ||
          (ignoreNewline && (c == u'\n' || c == u'\r')))) {
      break;
    }
    i++;
  }
  bool quoted = hasStringChar(i) && zzBuffer_[zzMarkedPos_ + i] == u'"';
  if (quoted) {
    i++;
  }
  while (hasStringChar(i)) {
    char16_t c = zzBuffer_[zzMarkedPos_ + i];
    if (quoted ? (c == u'\n' || c == u'\r' || c == u'"')
               : (c == u' ' || c == u'\t' || c == u'\b' || c == u'\n' || c == u'\r' || c == u'(' ||
                  c == u')' || c == leading)) {
      break;
    }
    stringBuffer_.push_back(c);
    i++;
  }
  if (quoted && hasStringChar(i)) {
    i++;
  }
  if (i > 0) {
    zzStartRead_ += i - 1;
    zzCurrentPos_ += i - 1;
    zzMarkedPos_ += i;
    zzLexicalState_ = YYINITIAL;
    if ((zzBuffer_[zzMarkedPos_ - 1] == 40) || (zzBuffer_[zzMarkedPos_ - 1] == 41)) {
      zzStartRead_--;
      zzCurrentPos_--;
      zzMarkedPos_--;
    }
  }
  return stringBufferText();
}

std::vector<std::string> SpecctraDsnStreamReader::nextStringList(char16_t separator) {
  std::vector<std::string> result;
  std::string firstString = nextString(true, separator);
  if (!firstString.empty()) {
    result.push_back(firstString);
  }
  for (;;) {
    std::string next = nextString(true, separator);
    if (next.empty()) {
      break;
    }
    result.push_back(next);
  }
  zzStartRead_ = zzMarkedPos_ - 1;
  zzCurrentPos_ = zzMarkedPos_ - 1;
  return result;
}

std::optional<double> SpecctraDsnStreamReader::nextDouble() {
  std::string s = nextString();
  if (s.find('e') != std::string::npos || s.find('E') != std::string::npos) {
    std::optional<double> value = javaParseDouble(s);
    if (!value || !std::isfinite(*value)) {
      return std::nullopt;
    }
    return value;
  }
  return javaUsNumberFormatParse(s);
}

bool SpecctraDsnStreamReader::nextClosingBracket() {
  Token next = nextToken();
  if (next.isNull()) {
    logger::warn("Network.read_net_pins: unexpected end of file");
    return false;
  }
  if (!next.is(Keyword::CLOSED_BRACKET)) {
    logger::warn("Network.read_net_pins: expected closed bracket is missing");
    return false;
  }
  return true;
}

}  // namespace freerouting::io::specctra::parser
