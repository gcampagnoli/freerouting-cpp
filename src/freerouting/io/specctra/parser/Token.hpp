#pragma once
// The Java scanner returns Object tokens: a Keyword singleton, a String, an Integer, a Double, a
// BigDecimal (exact number mode) or null at end of file. Token is that tagged value.

#include "freerouting/io/specctra/parser/Keyword.hpp"

#include <stdexcept>
#include <string>

namespace freerouting::io::specctra::parser {

class Token {
 public:
  enum class Type { NONE, KEYWORD, STRING, INTEGER, DOUBLE, DECIMAL };

  Token() = default;
  static Token keyword(const Keyword* k) {
    Token t;
    t.type_ = Type::KEYWORD;
    t.keyword_ = k;
    return t;
  }
  static Token string(std::string s) {
    Token t;
    t.type_ = Type::STRING;
    t.text_ = std::move(s);
    return t;
  }
  static Token integer(int value) {
    Token t;
    t.type_ = Type::INTEGER;
    t.int_ = value;
    return t;
  }
  static Token floating(double value) {
    Token t;
    t.type_ = Type::DOUBLE;
    t.double_ = value;
    return t;
  }
  /// Java BigDecimal: kept as its literal text.
  static Token decimal(std::string literal, double approx) {
    Token t;
    t.type_ = Type::DECIMAL;
    t.text_ = std::move(literal);
    t.double_ = approx;
    return t;
  }

  Type type() const { return type_; }
  /// Java null (end of file).
  bool isNull() const { return type_ == Type::NONE; }
  bool isKeyword() const { return type_ == Type::KEYWORD; }
  /// The keyword; nullptr if this token is not a keyword.
  const Keyword* keyword() const { return type_ == Type::KEYWORD ? keyword_ : nullptr; }
  /// Java "token == Keyword.X".
  bool is(const Keyword* k) const { return type_ == Type::KEYWORD && keyword_ == k; }
  bool isString() const { return type_ == Type::STRING; }
  const std::string& string() const {
    if (type_ != Type::STRING) throw std::logic_error("Token is not a String");
    return text_;
  }
  bool isInteger() const { return type_ == Type::INTEGER; }
  int integer() const {
    if (type_ != Type::INTEGER) throw std::logic_error("Token is not an Integer");
    return int_;
  }
  bool isDouble() const { return type_ == Type::DOUBLE; }
  bool isDecimal() const { return type_ == Type::DECIMAL; }
  const std::string& decimalText() const { return text_; }
  /// Java "instanceof Number".
  bool isNumber() const {
    return type_ == Type::INTEGER || type_ == Type::DOUBLE || type_ == Type::DECIMAL;
  }
  /// Java Number.doubleValue().
  double doubleValue() const {
    if (type_ == Type::INTEGER) return int_;
    if (type_ == Type::DOUBLE || type_ == Type::DECIMAL) return double_;
    throw std::logic_error("Token is not a Number");
  }
  /// Java Number.intValue() (truncating, saturating like Java's (int) cast for doubles).
  int intValue() const;

 private:
  Type type_ = Type::NONE;
  const Keyword* keyword_ = nullptr;
  std::string text_;
  int int_ = 0;
  double double_ = 0;
};

}  // namespace freerouting::io::specctra::parser
