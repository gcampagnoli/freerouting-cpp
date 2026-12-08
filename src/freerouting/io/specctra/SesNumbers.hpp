#pragma once
// Port of app.freerouting.io.specctra.SesNumbers
//
// Java uses org.apache.commons.numbers.fraction.BigFraction and java.math.BigDecimal; here exact
// rationals are boost::multiprecision rationals over the project BigInt backend, and decimals are
// kept as (unscaled BigInt, scale) like BigDecimal.

#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/java_compat.hpp"

#include <boost/multiprecision/cpp_int.hpp>

#include <stdexcept>
#include <string>

namespace freerouting::board::facade {
class BasicBoard;
}

namespace freerouting::io::specctra {

/// Exact rational number (Java BigFraction).
using Rational = boost::multiprecision::number<
    boost::multiprecision::rational_adaptor<boost::multiprecision::cpp_int_backend<>>,
    boost::multiprecision::et_off>;

/// Java IOException raised while encoding / decoding SES numbers.
class SesNumberError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// java.math.BigDecimal value: unscaledValue * 10^-scale.
struct Decimal {
  BigInt unscaled;
  int scale = 0;

  /// new BigDecimal(String): accepts [+-]digits[.digits][(e|E)[+-]digits]. Throws
  /// std::invalid_argument on malformed input (NumberFormatException).
  static Decimal parse(const std::string& text);
  /// BigDecimal.valueOf(double) == new BigDecimal(Double.toString(value)).
  static Decimal valueOf(double value);

  /// BigDecimal.precision(): number of digits of the unscaled value (1 for zero).
  int precision() const;
  /// BigDecimal.stripTrailingZeros()
  Decimal stripTrailingZeros() const;
  /// BigDecimal.toPlainString()
  std::string toPlainString() const;
  /// BigDecimal.doubleValue() (correctly rounded).
  double doubleValue() const;
  /// BigDecimal.ulp(): 10^-scale.
  Decimal ulp() const { return Decimal{BigInt(1), scale}; }
};

class SesNumbers {
 public:
  SesNumbers() = delete;

  struct Interval {
    Rational low;
    Rational high;
    bool contains(const Rational& value) const { return value >= low && value <= high; }
    Interval intersect(const Interval& other) const;
  };

  static Rational sessionScale(const board::facade::BasicBoard& board, board::model::structure::Unit unit,
                               int resolution);
  static Rational exact(const Decimal& value);
  static Rational fromDouble(double value);
  /// BigFraction.from(double): the exact binary value of the double.
  static Rational fromExactDouble(double value);
  static Interval legacyInterval(double value);
  static Rational recover(const Decimal& token, const Rational& scale);
  static Rational recoverInteger(const Decimal& token, const Rational& scale);
  static Rational simplest(const Interval& interval);
  /// Integer, or a plain decimal with max(24, 2 * digits(denominator) + 8) places (HALF_EVEN).
  static std::string format(const Rational& value);

  static double toDouble(const Rational& value);

 private:
  static Rational micrometers(board::model::structure::Unit unit);
  static Rational simplest(const Rational& low, const Rational& high, int depth);
};

}  // namespace freerouting::io::specctra
