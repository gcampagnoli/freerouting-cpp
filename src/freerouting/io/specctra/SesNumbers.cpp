#include "freerouting/io/specctra/SesNumbers.hpp"

#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/java_number.hpp"

#include <charconv>
#include <cmath>
#include <limits>

namespace freerouting::io::specctra {

using board::model::structure::Unit;

namespace {

BigInt pow10(int exponent) { return boost::multiprecision::pow(BigInt(10), static_cast<unsigned>(exponent)); }

BigInt numeratorOf(const Rational& value) { return BigInt(boost::multiprecision::numerator(value)); }
BigInt denominatorOf(const Rational& value) { return BigInt(boost::multiprecision::denominator(value)); }

Rational makeRational(const BigInt& numerator, const BigInt& denominator) {
  Rational result(numerator);
  result /= Rational(denominator);
  return result;
}

std::string absDigits(const BigInt& value) {
  BigInt magnitude = value < 0 ? BigInt(-value) : value;
  return magnitude.str();
}

/// Math.ulp(double)
double javaUlp(double value) {
  double magnitude = std::fabs(value);
  if (std::isnan(magnitude)) return magnitude;
  if (std::isinf(magnitude)) return std::numeric_limits<double>::infinity();
  if (magnitude == std::numeric_limits<double>::max()) return std::ldexp(1.0, 971);
  return std::nextafter(magnitude, std::numeric_limits<double>::infinity()) - magnitude;
}

}  // namespace

// ---- Decimal ----

Decimal Decimal::parse(const std::string& text) {
  std::size_t pos = 0;
  bool negative = false;
  if (pos < text.size() && (text[pos] == '+' || text[pos] == '-')) {
    negative = text[pos] == '-';
    ++pos;
  }
  std::string digits;
  int fractionDigits = 0;
  bool seenPoint = false;
  for (; pos < text.size(); ++pos) {
    char c = text[pos];
    if (c >= '0' && c <= '9') {
      digits.push_back(c);
      if (seenPoint) ++fractionDigits;
    } else if (c == '.' && !seenPoint) {
      seenPoint = true;
    } else {
      break;
    }
  }
  if (digits.empty()) {
    throw std::invalid_argument("Character array is missing \"exponent\" mark 'e' or 'E'.");
  }
  long long exponent = 0;
  if (pos < text.size()) {
    if (text[pos] != 'e' && text[pos] != 'E') {
      throw std::invalid_argument("Invalid decimal '" + text + "'");
    }
    ++pos;
    bool exponentNegative = false;
    if (pos < text.size() && (text[pos] == '+' || text[pos] == '-')) {
      exponentNegative = text[pos] == '-';
      ++pos;
    }
    if (pos >= text.size()) {
      throw std::invalid_argument("No exponent digits in '" + text + "'");
    }
    for (; pos < text.size(); ++pos) {
      char c = text[pos];
      if (c < '0' || c > '9') {
        throw std::invalid_argument("Invalid exponent in '" + text + "'");
      }
      exponent = exponent * 10 + (c - '0');
      if (exponent > std::numeric_limits<int>::max()) {
        throw std::invalid_argument("Exponent overflow in '" + text + "'");
      }
    }
    if (exponentNegative) exponent = -exponent;
  }
  long long scale = fractionDigits - exponent;
  if (scale > std::numeric_limits<int>::max() || scale < std::numeric_limits<int>::min()) {
    throw std::invalid_argument("Scale out of range in '" + text + "'");
  }
  Decimal result;
  result.unscaled = BigInt(digits);
  if (negative) result.unscaled = -result.unscaled;
  result.scale = static_cast<int>(scale);
  return result;
}

Decimal Decimal::valueOf(double value) { return parse(javaDoubleToString(value)); }

int Decimal::precision() const { return static_cast<int>(absDigits(unscaled).size()); }

Decimal Decimal::stripTrailingZeros() const {
  if (unscaled == 0) {
    return Decimal{BigInt(0), 0};
  }
  Decimal result = *this;
  while (result.unscaled % 10 == 0) {
    result.unscaled /= 10;
    --result.scale;
  }
  return result;
}

std::string Decimal::toPlainString() const {
  std::string digits = absDigits(unscaled);
  std::string sign = unscaled < 0 ? "-" : "";
  if (scale <= 0) {
    if (unscaled == 0) return "0";
    return sign + digits + std::string(static_cast<std::size_t>(-static_cast<long long>(scale)), '0');
  }
  std::size_t places = static_cast<std::size_t>(scale);
  if (digits.size() <= places) {
    digits = std::string(places + 1 - digits.size(), '0') + digits;
  }
  return sign + digits.substr(0, digits.size() - places) + "." + digits.substr(digits.size() - places);
}

double Decimal::doubleValue() const {
  std::string text = unscaled.str() + "e" + std::to_string(-static_cast<long long>(scale));
  double result = 0;
  auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), result);
  if (ec == std::errc::result_out_of_range) {
    // from_chars leaves the value unchanged on overflow / underflow.
    bool tiny = scale > 0;
    double magnitude = tiny ? 0.0 : std::numeric_limits<double>::infinity();
    return unscaled < 0 ? -magnitude : magnitude;
  }
  return result;
}

// ---- SesNumbers ----

SesNumbers::Interval SesNumbers::Interval::intersect(const Interval& other) const {
  Rational lower = low > other.low ? low : other.low;
  Rational upper = high < other.high ? high : other.high;
  if (lower > upper) {
    throw SesNumberError("SES numeric recovery intervals do not intersect");
  }
  return Interval{lower, upper};
}

Rational SesNumbers::micrometers(Unit unit) {
  switch (unit) {
    case Unit::UM: return Rational(1);
    case Unit::MM: return Rational(1000);
    case Unit::MIL: return makeRational(BigInt(254), BigInt(10));
    case Unit::INCH: return Rational(25400);
  }
  return Rational(1);
}

Rational SesNumbers::sessionScale(const board::facade::BasicBoard& board, Unit unit, int resolution) {
  const board::state::Communication& communication = *board.communication;
  Rational base = !communication.coordinateTransform
                      ? Rational(communication.resolution)
                      : fromDouble(communication.coordinateTransform->dsnToBoard(1));
  return base * micrometers(unit) / micrometers(communication.unit) / Rational(resolution);
}

Rational SesNumbers::exact(const Decimal& value) {
  long long scale = value.scale;
  if (std::llabs(scale) > 4096 || value.precision() > 4096) {
    throw SesNumberError("SES number exceeds the supported decimal precision");
  }
  return scale >= 0 ? makeRational(value.unscaled, pow10(static_cast<int>(scale)))
                    : Rational(value.unscaled * pow10(static_cast<int>(-scale)));
}

Rational SesNumbers::fromDouble(double value) {
  if (!std::isfinite(value)) {
    throw SesNumberError("Non-finite SES number");
  }
  return exact(Decimal::valueOf(value));
}

Rational SesNumbers::fromExactDouble(double value) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument("Not a finite double");
  }
  if (value == 0) {
    return Rational(0);
  }
  int exponent = 0;
  double mantissa = std::frexp(value, &exponent);  // value = mantissa * 2^exponent, |mantissa| in [0.5, 1)
  auto integerMantissa = static_cast<long long>(std::ldexp(mantissa, 53));
  exponent -= 53;
  Rational result{BigInt(integerMantissa)};
  if (exponent >= 0) {
    result *= Rational(boost::multiprecision::pow(BigInt(2), static_cast<unsigned>(exponent)));
  } else {
    result /= Rational(boost::multiprecision::pow(BigInt(2), static_cast<unsigned>(-exponent)));
  }
  return result;
}

SesNumbers::Interval SesNumbers::legacyInterval(double value) {
  if (!std::isfinite(value)) {
    throw SesNumberError("Non-finite SES coordinate");
  }
  Rational center = fromExactDouble(value);
  Rational tolerance = fromExactDouble(4 * javaUlp(value));
  return Interval{center - tolerance, center + tolerance};
}

Rational SesNumbers::recover(const Decimal& token, const Rational& scale) {
  Rational external = exact(token);
  Rational recovered = external;
  if (token.scale > 0) {
    Rational halfPlace = exact(token.ulp()) / Rational(2);
    recovered = simplest(Interval{external - halfPlace, external + halfPlace});
  }
  Rational value = recovered * scale;
  if (!legacyInterval(token.doubleValue() * toDouble(scale)).contains(value)) {
    throw SesNumberError("SES rational recovery exceeds the numeric fidelity envelope");
  }
  return value;
}

Rational SesNumbers::recoverInteger(const Decimal& token, const Rational& scale) {
  if (token.scale < 24) {
    double approximate = token.doubleValue() * toDouble(scale);
    Rational integer{BigInt(javaRound(approximate))};
    if (legacyInterval(approximate).contains(integer)) {
      return integer;
    }
  }
  Rational value = recover(token, scale);
  if (denominatorOf(value) != 1) {
    throw SesNumberError("The SES value is not an integer board position");
  }
  return value;
}

Rational SesNumbers::simplest(const Interval& interval) { return simplest(interval.low, interval.high, 0); }

Rational SesNumbers::simplest(const Rational& low, const Rational& high, int depth) {
  if (depth > 512 || low > high) {
    throw SesNumberError("SES rational interval cannot be reconstructed");
  }
  if (low == high) {
    return low;
  }
  if (low.sign() <= 0) {
    if (high.sign() >= 0) {
      if (low <= Rational(-1) || high >= Rational(1)) {
        throw SesNumberError("Ambiguous SES integer recovery");
      }
      return Rational(0);
    }
    return -simplest(-high, -low, depth + 1);
  }
  BigInt integer = numeratorOf(low) / denominatorOf(low);
  Rational whole{integer};
  if (low == whole) {
    if (high >= whole + Rational(1)) {
      throw SesNumberError("Ambiguous SES integer recovery");
    }
    return low;
  }
  Rational next = whole + Rational(1);
  if (high >= next) {
    if (high >= next + Rational(1)) {
      throw SesNumberError("Ambiguous SES integer recovery");
    }
    return next;
  }
  return whole + Rational(1) / simplest(Rational(1) / (high - whole), Rational(1) / (low - whole), depth + 1);
}

std::string SesNumbers::format(const Rational& value) {
  BigInt numerator = numeratorOf(value);
  BigInt denominator = denominatorOf(value);
  if (denominator == 1) {
    return numerator.str();
  }
  int scale = std::max(24, 2 * static_cast<int>(denominator.str().size()) + 8);
  BigInt magnitude = numerator < 0 ? BigInt(-numerator) : numerator;
  BigInt scaled = magnitude * pow10(scale);
  BigInt quotient = scaled / denominator;
  BigInt remainder = scaled % denominator;
  BigInt twice = remainder * 2;
  if (twice > denominator || (twice == denominator && quotient % 2 != 0)) {
    ++quotient;
  }
  Decimal result{numerator < 0 ? BigInt(-quotient) : quotient, scale};
  return result.toPlainString();
}

double SesNumbers::toDouble(const Rational& value) { return value.convert_to<double>(); }

}  // namespace freerouting::io::specctra
