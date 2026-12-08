#pragma once
// Java number → string conversions (Double.toString, Float.toString / String.valueOf).
//
// Java (JDK 19+) prints the shortest decimal that uniquely identifies the value, which is what
// std::to_chars produces; only the layout differs: plain notation for 1e-3 <= |v| < 1e7 (always
// with a fractional part, e.g. "100.0"), otherwise "d.dddE[-]n".

#include <charconv>
#include <cmath>
#include <string>

namespace freerouting {

namespace detail {

template <class T>
std::string javaFloatingToString(T value) {
  if (std::isnan(value)) return "NaN";
  if (std::isinf(value)) return value > 0 ? "Infinity" : "-Infinity";
  if (value == 0) return std::signbit(value) ? "-0.0" : "0.0";
  char buffer[64];
  auto [end, ec] = std::to_chars(buffer, buffer + sizeof buffer, value, std::chars_format::scientific);
  std::string sci(buffer, end);  // e.g. "-1.2345e+07"
  std::string sign;
  std::size_t pos = 0;
  if (sci[0] == '-') {
    sign = "-";
    pos = 1;
  }
  std::size_t ePos = sci.find('e');
  std::string digits;
  for (std::size_t i = pos; i < ePos; ++i) {
    if (sci[i] != '.') digits.push_back(sci[i]);
  }
  int exponent = std::stoi(sci.substr(ePos + 1));
  T magnitude = std::fabs(value);
  if (magnitude >= T(1e-3) && magnitude < T(1e7)) {
    int pointPos = exponent + 1;  // number of integer digits
    std::string result;
    if (pointPos <= 0) {
      result = "0." + std::string(static_cast<std::size_t>(-pointPos), '0') + digits;
    } else if (pointPos >= static_cast<int>(digits.size())) {
      result = digits + std::string(static_cast<std::size_t>(pointPos) - digits.size(), '0') + ".0";
    } else {
      result = digits.substr(0, static_cast<std::size_t>(pointPos)) + "." +
               digits.substr(static_cast<std::size_t>(pointPos));
    }
    return sign + result;
  }
  std::string mantissa = digits.substr(0, 1) + "." + (digits.size() > 1 ? digits.substr(1) : "0");
  return sign + mantissa + "E" + std::to_string(exponent);
}

}  // namespace detail

/// Java Double.toString(d) / String.valueOf(double).
inline std::string javaDoubleToString(double value) { return detail::javaFloatingToString(value); }

/// Java Float.toString(f) / String.valueOf(float).
inline std::string javaFloatToString(float value) { return detail::javaFloatingToString(value); }

}  // namespace freerouting
