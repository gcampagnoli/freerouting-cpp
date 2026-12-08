#pragma once
// Port of app.freerouting.datastructures.BigIntAux

#include "freerouting/java_compat.hpp"

#include <array>
#include <bit>
#include <cstdint>

namespace freerouting::datastructures {

/// Auxiliary functions with BigInteger parameters.
class BigIntAux {
 public:
  BigIntAux() = delete;

  /// Homogeneous 3D rational coordinates (x, y, z).
  struct RationalCoordinates {
    BigInt x;
    BigInt y;
    BigInt z;
  };

  /// Calculates the determinant of the vectors (x1, y1) and (x2, y2).
  static BigInt determinant(const BigInt& x1, const BigInt& y1, const BigInt& x2,
                            const BigInt& y2) {
    return x1 * y2 - x2 * y1;
  }

  /// Adds homogeneous coordinates.
  static RationalCoordinates addRationalCoordinates(const BigInt& ax, const BigInt& ay,
                                                    const BigInt& az, const BigInt& bx,
                                                    const BigInt& by, const BigInt& bz) {
    if (az == bz) {
      return {ax + bx, ay + by, az};
    }
    return {ax * bz + bx * az, ay * bz + by * az, az * bz};
  }

  /// Auxiliary function to implement addition and translation in RationalVector and RationalPoint.
  static std::array<BigInt, 3> addRationalCoordinates(const std::array<BigInt, 3>& first,
                                                      const std::array<BigInt, 3>& second) {
    std::array<BigInt, 3> result;
    if (first[2] == second[2]) {
      // both rational numbers have the same denominator
      result[2] = first[2];
      result[0] = first[0] + second[0];
      result[1] = first[1] + second[1];
    } else {
      // multiply both denominators for the new denominator
      result[2] = first[2] * second[2];
      result[0] = first[0] * second[2] + second[0] * first[2];
      result[1] = first[1] * second[2] + second[1] * first[2];
    }
    return result;
  }

  /// Calculates the GCD of a and b interpreted as unsigned integers.
  static int32_t binaryGcd(int32_t a, int32_t b) {
    uint32_t ua = static_cast<uint32_t>(a);
    uint32_t ub = static_cast<uint32_t>(b);
    if (ub == 0) return a;
    if (ua == 0) return b;
    int ta = std::countr_zero(ua);
    int tb = std::countr_zero(ub);
    ua >>= ta;
    ub >>= tb;
    int t = ta < tb ? ta : tb;
    while (ua != ub) {
      if (ua > ub) {
        ua -= ub;
        ua >>= std::countr_zero(ua);
      } else {
        ub -= ua;
        ub >>= std::countr_zero(ub);
      }
    }
    return static_cast<int32_t>(ua << t);
  }
};

}  // namespace freerouting::datastructures
