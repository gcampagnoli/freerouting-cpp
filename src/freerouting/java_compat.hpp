#pragma once
// Helpers that reproduce Java numeric semantics in C++.

#include <boost/multiprecision/cpp_int.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace freerouting {

/// Java BigInteger. Expression templates are disabled so every operation yields a plain value
/// (as in Java); this avoids dangling `auto` expressions in code ported line by line.
using BigInt = boost::multiprecision::number<boost::multiprecision::cpp_int_backend<>,
                                             boost::multiprecision::et_off>;

/// Java BigInteger.signum()
inline int bigSignum(const BigInt& v) { return v.sign(); }

/// Java BigInteger.mod(m): result is always in [0, m). m must be > 0.
inline BigInt javaMod(const BigInt& v, const BigInt& m) {
  BigInt r = v % m;  // sign follows the dividend, like Java's remainder
  if (r.sign() < 0) r += m;
  return r;
}

/// Java BigInteger.intValue(): the low-order 32 bits, two's complement.
inline int32_t bigToInt(const BigInt& v) {
  BigInt mag = abs(v);
  uint32_t low = static_cast<uint32_t>(mag & BigInt(0xFFFFFFFFu));
  if (v.sign() < 0) low = ~low + 1u;
  return static_cast<int32_t>(low);
}

/// Java BigInteger.longValue(): the low-order 64 bits, two's complement.
inline int64_t bigToLong(const BigInt& v) {
  BigInt mag = abs(v);
  uint64_t low = static_cast<uint64_t>(mag & BigInt(0xFFFFFFFFFFFFFFFFull));
  if (v.sign() < 0) low = ~low + 1u;
  return static_cast<int64_t>(low);
}

/// Java BigInteger.intValueExact()
inline int32_t bigToIntExact(const BigInt& v) {
  if (v > std::numeric_limits<int32_t>::max() || v < std::numeric_limits<int32_t>::min()) {
    throw std::overflow_error("BigInteger out of int range");
  }
  return static_cast<int32_t>(v);
}

/// Java BigInteger.compareTo: always -1, 0 or 1.
inline int bigCompare(const BigInt& a, const BigInt& b) {
  int c = a.compare(b);
  return c < 0 ? -1 : (c > 0 ? 1 : 0);
}

/// Java BigInteger.modInverse(m). m must be > 0; throws if not invertible.
inline BigInt javaModInverse(const BigInt& v, const BigInt& m) {
  if (m.sign() <= 0) throw std::domain_error("BigInteger: modulus not positive");
  if (m == 1) return 0;
  BigInt a = javaMod(v, m);
  BigInt oldR = a, r = m, oldS = 1, s = 0;
  while (r != 0) {
    BigInt q = oldR / r;
    BigInt tmp = oldR - q * r;
    oldR = r;
    r = tmp;
    tmp = oldS - q * s;
    oldS = s;
    s = tmp;
  }
  if (oldR != 1) throw std::domain_error("BigInteger not invertible.");
  return javaMod(oldS, m);
}

/// Java BigInteger.hashCode(): needed where Java uses it for deterministic ids.
inline int32_t javaBigHash(const BigInt& v) {
  if (v.sign() == 0) return 0;
  std::vector<uint32_t> words;
  export_bits(abs(v), std::back_inserter(words), 32);  // most significant word first
  uint32_t h = 0;
  for (uint32_t w : words) h = 31u * h + w;
  int32_t result = static_cast<int32_t>(h);
  return v.sign() < 0 ? static_cast<int32_t>(0u - static_cast<uint32_t>(result)) : result;
}

/// Java Math.rint: round half to even.
inline double javaRint(double d) { return std::nearbyint(d); }

/// Java Math.floorMod(int, int)
inline int32_t javaFloorMod(int32_t x, int32_t y) {
  int32_t m = x % y;
  if (m != 0 && ((m < 0) != (y < 0))) m += y;
  return m;
}

/// Java Math.floorDiv(int, int)
inline int32_t javaFloorDiv(int32_t x, int32_t y) {
  int32_t q = x / y;
  if ((x % y != 0) && ((x < 0) != (y < 0))) --q;
  return q;
}

/// Java BigInteger.doubleValue()
inline double bigToDouble(const BigInt& v) { return v.convert_to<double>(); }

/// Java (int) cast of a double: truncation, saturating, NaN -> 0.
inline int32_t javaDoubleToInt(double d) {
  if (std::isnan(d)) return 0;
  if (d >= 2147483647.0) return std::numeric_limits<int32_t>::max();
  if (d <= -2147483648.0) return std::numeric_limits<int32_t>::min();
  return static_cast<int32_t>(d);
}

/// Java (long) cast of a double: truncation, saturating, NaN -> 0.
inline int64_t javaDoubleToLong(double d) {
  if (std::isnan(d)) return 0;
  if (d >= 9223372036854775807.0) return std::numeric_limits<int64_t>::max();
  if (d <= -9223372036854775808.0) return std::numeric_limits<int64_t>::min();
  return static_cast<int64_t>(d);
}

/// Java Math.round(double) -> long: floor(x + 0.5), saturating, NaN -> 0.
inline int64_t javaRound(double d) {
  if (std::isnan(d)) return 0;
  return javaDoubleToLong(std::floor(d + 0.5));
}

/// Java Math.round(float) -> int.
inline int32_t javaRoundF(float f) {
  if (std::isnan(f)) return 0;
  return javaDoubleToInt(std::floor(static_cast<double>(f) + 0.5));
}

/// Java Math.abs(int): note abs(INT_MIN) == INT_MIN in Java (wrap-around).
inline int32_t javaAbs(int32_t v) {
  return v < 0 ? static_cast<int32_t>(0u - static_cast<uint32_t>(v)) : v;
}

/// Java Double.compare
inline int javaDoubleCompare(double a, double b) {
  if (a < b) return -1;
  if (a > b) return 1;
  // handles 0.0/-0.0 and NaN like Java
  int64_t ba, bb;
  static_assert(sizeof(double) == sizeof(int64_t));
  std::memcpy(&ba, &a, sizeof ba);
  std::memcpy(&bb, &b, sizeof bb);
  if (std::isnan(a)) ba = 0x7ff8000000000000LL;
  if (std::isnan(b)) bb = 0x7ff8000000000000LL;
  return ba == bb ? 0 : (ba < bb ? -1 : 1);
}

/// Bit-exact emulation of java.util.Random (48-bit linear congruential generator), so that code
/// seeding a Random produces the same sequence as the Java original.
class JavaRandom {
 public:
  explicit JavaRandom(int64_t seed) { setSeed(seed); }

  void setSeed(int64_t seed) { seed_ = (seed ^ kMultiplier) & kMask; }

  /// Random.nextInt()
  int32_t nextInt() { return next(32); }

  /// Random.nextInt(bound), bound > 0.
  int32_t nextInt(int32_t bound) {
    if (bound <= 0) throw std::invalid_argument("bound must be positive");
    int32_t r = next(31);
    int32_t m = bound - 1;
    if ((bound & m) == 0) {
      return static_cast<int32_t>((static_cast<int64_t>(bound) * r) >> 31);
    }
    // Java: for (int u = r; u - (r = u % bound) + m < 0; u = next(31));  (int overflow wraps)
    for (int32_t u = r;; u = next(31)) {
      r = u % bound;
      if (static_cast<int32_t>(static_cast<uint32_t>(u) - static_cast<uint32_t>(r) +
                               static_cast<uint32_t>(m)) >= 0) {
        break;
      }
    }
    return r;
  }

  /// Random.nextDouble()
  double nextDouble() {
    int64_t hi = static_cast<int64_t>(next(26)) << 27;
    return static_cast<double>(hi + next(27)) * 0x1.0p-53;
  }

 private:
  static constexpr int64_t kMultiplier = 0x5DEECE66DLL;
  static constexpr int64_t kAddend = 0xBLL;
  static constexpr int64_t kMask = (int64_t{1} << 48) - 1;

  int32_t next(int bits) {
    seed_ = static_cast<int64_t>((static_cast<uint64_t>(seed_) * static_cast<uint64_t>(kMultiplier) +
                                  static_cast<uint64_t>(kAddend)) &
                                 static_cast<uint64_t>(kMask));
    return static_cast<int32_t>(static_cast<uint64_t>(seed_) >> (48 - bits));
  }

  int64_t seed_;
};

/// Where Java would throw a NullPointerException (unboxing or dereferencing null). Callers that
/// catch Java's RuntimeException catch std::runtime_error.
[[noreturn]] inline void throwJavaNullPointer(const std::string& where) {
  throw std::runtime_error("NullPointerException: " + where);
}

/// java.util.Collections.shuffle(list, rnd) for a random access list.
template <typename RandomAccessContainer>
void javaShuffle(RandomAccessContainer& list, JavaRandom& rnd) {
  using std::swap;
  for (int32_t i = static_cast<int32_t>(list.size()); i > 1; --i) {
    swap(list[static_cast<size_t>(i - 1)], list[static_cast<size_t>(rnd.nextInt(i))]);
  }
}
/// The iteration order of a java.util.HashMap / HashSet (default capacity and load factor, no
/// removals), given its keys in insertion order and their Java hashCode values. Bins are
/// assumed linked (not treeified), which keeps insertion order within a bucket.
template <typename K, typename HashFn>
std::vector<K> javaHashMapOrder(const std::vector<K>& keysInInsertionOrder, HashFn javaHashCode) {
  size_t capacity = 16;
  while (keysInInsertionOrder.size() > capacity * 3 / 4) capacity *= 2;
  std::vector<std::pair<size_t, size_t>> order;  // (bucket, insertion index)
  order.reserve(keysInInsertionOrder.size());
  for (size_t i = 0; i < keysInInsertionOrder.size(); ++i) {
    uint32_t h = static_cast<uint32_t>(javaHashCode(keysInInsertionOrder[i]));
    order.emplace_back(static_cast<size_t>(h ^ (h >> 16)) & (capacity - 1), i);
  }
  std::stable_sort(order.begin(), order.end(),
                   [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<K> result;
  result.reserve(order.size());
  for (const auto& entry : order) result.push_back(keysInInsertionOrder[entry.second]);
  return result;
}
}  // namespace freerouting
