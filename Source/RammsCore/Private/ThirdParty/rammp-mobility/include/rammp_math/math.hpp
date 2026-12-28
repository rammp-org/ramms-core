#pragma once

#include <algorithm>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numbers>
#include <type_traits>

#include "vector2d.hpp"
#include "vector3d.hpp"

#include "rammp_math/real.hpp"

/**
 * What the control laws need besides espp's vectors. Small, inline, and exact
 * about the two things that decide whether a law gives the same answer
 * everywhere: how a length is rounded, and what becomes of a value that is not
 * a number.
 */
namespace rammp {

using Vec2 = espp::Vector2d<Real>;
using Vec3 = espp::Vector3d<Real>;
/// @brief In double whatever Real is: for what is no controller's (a simulated
/// robot, a test).
using Vec2d = espp::Vector2d<double>;
using Vec3d = espp::Vector3d<double>;

/// @brief A vector in another number type.
template <typename To, typename From>
constexpr espp::Vector2d<To> cast(const espp::Vector2d<From> &v) {
  return espp::Vector2d<To>(static_cast<To>(v.x()), static_cast<To>(v.y()));
}

/// @brief No index: no leg, no point.
inline constexpr int kNone = -1;

using std::abs, std::atan, std::atan2, std::ceil, std::cos, std::exp, std::floor, std::log,
    std::sin, std::sqrt, std::tan;

/**
 * @brief The larger of two.
 * @details b when either is not a number, so max(reading, limit) is the limit when the reading is
 * no reading. (std::max gives a.) That is a second line of defence and not the first: a compiler
 * told that there are no such values (fast math) may take either. What comes in from a sensor is
 * asked for with is_finite, which holds there too.
 */
template <typename A, typename B> constexpr auto max(const A &a, const B &b) {
  using T = std::common_type_t<A, B>;
  return static_cast<T>(b) < static_cast<T>(a) ? static_cast<T>(a) : static_cast<T>(b);
}

/// @brief The smaller of two; b when either is not a number (see max()).
template <typename A, typename B> constexpr auto min(const A &a, const B &b) {
  using T = std::common_type_t<A, B>;
  return static_cast<T>(a) < static_cast<T>(b) ? static_cast<T>(a) : static_cast<T>(b);
}

constexpr auto max3(const auto &a, const auto &b, const auto &c) { return max(max(a, b), c); }
constexpr auto min3(const auto &a, const auto &b, const auto &c) { return min(min(a, b), c); }

/// @brief x within [lo, hi]; hi, where lo <= hi, when x is not a number.
constexpr auto clamp(const auto &x, const auto &lo, const auto &hi) { return max(min(x, hi), lo); }

template <std::floating_point T> constexpr T square(T x) { return x * x; }
template <std::floating_point T> constexpr T sign(T x) { return T(x > T(0)) - T(x < T(0)); }
template <std::floating_point T> constexpr T lerp(T a, T b, T t) { return a + t * (b - a); }

template <std::floating_point T> constexpr T deg_to_rad(T degrees) {
  return degrees * (std::numbers::pi_v<T> / T(180));
}
template <std::floating_point T> constexpr T rad_to_deg(T radians) {
  return radians * (T(180) / std::numbers::pi_v<T>);
}

/// @brief The angle (rad) of a sine or cosine that rounding may have put just
/// past 1.
template <std::floating_point T> T asin(T x) { return std::asin(clamp(x, T(-1), T(1))); }
template <std::floating_point T> T acos(T x) { return std::acos(clamp(x, T(-1), T(1))); }

/// @brief The nearest whole number, halves up.
template <std::floating_point T> T round(T x) { return floor(x + T(0.5)); }
template <std::floating_point T> int round_to_int(T x) { return static_cast<int>(round(x)); }
template <std::floating_point T> int ceil_to_int(T x) { return static_cast<int>(ceil(x)); }
template <std::floating_point T> int floor_to_int(T x) { return static_cast<int>(floor(x)); }

/**
 * @brief x is a number, and not infinite.
 * @details By its bits: a compiler told that there are no such values (fast math, as game engines
 * build with) takes std::isfinite for true, and a dead sensor's reading would pass. The bits are
 * read from memory it may assume nothing about (volatile), for Clang 19 and later draw the same
 * conclusion from the bits of a value that they know for a float.
 */
template <std::floating_point T> constexpr bool is_finite(const T &x) {
  using Bits = std::conditional_t<sizeof(T) == sizeof(std::uint32_t), std::uint32_t, std::uint64_t>;
  static_assert(sizeof(T) == sizeof(Bits));
  // (All but the sign and what comes after the point.)
  constexpr Bits kExponent =
      static_cast<Bits>(~Bits{0} << (std::numeric_limits<T>::digits - 1)) & (~Bits{0} >> 1);
  if (std::is_constant_evaluated()) {
    return (std::bit_cast<Bits>(x) & kExponent) != kExponent;
  }
  volatile Bits bits = std::bit_cast<Bits>(x);
  return (bits & kExponent) != kExponent;
}
template <std::floating_point T> bool is_finite(const espp::Vector2d<T> &v) {
  return is_finite(v.x()) && is_finite(v.y());
}
template <std::floating_point T> bool is_finite(const espp::Vector3d<T> &v) {
  return is_finite(v.x()) && is_finite(v.y()) && is_finite(v.z());
}

/// @brief The same angle (rad) within half a turn of 0. (What is no number comes back as it is, and
///        one so large that next to nothing of a turn is left in it as 0.)
template <std::floating_point T> constexpr T unwind_radians(T angle) {
  constexpr T kTurn = T(2) * std::numbers::pi_v<T>;
  if (!is_finite(angle)) {
    return angle;
  }
  if (angle > T(1e4) || angle < T(-1e4)) { // whole turns at once
    if (abs(angle) * std::numeric_limits<T>::epsilon() > T(1)) {
      return T(0);
    }
    angle -= kTurn * static_cast<T>(static_cast<std::int64_t>(angle / kTurn));
  }
  while (angle > std::numbers::pi_v<T>) {
    angle -= T(2) * std::numbers::pi_v<T>;
  }
  while (angle < -std::numbers::pi_v<T>) {
    angle += T(2) * std::numbers::pi_v<T>;
  }
  return angle;
}
/// @brief How far to turn (rad), the short way, to come from one angle to another.
constexpr double angle_between(double from, double to) { return unwind_radians(to - from); }

/// @brief Within tolerance of one another, each axis on its own.
template <std::floating_point T>
bool nearly_equal(T a, std::type_identity_t<T> b, std::type_identity_t<T> tolerance) {
  return abs(a - b) <= tolerance;
}
template <std::floating_point T>
bool nearly_equal(const espp::Vector2d<T> &a, const espp::Vector2d<T> &b,
                  std::type_identity_t<T> tolerance) {
  return nearly_equal(a.x(), b.x(), tolerance) && nearly_equal(a.y(), b.y(), tolerance);
}
template <std::floating_point T>
bool nearly_equal(const espp::Vector3d<T> &a, const espp::Vector3d<T> &b,
                  std::type_identity_t<T> tolerance) {
  return nearly_equal(a.x(), b.x(), tolerance) && nearly_equal(a.y(), b.y(), tolerance) &&
         nearly_equal(a.z(), b.z(), tolerance);
}
template <std::floating_point T> bool nearly_zero(T value, std::type_identity_t<T> tolerance) {
  return abs(value) <= tolerance;
}
template <std::floating_point T>
bool nearly_zero(const espp::Vector2d<T> &v, std::type_identity_t<T> tolerance = T(1e-4)) {
  return abs(v.x()) <= tolerance && abs(v.y()) <= tolerance;
}

template <std::floating_point T>
constexpr T dot(const espp::Vector2d<T> &a, const espp::Vector2d<T> &b) {
  return a.dot(b);
}
template <std::floating_point T>
constexpr T dot(const espp::Vector3d<T> &a, const espp::Vector3d<T> &b) {
  return a.dot(b);
}
template <std::floating_point T>
constexpr T cross(const espp::Vector2d<T> &a, const espp::Vector2d<T> &b) {
  return a.x() * b.y() - a.y() * b.x();
}
template <std::floating_point T>
constexpr espp::Vector3d<T> cross(const espp::Vector3d<T> &a, const espp::Vector3d<T> &b) {
  return espp::Vector3d<T>(a.y() * b.z() - a.z() * b.y(), a.z() * b.x() - a.x() * b.z(),
                           a.x() * b.y() - a.y() * b.x());
}

/// @brief From a (t 0) to b (t 1).
template <std::floating_point T>
espp::Vector2d<T> lerp(const espp::Vector2d<T> &a, const espp::Vector2d<T> &b,
                       std::type_identity_t<T> t) {
  return a + (b - a) * t;
}

/**
 * @brief The length of a vector, as sqrt(x^2 + y^2).
 * @details espp's magnitude() is this or std::hypot, by its version and type:
 * as good, a few times slower, and rounded otherwise in the last digit. The laws
 * keep to the one rounding, so that a run can be repeated.
 */
template <std::floating_point T> T length(const espp::Vector2d<T> &v) {
  return sqrt(v.magnitude_squared());
}
template <std::floating_point T> T length(const espp::Vector3d<T> &v) {
  return sqrt(v.magnitude_squared());
}
template <std::floating_point T>
T distance(const espp::Vector2d<T> &a, const espp::Vector2d<T> &b) {
  return length(a - b);
}
template <std::floating_point T>
T distance(const espp::Vector3d<T> &a, const espp::Vector3d<T> &b) {
  return length(a - b);
}

/// @brief The unit vector along v; zero for a vector too short to have a
/// direction. (Of one that is not a number, nor is what is given back; but with fast math a compiler
/// may take it for either, as with max().)
template <std::floating_point T> espp::Vector2d<T> unit(const espp::Vector2d<T> &v) {
  const T squared = v.magnitude_squared();
  return squared < T(1e-8) ? espp::Vector2d<T>{} : v * (T(1) / sqrt(squared));
}
template <std::floating_point T> espp::Vector3d<T> unit(const espp::Vector3d<T> &v) {
  const T squared = v.magnitude_squared();
  return squared < T(1e-8) ? espp::Vector3d<T>{} : v * (T(1) / sqrt(squared));
}
template <typename T> constexpr T component(const espp::Vector2d<T> &v, int index) {
  return index == 0 ? v.x() : v.y();
}
template <typename T> constexpr espp::Vector2d<T> xy(const espp::Vector3d<T> &v) {
  return espp::Vector2d<T>(v.x(), v.y());
}

/// @brief How many a container holds, as the int its indices are.
constexpr int count(const auto &values) { return static_cast<int>(std::size(values)); }
/// @brief index is one of the container's.
constexpr bool has(const auto &values, int index) { return index >= 0 && index < count(values); }
constexpr bool any_of(const auto &values, const auto &is) {
  return std::any_of(std::begin(values), std::end(values), is);
}
constexpr bool contains(const auto &values, const auto &value) {
  return std::find(std::begin(values), std::end(values), value) != std::end(values);
}

} // namespace rammp
