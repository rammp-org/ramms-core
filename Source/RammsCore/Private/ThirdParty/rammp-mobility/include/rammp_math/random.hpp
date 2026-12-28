#pragma once

#include <cstdint>

namespace rammp {

/**
 * @brief Numbers that repeat for a seed, the same on every machine and with every compiler (the
 *        standard library's distributions differ from one to another).
 */
class Random {
public:
  explicit Random(std::uint32_t seed)
      : state_(seed) {}

  /// @brief In [0, 1).
  double next() { return static_cast<double>(bits() >> 11) * 0x1.0p-53; }
  /// @brief In [low, high).
  double in(double low, double high) { return low + (high - low) * next(); }
  /// @brief A whole number, low and high among them.
  int pick(int low, int high) {
    return low + static_cast<int>(bits() % static_cast<std::uint64_t>(high - low + 1));
  }

private:
  std::uint64_t bits() {
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }

  std::uint64_t state_;
};

} // namespace rammp
