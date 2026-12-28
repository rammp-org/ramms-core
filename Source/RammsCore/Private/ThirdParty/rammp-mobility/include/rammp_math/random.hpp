#pragma once

#include <bit>
#include <cstdint>

namespace rammp {

/**
 * @brief Numbers that repeat for a seed, the same on every machine and with every compiler (the
 *        standard library's distributions differ from one to another).
 * @details A linear congruential generator, the one behind Unreal's FRandomStream: what draws from
 *          it is the same there and here. Good enough to pick samples and shake a simulation with.
 */
class Random {
public:
  explicit Random(std::uint32_t seed)
      : state_(seed) {}

  /// @brief In [0, 1).
  double next() { return fraction(); }
  /// @brief In [low, high).
  double in(double low, double high) { return low + (high - low) * next(); }
  /// @brief A whole number, low and high among them (at most 2^23 of them can come up).
  int pick(int low, int high) {
    const auto count = static_cast<float>(std::int64_t{high} - low + 1);
    return static_cast<int>(low + static_cast<std::int64_t>(fraction() * count));
  }

private:
  float fraction() {
    state_ = state_ * 196314165u + 907633515u;
    return std::bit_cast<float>(0x3F800000u | (state_ >> 9)) - 1.0f;
  }

  std::uint32_t state_;
};

} // namespace rammp
