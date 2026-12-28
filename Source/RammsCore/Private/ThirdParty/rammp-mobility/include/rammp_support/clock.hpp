#pragma once

#include <chrono>

namespace rammp {

/// @brief A clock (s) that only goes forward, from no moment in particular: for how long something
///        took.
inline double clock_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

} // namespace rammp
