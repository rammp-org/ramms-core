#pragma once

/**
 * The number these components compute with: double, or float where RAMMP_REAL_FLOAT is defined (a
 * microcontroller, whose floating point unit has no double). It is one choice for a whole program.
 *
 * With double the control laws give the same answers, to the last bit, wherever they are built the
 * same way on the same C library: that is what a simulation and its replay need. With float they differ from those by
 * less than a sensor's noise (the README has the figures).
 */
namespace rammp {
#ifdef RAMMP_REAL_FLOAT
using Real = float;
inline constexpr bool kSinglePrecision = true;
#else
using Real = double;
inline constexpr bool kSinglePrecision = false;
#endif

/// @brief What two numbers of a few hundred at most (cm, degrees, seconds) may differ by from
/// rounding alone: a change smaller than this is none.
inline constexpr Real kRounding = kSinglePrecision ? 1.0e-5 : 1.0e-9;
} // namespace rammp
