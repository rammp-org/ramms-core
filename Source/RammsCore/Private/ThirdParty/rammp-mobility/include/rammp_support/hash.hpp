#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rammp {

/// @brief A number that tells bytes apart, for a table's keys: not a secret's, and not to be kept
///        from one computer to another.
inline std::uint64_t hash64(const void *bytes, std::size_t size, std::uint64_t seed = 0x5bd1e995) {
  const auto mix = [](std::uint64_t h) {
    h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ull;
    h = (h ^ (h >> 27)) * 0x94D049BB133111EBull;
    return h ^ (h >> 31);
  };
  const auto *at = static_cast<const unsigned char *>(bytes);
  std::uint64_t h = mix(seed ^ (size * 0x9E3779B97F4A7C15ull));
  for (; size >= 8; size -= 8, at += 8) {
    std::uint64_t word;
    std::memcpy(&word, at, 8);
    h = mix(h ^ word) + 0x9E3779B97F4A7C15ull;
  }
  std::uint64_t word = 0;
  if (size > 0) { // (none: at may be a null pointer)
    std::memcpy(&word, at, size);
  }
  return mix(h ^ word ^ (static_cast<std::uint64_t>(size) << 56));
}

} // namespace rammp
