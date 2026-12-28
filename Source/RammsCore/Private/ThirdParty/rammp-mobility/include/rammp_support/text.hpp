#pragma once

#include <cstddef>
#include <cstdio>
#include <string>

namespace rammp {

/// @brief What printf takes for a value: a string's characters, and anything else as it is.
inline const char *printed(const std::string &value) { return value.c_str(); }
template <typename T> const T &printed(const T &value) { return value; }

/// @brief A string, printf's way; %s takes a std::string too.
template <typename... Args> std::string text(const char *format, const Args &...args) {
  const int size = std::snprintf(nullptr, 0, format, printed(args)...);
  std::string out(static_cast<std::size_t>(size > 0 ? size : 0), '\0');
  std::snprintf(out.data(), out.size() + 1, format, printed(args)...);
  return out;
}
/// @brief One that is written already.
inline std::string text(const char *written) { return written; }

} // namespace rammp
