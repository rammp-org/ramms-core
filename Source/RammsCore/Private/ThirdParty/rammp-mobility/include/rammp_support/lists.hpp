#pragma once

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

/**
 * What lists, maps and strings are asked all the time, in a word each.
 */
namespace rammp {

/// @brief Where the first value is that is(value) holds for; -1: nowhere.
constexpr int index_of(const auto &values, const auto &is) {
  const auto at = std::find_if(std::begin(values), std::end(values), is);
  return at == std::end(values) ? -1 : static_cast<int>(std::distance(std::begin(values), at));
}

/// @brief value after the others, unless it is among them.
template <typename List> void add_unique(List &values, const typename List::value_type &value) {
  if (std::find(values.begin(), values.end(), value) == values.end()) {
    values.push_back(value);
  }
}

/// @brief More after the others.
template <typename T> void append(std::vector<T> &values, std::span<const T> more) {
  values.insert(values.end(), more.begin(), more.end());
}
template <typename T> void append(std::vector<T> &values, const std::vector<T> &more) {
  values.insert(values.end(), more.begin(), more.end());
}
/// @brief The same, moved: more is left with what a move leaves of them.
template <typename T> void append(std::vector<T> &values, std::vector<T> &&more) {
  values.insert(values.end(), std::make_move_iterator(more.begin()),
                std::make_move_iterator(more.end()));
}

/**
 * @brief In order by less, the same on every machine.
 * @details std::sort leaves equal values in an order that differs from one standard library to
 *          another, and which of two equal wheels goes first is what a robot does. Here a few are
 *          sorted by putting the greatest last (of equals, the first), then the greatest of the
 *          rest; and more than a few keep the order that equals had.
 */
template <typename List, typename Less> void sort(List &values, const Less &less) {
  const std::size_t size = values.size();
  if (size > 8) {
    std::stable_sort(values.begin(), values.end(), less);
    return;
  }
  for (std::size_t end = size; end > 1; --end) {
    std::size_t greatest = 0;
    for (std::size_t at = 1; at < end; ++at) {
      greatest = less(values[greatest], values[at]) ? at : greatest;
    }
    std::swap(values[greatest], values[end - 1]);
  }
}
template <typename List> void sort(List &values) { sort(values, std::less<>()); }

/// @brief A map's value for a key; none, a null pointer.
template <typename Map, typename Key> auto *find_in(Map &map, const Key &key) {
  const auto at = map.find(key);
  return at == map.end() ? nullptr : &at->second;
}

/// @brief The text has these words in it, whatever the case of either's letters.
inline bool mentions(std::string_view text, std::string_view words) {
  const auto lower = [](char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c; };
  return std::search(text.begin(), text.end(), words.begin(), words.end(),
                     [&](char a, char b) { return lower(a) == lower(b); }) != text.end() ||
         words.empty();
}

/// @brief All of them in one, with something between.
inline std::string join(std::span<const std::string> parts, std::string_view between) {
  std::string out;
  for (const std::string &part : parts) {
    if (&part != &parts.front()) {
      out += between;
    }
    out += part;
  }
  return out;
}

} // namespace rammp
