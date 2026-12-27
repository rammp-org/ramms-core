#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <initializer_list>
#include <span>

namespace rammp {

/**
 * @brief A vector of at most N, held in place: it never allocates, so it can be
 * used in a control loop and on a microcontroller.
 * @details Used as std::vector is. What does not fit is a mistake of the
 * caller's: an assertion in a debug build, and left out in a release build.
 */
template <typename T, std::size_t N> class FixedVector {
public:
  using value_type = T;

  constexpr FixedVector() = default;
  constexpr FixedVector(std::initializer_list<T> values) {
    append({values.begin(), values.size()});
  }
  constexpr explicit FixedVector(std::span<const T> values) { append(values); }
  constexpr FixedVector &operator=(std::span<const T> values) {
    clear();
    append(values);
    return *this;
  }

  static constexpr std::size_t capacity() { return N; }
  constexpr std::size_t size() const { return size_; }
  constexpr bool empty() const { return size_ == 0; }

  constexpr void clear() { size_ = 0; }
  constexpr void push_back(const T &value) {
    assert(size_ < N);
    if (size_ < N) {
      values_[size_++] = value;
    }
  }
  /// @brief One more, as T makes it: the new one.
  constexpr T &emplace_back() {
    push_back(T{});
    return back();
  }
  constexpr void append(std::span<const T> values) {
    for (const T &value : values) {
      push_back(value);
    }
  }
  /// @brief count values, each the one given.
  constexpr void assign(std::size_t count, const T &value) {
    assert(count <= N);
    size_ = std::min(count, N);
    std::fill_n(values_.begin(), size_, value);
  }
  constexpr void resize(std::size_t count) {
    assert(count <= N);
    count = std::min(count, N);
    for (std::size_t i = size_; i < count; ++i) {
      values_[i] = T{};
    }
    size_ = count;
  }
  constexpr void pop_back() {
    assert(size_ > 0);
    size_ -= size_ > 0;
  }
  /// @brief The first count of them gone, the others moved up.
  constexpr void drop_front(std::size_t count = 1) {
    assert(count <= size_);
    count = std::min(count, size_);
    std::move(begin() + count, end(), begin());
    size_ -= count;
  }

  constexpr T *data() { return values_.data(); }
  constexpr const T *data() const { return values_.data(); }
  constexpr T &operator[](std::size_t index) {
    assert(index < size_);
    return values_[index];
  }
  constexpr const T &operator[](std::size_t index) const {
    assert(index < size_);
    return values_[index];
  }
  constexpr T &back() { return (*this)[size_ - 1]; }
  constexpr const T &back() const { return (*this)[size_ - 1]; }

  constexpr T *begin() { return data(); }
  constexpr T *end() { return data() + size_; }
  constexpr const T *begin() const { return data(); }
  constexpr const T *end() const { return data() + size_; }

  constexpr bool operator==(const FixedVector &other) const {
    return std::equal(begin(), end(), other.begin(), other.end());
  }

private:
  std::array<T, N> values_{};
  std::size_t size_{0};
};

} // namespace rammp
