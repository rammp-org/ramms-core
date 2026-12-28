#pragma once

#include <cassert>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <span>
#include <utility>

namespace rammp {

/**
 * @brief A vector whose first N are held in place, and which moves to the heap when there are more.
 * @details Used as std::vector is, for the short lists of an inner loop: no allocation for the
 *          usual few, and no limit. Where there may be no heap at all, FixedVector.
 */
template <typename T, std::size_t N> class SmallVector {
public:
  using value_type = T;

  SmallVector() = default;
  SmallVector(std::initializer_list<T> values) { append({values.begin(), values.size()}); }
  explicit SmallVector(std::span<const T> values) { append(values); }
  SmallVector(const SmallVector &other) { append(other); }
  SmallVector(SmallVector &&other) noexcept { take(other); }
  SmallVector &operator=(const SmallVector &other) {
    if (this != &other) {
      clear();
      append(other);
    }
    return *this;
  }
  SmallVector &operator=(SmallVector &&other) noexcept {
    if (this != &other) {
      clear();
      take(other);
    }
    return *this;
  }
  ~SmallVector() {
    clear();
    release();
  }

  std::size_t size() const { return size_; }
  std::size_t capacity() const { return capacity_; }
  bool empty() const { return size_ == 0; }
  T *data() { return data_; }
  const T *data() const { return data_; }
  T &operator[](std::size_t index) {
    assert(index < size_);
    return data_[index];
  }
  const T &operator[](std::size_t index) const {
    assert(index < size_);
    return data_[index];
  }
  T *begin() { return data_; }
  T *end() { return data_ + size_; }
  const T *begin() const { return data_; }
  const T *end() const { return data_ + size_; }
  T &front() { return (*this)[0]; }
  const T &front() const { return (*this)[0]; }
  T &back() { return (*this)[size_ - 1]; }
  const T &back() const { return (*this)[size_ - 1]; }

  void clear() {
    std::destroy_n(data_, size_);
    size_ = 0;
  }
  void reserve(std::size_t count) {
    if (count <= capacity_) {
      return;
    }
    T *moved = std::allocator<T>().allocate(count);
    std::uninitialized_move_n(data_, size_, moved);
    std::destroy_n(data_, size_);
    release();
    data_ = moved;
    capacity_ = count;
  }
  /// @brief One more, made of args: the new one.
  template <typename... Args> T &emplace_back(Args &&...args) {
    if (size_ == capacity_) {
      // (Made before the others move: args may be one of them.)
      T value(std::forward<Args>(args)...);
      reserve(2 * capacity_);
      std::construct_at(data_ + size_, std::move(value));
    } else {
      std::construct_at(data_ + size_, std::forward<Args>(args)...);
    }
    return data_[size_++];
  }
  void push_back(const T &value) { emplace_back(value); }
  void push_back(T &&value) { emplace_back(std::move(value)); }
  void pop_back() {
    assert(size_ > 0);
    std::destroy_at(data_ + --size_);
  }
  /// @brief Without the one at index: those after it move up.
  void erase(std::size_t index) {
    std::move(data_ + index + 1, data_ + size_, data_ + index);
    pop_back();
  }
  /// @brief These after the others; they may not be some of its own.
  void append(std::span<const T> values) {
    reserve(size_ + values.size());
    std::uninitialized_copy_n(values.data(), values.size(), data_ + size_);
    size_ += values.size();
  }
  /// @brief count values, each the one given.
  void assign(std::size_t count, T value) {
    clear();
    reserve(count);
    std::uninitialized_fill_n(data_, count, value);
    size_ = count;
  }
  /// @brief The first count, with new ones as T makes them where there were fewer.
  void resize(std::size_t count) {
    reserve(count);
    if (count > size_) {
      std::uninitialized_value_construct_n(data_ + size_, count - size_);
    } else {
      std::destroy_n(data_ + count, size_ - count);
    }
    size_ = count;
  }

  // NOLINTNEXTLINE(google-explicit-constructor): it is a list, wherever a list is read
  operator std::span<const T>() const { return {data_, size_}; }

private:
  T *in_place() { return reinterpret_cast<T *>(place_); }
  void release() {
    if (data_ != in_place()) {
      std::allocator<T>().deallocate(data_, capacity_);
      data_ = in_place();
      capacity_ = N;
    }
  }
  /// (This one empty, and other left empty.)
  void take(SmallVector &other) {
    if (other.data_ != other.in_place()) {
      release();
      data_ = std::exchange(other.data_, other.in_place());
      capacity_ = std::exchange(other.capacity_, N);
      size_ = std::exchange(other.size_, 0);
      return;
    }
    // (There is room: in place, other has no more than N.)
    std::uninitialized_move_n(other.data_, other.size_, data_);
    size_ = other.size_;
    other.clear();
  }

  static_assert(N > 0);
  alignas(T) std::byte place_[N * sizeof(T)];
  T *data_{in_place()};
  std::size_t capacity_{N};
  std::size_t size_{0};
};

} // namespace rammp
