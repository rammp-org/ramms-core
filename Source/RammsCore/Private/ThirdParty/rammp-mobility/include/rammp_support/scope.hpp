#pragma once

#include <utility>

namespace rammp {

/// @brief Call something when the scope is left, however it is left.
template <typename F> class OnExit {
public:
  explicit OnExit(F work)
      : work_(std::move(work)) {}
  ~OnExit() { work_(); }
  OnExit(const OnExit &) = delete;
  OnExit &operator=(const OnExit &) = delete;

private:
  F work_;
};

/// @brief A variable at another value until the scope is left.
template <typename T> class ValueFor {
public:
  ValueFor(T &variable, T value)
      : variable_(variable)
      , was_(std::exchange(variable, std::move(value))) {}
  ~ValueFor() { variable_ = std::move(was_); }
  ValueFor(const ValueFor &) = delete;
  ValueFor &operator=(const ValueFor &) = delete;

private:
  T &variable_;
  T was_;
};

} // namespace rammp
