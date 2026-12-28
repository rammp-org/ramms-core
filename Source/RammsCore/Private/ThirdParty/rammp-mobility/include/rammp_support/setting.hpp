#pragma once

#include <atomic>
#include <string_view>
#include <type_traits>

/**
 * A number of an algorithm's that can be changed by its name while the program runs: from a
 * console, a command line, a test. For what is tried and compared (a rule switched off, a threshold
 * moved), not for what describes a robot: that belongs in the algorithm's own tuning, which is
 * passed in.
 *
 * Each is one for the whole program, and there is a list of all of them, so that a program can
 * offer them under names of its own without naming them one by one. They are in it, and have their
 * values, once the program's own objects at namespace scope have been made: before main(), an
 * algorithm that is asked reads 0 for one that is not there yet. A program that links the library
 * as an archive has those of the parts it uses.
 */
namespace rammp {

/// @brief What every setting has, whatever its type: enough to list it, read it and set it.
class AnySetting {
public:
  AnySetting(const AnySetting &) = delete;
  AnySetting &operator=(const AnySetting &) = delete;

  /// @brief Its name: words joined, in a group ("Curb.PreferFloor").
  std::string_view name() const { return name_; }
  /// @brief What it does, and what its values mean.
  std::string_view help() const { return help_; }
  /// @brief A whole number (an int's), or one with a fraction (a float's).
  bool is_whole() const { return whole_; }
  double number() const {
    return whole_ ? static_cast<double>(int_.load(kOrder))
                  : static_cast<double>(float_.load(kOrder));
  }
  /// @brief Set from a number of either kind; a whole one takes it without its fraction, and as near
  ///        as an int comes. What is not a number changes nothing.
  void set_number(double value);
  /// @brief What it was built with.
  double default_number() const { return default_; }
  void reset() { set_number(default_); }

  /// @brief All of the program's, in no order: for (AnySetting *s = first(); s; s = s->next()).
  static AnySetting *first();
  AnySetting *next() const { return next_; }
  /// @brief The one of this name, whatever its letters' case; none, a null pointer.
  static AnySetting *find(std::string_view name);

protected:
  AnySetting(const char *name, const char *help, bool whole, double value);
  ~AnySetting();

  static constexpr std::memory_order kOrder = std::memory_order_relaxed;
  std::atomic<int> int_{0};
  std::atomic<float> float_{0.0f};

private:
  std::string_view name_;
  std::string_view help_;
  bool whole_;
  double default_;
  AnySetting *next_;
};

/**
 * @brief A setting: an int (switches too, 0 and 1) or a float.
 * @details Read and set from any thread. It is one value, not a set of them that change together:
 *          what must hold still over a computation reads it once at its start.
 */
template <typename T> class Setting : public AnySetting {
  static_assert(std::is_same_v<T, int> || std::is_same_v<T, float>);

public:
  Setting(const char *name, T value, const char *help)
      : AnySetting(name, help, std::is_same_v<T, int>, static_cast<double>(value)) {}

  T get() const {
    if constexpr (std::is_same_v<T, float>) {
      return float_.load(kOrder);
    } else {
      return int_.load(kOrder);
    }
  }
  void set(T value) { set_number(static_cast<double>(value)); }
};

/// @brief A setting at another value for as long as this lives: for a test or one run of a sweep.
class SettingFor {
public:
  SettingFor(std::string_view name, double value);
  ~SettingFor();
  SettingFor(const SettingFor &) = delete;
  SettingFor &operator=(const SettingFor &) = delete;
  /// @brief There is one of this name.
  bool found() const { return setting_ != nullptr; }

private:
  AnySetting *setting_;
  double was_{0.0};
};

} // namespace rammp
