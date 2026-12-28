#include "rammp_support/setting.hpp"

#include <cstdint>

namespace rammp {
namespace {
// (A function's own, so that it is there before the first setting of any file is made.)
AnySetting *&head() {
  static AnySetting *first = nullptr;
  return first;
}
char lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }
} // namespace

AnySetting::AnySetting(const char *name, const char *help, bool whole, double value)
    : name_(name)
    , help_(help)
    , whole_(whole)
    , default_(value)
    , next_(head()) {
  set_number(value);
  head() = this;
}

AnySetting::~AnySetting() {
  for (AnySetting **at = &head(); *at; at = &(*at)->next_) {
    if (*at == this) {
      *at = next_;
      return;
    }
  }
}

void AnySetting::set_number(double value) {
  if (whole_) {
    int_.store(static_cast<int>(value), kOrder);
  } else {
    float_.store(static_cast<float>(value), kOrder);
  }
}

AnySetting *AnySetting::first() { return head(); }

AnySetting *AnySetting::find(std::string_view name) {
  for (AnySetting *at = first(); at; at = at->next()) {
    if (std::equal(name.begin(), name.end(), at->name_.begin(), at->name_.end(),
                   [](char a, char b) { return lower(a) == lower(b); })) {
      return at;
    }
  }
  return nullptr;
}

SettingFor::SettingFor(std::string_view name, double value)
    : setting_(AnySetting::find(name)) {
  if (setting_) {
    was_ = setting_->number();
    setting_->set_number(value);
  }
}

SettingFor::~SettingFor() {
  if (setting_) {
    setting_->set_number(was_);
  }
}

} // namespace rammp
