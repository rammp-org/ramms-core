#include "rammp_support/workers.hpp"

#include <atomic>
#include <functional>
#include <memory>
#include <utility>

namespace rammp {
namespace {

/// All of it on the caller's thread, when it is asked for.
class InTurn : public Workers {
  class Later : public Job {
  public:
    explicit Later(std::function<void()> work)
        : work_(std::move(work)) {}
    bool is_done() override {
      wait();
      return true;
    }
    void wait() override {
      if (work_) {
        std::exchange(work_, nullptr)();
      }
    }
    void drop() override { work_ = nullptr; }

  private:
    std::function<void()> work_;
  };

public:
  void for_each(int count, const std::function<void(int)> &body) override {
    for (int index = 0; index < count; ++index) {
      body(index);
    }
  }
  bool one_by_one() const override { return true; }
  std::shared_ptr<Job> start(std::function<void()> work) override {
    return std::make_shared<Later>(std::move(work));
  }
};

InTurn &in_turn() {
  static InTurn workers;
  return workers;
}
std::atomic<Workers *> chosen{nullptr};

} // namespace

Workers &Workers::current() {
  Workers *workers = chosen.load(std::memory_order_acquire);
  return workers ? *workers : in_turn();
}

void Workers::use(Workers *workers) { chosen.store(workers, std::memory_order_release); }

} // namespace rammp
