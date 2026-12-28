#include "rammp_support/threads.hpp"

#include <atomic>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace rammp {

/// One piece of work: begun by whoever comes first, a thread or the one who waits for it.
struct Threads::Piece : public Workers::Job {
  explicit Piece(std::function<void()> what)
      : work(std::move(what)) {}

  /// Do it, if nobody has begun it. (noexcept: what throws ends the program here, rather than
  /// leave whoever waits for it waiting, or others at work on what is gone.)
  bool take(bool wanted = true) noexcept {
    if (begun.exchange(true)) {
      return false;
    }
    if (wanted) {
      work();
    }
    work = nullptr;
    {
      std::lock_guard lock(mutex);
      done = true;
    }
    finished.notify_all();
    return true;
  }
  bool is_done() override {
    std::lock_guard lock(mutex);
    return done;
  }
  void wait() override {
    if (!take()) {
      std::unique_lock lock(mutex);
      finished.wait(lock, [this] { return done; });
    }
  }
  void drop() override {
    if (!take(/*wanted=*/false)) {
      wait();
    }
  }

  std::function<void()> work;
  std::atomic<bool> begun{false};
  std::mutex mutex;
  std::condition_variable finished;
  bool done{false};
};

Threads::Threads(int count) {
  if (count <= 0) {
    count = std::max(1, static_cast<int>(std::thread::hardware_concurrency()) - 1);
  }
  threads_.reserve(static_cast<std::size_t>(count));
  for (int index = 0; index < count; ++index) {
    threads_.emplace_back([this] { run(); });
  }
}

Threads::~Threads() {
  {
    std::lock_guard lock(mutex_);
    ending_ = true;
    pieces_.clear();
  }
  waiting_.notify_all();
  for (std::thread &thread : threads_) {
    thread.join();
  }
}

void Threads::run() {
  while (true) {
    std::shared_ptr<Piece> piece;
    {
      std::unique_lock lock(mutex_);
      waiting_.wait(lock, [this] { return ending_ || !pieces_.empty(); });
      if (ending_) {
        return;
      }
      piece = std::move(pieces_.front());
      pieces_.pop_front();
    }
    piece->take();
  }
}

void Threads::hand_over(std::shared_ptr<Piece> piece) {
  {
    std::lock_guard lock(mutex_);
    pieces_.push_back(std::move(piece));
  }
  waiting_.notify_one();
}

std::shared_ptr<Workers::Job> Threads::start(std::function<void()> work) {
  auto piece = std::make_shared<Piece>(std::move(work));
  hand_over(piece);
  return piece;
}

void Threads::for_each(int count, const std::function<void(int)> &body) {
  if (count <= 1) {
    if (count == 1) {
      body(0);
    }
    return;
  }
  // Each helper, and the caller, takes the next index there is until there are none.
  std::atomic<int> next{0};
  const auto share = [&next, &body, count]() noexcept {
    for (int index = next.fetch_add(1); index < count; index = next.fetch_add(1)) {
      body(index);
    }
  };
  std::vector<std::shared_ptr<Piece>> helpers;
  for (int helper = 0; helper < std::min(count - 1, size()); ++helper) {
    helpers.push_back(std::make_shared<Piece>(share));
    hand_over(helpers.back());
  }
  share();
  // (One that nobody has begun by now has nothing left to do, and is done here at once.)
  for (const std::shared_ptr<Piece> &helper : helpers) {
    helper->wait();
  }
}

} // namespace rammp
