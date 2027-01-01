#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <type_traits>
#include <utility>

/**
 * Work done side by side, by whatever the program has for it: a game engine's task graph, threads,
 * or nothing at all. An algorithm says what may run at the same time; who runs it is the program's
 * to choose, and never changes an answer.
 *
 * What is handed over does not throw: there is nobody to catch it, and it ends the program.
 */
namespace rammp {

/// @brief Who does the work.
class Workers {
public:
  /// @brief A piece of work handed over.
  class Job {
  public:
    virtual ~Job() = default;
    /// @brief It has been done. (One that is only done when it is waited for is done here.)
    virtual bool is_done() = 0;
    /// @brief Return when it has been done.
    virtual void wait() = 0;
    /// @brief It is not wanted any more: not begun, where it can still be kept from it; else return
    ///        when it has been done. It is not asked for again.
    virtual void drop() { wait(); }
  };

  virtual ~Workers() = default;
  /// @brief Call body(0) to body(count - 1), each once, on any threads and in any order, and return
  ///        when all of them have.
  virtual void for_each(int count, const std::function<void(int)> &body) = 0;
  /// @brief It does one piece after the other: nothing comes sooner for being begun before it is
  ///        known to be wanted.
  virtual bool one_by_one() const { return false; }
  /// @brief Begin work without waiting for it.
  virtual std::shared_ptr<Job> start(std::function<void()> work) = 0;

  /// @brief The program's. In turn, on the caller's own thread, until use() says otherwise: work
  ///        that was started is then done when it is asked for, and not at all when it never is.
  static Workers &current();
  /// @brief These from now on, which must outlive all work; none: in turn again. For the program's
  ///        beginning, not for while something is being worked on.
  static void use(Workers *workers);
};

/// @brief Call body(0) to body(count - 1), side by side where the program can.
inline void parallel_for(int count, const std::function<void(int)> &body) {
  Workers::current().for_each(count, body);
}

/// @brief Work that makes an R, begun before its result is needed.
template <typename R> class Task {
public:
  Task() = default;
  /// @brief Begin it.
  template <typename F> static Task start(F &&work) {
    Task task;
    task.result_ = std::make_shared<std::optional<R>>();
    task.job_ =
        Workers::current().start([result = task.result_, work = std::forward<F>(work)]() mutable {
          result->emplace(work());
        });
    return task;
  }
  /// @brief One that is done already.
  static Task done(R value) {
    Task task;
    task.result_ = std::make_shared<std::optional<R>>(std::move(value));
    return task;
  }

  bool is_valid() const { return result_ != nullptr; }
  bool is_done() const { return !job_ || job_->is_done(); }
  void wait() const {
    if (job_) {
      job_->wait();
    }
  }
  /// @brief What it makes is not wanted any more (Workers::Job::drop).
  void drop() const {
    if (job_) {
      job_->drop();
    }
  }
  /// @brief What it made, once it has.
  R &result() const {
    wait();
    return **result_;
  }

private:
  std::shared_ptr<std::optional<R>> result_;
  std::shared_ptr<Workers::Job> job_;
};

} // namespace rammp
