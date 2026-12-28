#pragma once

#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "rammp_support/workers.hpp"

namespace rammp {

/**
 * @brief Workers on threads of their own, for a program that has nothing better.
 * @details Who waits helps: for_each does its share on the caller's thread, and a job waited for
 *          that nobody has begun is done by the one who waits. So work may start work.
 */
class Threads : public Workers {
public:
  /// @param count How many threads besides the caller's; 0: one less than the computer runs at
  /// once.
  explicit Threads(int count = 0);
  /// @brief Work that nobody has begun is dropped; what has been begun is waited for.
  ~Threads() override;

  void for_each(int count, const std::function<void(int)> &body) override;
  std::shared_ptr<Job> start(std::function<void()> work) override;
  int size() const { return static_cast<int>(threads_.size()); }

private:
  struct Piece;
  void run();
  void hand_over(std::shared_ptr<Piece> piece);

  std::mutex mutex_;
  std::condition_variable waiting_;
  std::deque<std::shared_ptr<Piece>> pieces_;
  bool ending_{false};
  std::vector<std::thread> threads_;
};

} // namespace rammp
