#ifndef FRC_ORIN_LOCKLESS_POOL_H_
#define FRC_ORIN_LOCKLESS_POOL_H_

#include <atomic>
#include <cstddef>
#include <thread>
#include <vector>

#include "absl/functional/function_ref.h"

#include "aos/ipc_lib/event.h"

namespace frc::apriltag {

// Runs a loop body over [0, n) on the calling thread and a fixed set of helper
// threads, for work items which cost about the same.  The caller runs items too
// instead of sleeping, and waits only for the items the helpers are still
// running when it runs out.
//
// Threads claim items one at a time from an atomic count, and only sleep on
// aos::Events.  An aos::Condition would be simpler, but waking a helper with
// one hands it the mutex before it gets to run, so a realtime caller ends up
// waiting for helpers which other threads are keeping off the CPU, even with no
// items left for them.
class LocklessPool {
 public:
  // threads counts the caller, so threads - 1 helpers start here.  They
  // inherit the creating thread's scheduling policy and CPU affinity.
  explicit LocklessPool(int threads);
  LocklessPool(const LocklessPool &) = delete;
  LocklessPool &operator=(const LocklessPool &) = delete;
  ~LocklessPool();

  int threads() const { return helpers_.size() + 1; }

  // Calls body(thread, i) once for each i in [0, n), in no particular order,
  // and returns once every call has returned.  thread is in [0, threads()),
  // with 0 for the caller, and no two calls with the same thread overlap.
  // Only one thread may call Run() at a time.
  void Run(size_t n, absl::FunctionRef<void(int thread, size_t i)> body);

 private:
  void HelperLoop(int thread);

  // Claims and runs items until none are left.  Returns whether this finished
  // the last item of a Run().
  bool Work(int thread);

  // How many items of the current Run() are unclaimed.  They are claimed from
  // the top down.  Claiming one keeps Run() from returning until it is
  // finished, so only a thread with a claimed item can read body_.
  std::atomic<size_t> unclaimed_{0};
  // How many items of the current Run() aren't finished.
  std::atomic<size_t> unfinished_{0};
  const absl::FunctionRef<void(int, size_t)> *body_ = nullptr;

  // Set by the helper which finishes the last item of a Run().
  aos::Event finished_;
  // Set to wake each helper, when there are items for it or stop_ is set.
  std::vector<aos::Event> wake_helper_;
  std::atomic<bool> stop_{false};

  std::vector<std::thread> helpers_;
};

}  // namespace frc::apriltag

#endif  // FRC_ORIN_LOCKLESS_POOL_H_
