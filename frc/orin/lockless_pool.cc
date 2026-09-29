#include "frc/orin/lockless_pool.h"

#include <algorithm>

#include "absl/log/absl_check.h"

namespace frc::apriltag {

LocklessPool::LocklessPool(int threads)
    : wake_helper_(std::max(threads - 1, 0)) {
  ABSL_CHECK_GE(threads, 1);
  helpers_.reserve(threads - 1);
  for (int thread = 1; thread < threads; ++thread) {
    helpers_.emplace_back([this, thread]() { HelperLoop(thread); });
  }
}

LocklessPool::~LocklessPool() {
  stop_ = true;
  for (aos::Event &wake : wake_helper_) {
    wake.Set();
  }
  for (std::thread &helper : helpers_) {
    helper.join();
  }
}

void LocklessPool::Run(size_t n,
                       absl::FunctionRef<void(int thread, size_t i)> body) {
  if (n == 0) {
    return;
  }
  if (helpers_.empty() || n == 1) {
    for (size_t i = 0; i < n; ++i) {
      body(0, i);
    }
    return;
  }

  finished_.Clear();
  body_ = &body;
  unfinished_ = n;
  // This lets helpers claim items, so it goes last.
  unclaimed_ = n;
  // The caller takes an item too, so waking more helpers than there are other
  // items would only have them find nothing left.
  const size_t num_woken = std::min(helpers_.size(), n - 1);
  for (size_t i = 0; i < num_woken; ++i) {
    wake_helper_[i].Set();
  }

  if (!Work(0)) {
    // Everything is claimed, so what's left is at most one item per helper.
    finished_.Wait();
  }
  body_ = nullptr;
}

bool LocklessPool::Work(int thread) {
  size_t unclaimed = unclaimed_;
  while (unclaimed != 0) {
    if (!unclaimed_.compare_exchange_weak(unclaimed, unclaimed - 1)) {
      // This updated unclaimed.
      continue;
    }
    (*body_)(thread, unclaimed - 1);
    if (unfinished_.fetch_sub(1) == 1) {
      return true;
    }
    unclaimed = unclaimed_;
  }
  return false;
}

void LocklessPool::HelperLoop(int thread) {
  aos::Event &wake = wake_helper_[thread - 1];
  while (true) {
    wake.Wait();
    // Clearing this before looking for items means that a Run() which starts
    // after the look sets it again.
    wake.Clear();
    if (stop_) {
      return;
    }
    if (Work(thread)) {
      finished_.Set();
    }
  }
}

}  // namespace frc::apriltag
