#include "frc/vision/require_realtime.h"

#include <sched.h>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/log/check.h"

#include "aos/realtime.h"

ABSL_DECLARE_FLAG(bool, skip_realtime_scheduler);

namespace frc::vision {

void RequireRealtime(aos::EventLoop *event_loop) {
  event_loop->OnRun([event_loop]() {
    if (absl::GetFlag(FLAGS_skip_realtime_scheduler)) {
      return;
    }
    const int policy = aos::GetCurrentThreadSchedulingPolicy();
    ABSL_CHECK(policy == SCHED_FIFO || policy == SCHED_RR)
        << ": " << event_loop->name()
        << " must run realtime: give its application a scheduling_policy of "
           "SCHEDULER_FIFO and a priority in the config.";
  });
}

}  // namespace frc::vision
