#ifndef FRC_VISION_REQUIRE_REALTIME_H_
#define FRC_VISION_REQUIRE_REALTIME_H_

#include "aos/events/event_loop.h"

namespace frc::vision {

// Checks, once `event_loop` runs, that the config made it realtime: its
// application has a realtime scheduling_policy and a priority.  The priority
// lives in the config, not the code, so one place says what runs at what; this
// catches a config that forgot it.  Skipped with --skip_realtime_scheduler.
void RequireRealtime(aos::EventLoop *event_loop);

}  // namespace frc::vision

#endif  // FRC_VISION_REQUIRE_REALTIME_H_
