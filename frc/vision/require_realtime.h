#ifndef FRC_VISION_REQUIRE_REALTIME_H_
#define FRC_VISION_REQUIRE_REALTIME_H_

#include "aos/events/event_loop.h"

namespace frc::vision {

// Checks that `event_loop` is running with a realtime priority, and crashes if
// it isn't.  The check runs when the event loop starts.
//
// The scheduling_policy and priority of each application are set in the config,
// so that they are all in one place.  This catches a config which is missing
// them.  --skip_realtime_scheduler skips the check.
void RequireRealtime(aos::EventLoop *event_loop);

}  // namespace frc::vision

#endif  // FRC_VISION_REQUIRE_REALTIME_H_
