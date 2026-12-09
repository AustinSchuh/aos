#include "aos/events/tokio_simulation.h"

#include "aos/events/event_loop_c.h"

// Implemented in aos/events/tokio_event_loop.rs.
extern "C" {
void aos_tokio_run(aos_simulated_event_loop_factory_t *factory);
void aos_rust_application_destroy(aos_rust_application_t *application);
}

namespace aos {

void RustApplicationDeleter::operator()(
    aos_rust_application_t *application) const {
  aos_rust_application_destroy(application);
}

aos_event_loop_t *ForRust(EventLoop *event_loop) {
  return reinterpret_cast<aos_event_loop_t *>(event_loop);
}

void RunOnTokio(SimulatedEventLoopFactory *factory) {
  aos_tokio_run(
      reinterpret_cast<aos_simulated_event_loop_factory_t *>(factory));
}

}  // namespace aos
