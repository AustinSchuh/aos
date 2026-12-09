#ifndef AOS_EVENTS_TOKIO_SIMULATION_H_
#define AOS_EVENTS_TOKIO_SIMULATION_H_

#include <memory>

#include "aos/events/simulated_event_loop.h"

// Runs a simulation with tokio as the outer loop.  This is for a replay or a
// test that is put together in C++, and includes Rust applications which use
// tokio.
//
// To use it:
//
// 1. Build the simulation as usual, with a SimulatedEventLoopFactory, the C++
//    applications, and a LogReader if there is a log to replay.
// 2. Make an event loop for each Rust application.  Pass it to the function
//    which the application provides, and keep the RustApplication it returns.
//    This can be in an OnStartup() handler.  Then destroy both in OnShutdown().
// 3. Call RunOnTokio() instead of the factory's Run().
//
// tokio drives the scheduler's Aio.  The Rust applications run inside of their
// AOS callbacks, and also when something from tokio wakes them.  See
// documentation/adr/0008-tokio-on-the-event-loop-thread.md.
//
// This is implemented in Rust, in aos/events/tokio_event_loop.rs.

// An aos::EventLoop, for Rust.  This is from aos/events/event_loop_c.h.
struct aos_event_loop_t;
// A Rust application on an event loop that C++ owns.  This is RustApplication
// in aos/events/tokio_event_loop.rs, and C++ can't see what is in it.
struct aos_rust_application_t;

namespace aos {

struct RustApplicationDeleter {
  void operator()(aos_rust_application_t *application) const;
};

// Owns a Rust application.  Destroy it before its event loop, and don't run the
// event loop after that.
using RustApplication =
    std::unique_ptr<aos_rust_application_t, RustApplicationDeleter>;

// Converts an event loop to the type that Rust applications take.
aos_event_loop_t *ForRust(EventLoop *event_loop);

// Runs the simulation until it stops.  Call this instead of factory->Run().
void RunOnTokio(SimulatedEventLoopFactory *factory);

}  // namespace aos

#endif  // AOS_EVENTS_TOKIO_SIMULATION_H_
