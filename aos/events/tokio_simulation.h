#ifndef AOS_EVENTS_TOKIO_SIMULATION_H_
#define AOS_EVENTS_TOKIO_SIMULATION_H_

#include "absl/log/absl_check.h"

#include "aos/events/event_loop_c.h"
#include "aos/events/simulated_event_loop.h"

// Runs a simulation with tokio as the outer loop.  This is for a replay or a
// test that is put together in C++, and includes Rust applications which use
// tokio.
//
// To use it:
//
// 1. Build the simulation as usual, with a SimulatedEventLoopFactory, the C++
//    applications, and a LogReader if there is a log to replay.
// 2. Make a TokioSimulation with the factory.
// 3. Make an event loop for each Rust application.  Pass it and
//    TokioSimulation::get() to the function which the application provides for
//    adding itself.
// 4. Call TokioSimulation::Run() instead of the factory's Run().
//
// tokio drives the scheduler's Aio, and runs the Rust applications' tasks
// between simulated events.  See
// documentation/adr/0008-tokio-on-the-event-loop-thread.md.
//
// This is implemented in Rust, in aos/events/tokio_event_loop.rs.

extern "C" {

typedef struct aos_tokio_simulation_t aos_tokio_simulation_t;

// Creates a simulation which runs `factory`.  `factory` must outlive it.
aos_tokio_simulation_t *aos_tokio_simulation_create(
    aos_simulated_event_loop_factory_t *factory);
// Runs the simulation until it stops, and destroys it.
void aos_tokio_simulation_run(aos_tokio_simulation_t *simulation);
// Destroys a simulation that hasn't run.
void aos_tokio_simulation_destroy(aos_tokio_simulation_t *simulation);
}

namespace aos {

class TokioSimulation {
 public:
  // `factory` must outlive this.  Don't run it any other way while this exists.
  explicit TokioSimulation(SimulatedEventLoopFactory *factory)
      : simulation_(aos_tokio_simulation_create(
            reinterpret_cast<aos_simulated_event_loop_factory_t *>(factory))) {}
  TokioSimulation(const TokioSimulation &) = delete;
  TokioSimulation &operator=(const TokioSimulation &) = delete;
  ~TokioSimulation() {
    if (simulation_ != nullptr) {
      aos_tokio_simulation_destroy(simulation_);
    }
  }

  // Returns the simulation to pass to a Rust application's function for adding
  // itself.  Dies if the simulation has already run.
  aos_tokio_simulation_t *get() {
    ABSL_CHECK(simulation_ != nullptr) << ": The simulation has already run";
    return simulation_;
  }

  // Converts an event loop to the type that Rust applications take.
  static aos_event_loop_t *ForRust(EventLoop *event_loop) {
    return reinterpret_cast<aos_event_loop_t *>(event_loop);
  }

  // Runs the simulation until it stops.  Call this instead of the factory's
  // Run(), and only once.
  void Run() {
    ABSL_CHECK(simulation_ != nullptr) << ": The simulation has already run";
    aos_tokio_simulation_run(simulation_);
    simulation_ = nullptr;
  }

 private:
  aos_tokio_simulation_t *simulation_;
};

}  // namespace aos

#endif  // AOS_EVENTS_TOKIO_SIMULATION_H_
