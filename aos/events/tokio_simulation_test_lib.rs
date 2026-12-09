//! A Rust application for tokio_simulation_test.  It records when a ping arrives.

use aos_events_event_loop_c::aos_event_loop_t;
use aos_events_event_loop_runtime::{EventLoopRuntime, Watcher};
use aos_events_tokio::Simulation;
use ping_rust_fbs::aos::examples as ping;

/// The value of the last ping that the task got, and the simulated time it arrived.  Both start at
/// -1, which the caller sets.
#[repr(C)]
pub struct PingSeen {
    pub value: i32,
    pub monotonic_now_ns: i64,
}

/// Adds an application to `simulation` that watches `/test` for pings on `event_loop`, and writes each one
/// to `seen`.
///
/// # Safety
///
/// `simulation` must be a live `aos_tokio_simulation_t` that hasn't run.  `event_loop` must be one
/// of its event loops.  `seen` must outlive the run.
#[no_mangle]
pub unsafe extern "C" fn tokio_simulation_test_watch_pings(
    simulation: *mut Simulation,
    event_loop: *mut aos_event_loop_t,
    seen: *mut PingSeen,
) {
    // SAFETY: As the caller promises.
    let simulation = unsafe { &mut *simulation };
    // SAFETY: As the caller promises.
    unsafe {
        simulation.add_application(event_loop, |runtime: EventLoopRuntime| {
            let mut pings: Watcher<ping::Ping> = runtime.make_watcher("/test").unwrap();
            runtime.spawn(async move {
                loop {
                    let value = pings.next().await.message().unwrap().value();
                    // `seen` outlives the run.
                    *seen = PingSeen {
                        value,
                        monotonic_now_ns: runtime.monotonic_now().into(),
                    };
                }
            });
        })
    };
}
