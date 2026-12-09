//! Rust applications for tokio_simulation_test.

use aos_events_event_loop_c::aos_event_loop_t;
use aos_events_event_loop_runtime::{EventLoopRuntime, Watcher};
use aos_events_tokio::c_api::RustApplication;
use ping_rust_fbs::aos::examples as ping;
use tokio::net::{TcpListener, TcpStream};

/// The value of the last ping that the task got, and the simulated time it arrived.  Both start at
/// -1, which the caller sets.
#[repr(C)]
pub struct PingSeen {
    pub value: i32,
    pub monotonic_now_ns: i64,
}

/// Makes an application that watches `/test` for pings on `event_loop`, and writes each one to
/// `seen`.
///
/// # Safety
///
/// `event_loop` must be live until the application is destroyed, and can't run after that.  `seen`
/// must outlive the application.
#[no_mangle]
pub unsafe extern "C" fn tokio_simulation_test_watch_pings(
    event_loop: *mut aos_event_loop_t,
    seen: *mut PingSeen,
) -> *mut RustApplication {
    let watch = |runtime: EventLoopRuntime| {
        let mut pings: Watcher<ping::Ping> = runtime.make_watcher("/test").unwrap();
        runtime.spawn(async move {
            loop {
                let value = pings.next().await.message().unwrap().value();
                // SAFETY: `seen` outlives the application.
                unsafe {
                    *seen = PingSeen {
                        value,
                        monotonic_now_ns: runtime.monotonic_now().into(),
                    }
                };
            }
        });
    };
    // SAFETY: As the caller promises.
    unsafe { RustApplication::new(event_loop, watch) }
}

/// What happened to the applications from [`tokio_simulation_test_use_sockets`].
#[repr(C)]
pub struct SocketCounts {
    /// How many applications connected to themselves.
    pub connected: i32,
    /// How many pings their other tasks got.
    pub pings: i32,
    /// How many of those tasks were dropped.
    pub dropped: i32,
}

/// Counts when it is dropped.
struct CountDrop(*mut SocketCounts);

impl Drop for CountDrop {
    fn drop(&mut self) {
        // SAFETY: The counts outlive the application, and only this thread uses them.
        unsafe { (*self.0).dropped += 1 };
    }
}

/// Makes an application that uses a TCP socket, and watches `/test` for pings in a separate task.
///
/// # Safety
///
/// The same as for [`tokio_simulation_test_watch_pings`], with `counts` for `seen`.
#[no_mangle]
pub unsafe extern "C" fn tokio_simulation_test_use_sockets(
    event_loop: *mut aos_event_loop_t,
    counts: *mut SocketCounts,
) -> *mut RustApplication {
    let setup = |runtime: EventLoopRuntime| {
        let mut pings: Watcher<ping::Ping> = runtime.make_watcher("/test").unwrap();
        runtime.spawn(async move {
            (&runtime.on_run()).await;
            tokio::task::spawn_local(async move {
                let _count = CountDrop(counts);
                loop {
                    pings.next().await;
                    // SAFETY: As in CountDrop.
                    unsafe { (*counts).pings += 1 };
                }
            });
            let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
            let address = listener.local_addr().unwrap();
            let (server, client) = tokio::join!(listener.accept(), TcpStream::connect(address));
            let _sockets = (server.unwrap(), client.unwrap());
            // SAFETY: As in CountDrop.
            unsafe { (*counts).connected += 1 };
            std::future::pending().await
        });
    };
    // SAFETY: As the caller promises.
    unsafe { RustApplication::new(event_loop, setup) }
}
