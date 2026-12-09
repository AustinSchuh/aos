#![warn(unsafe_op_in_unsafe_fn)]

//! Runs an `EventLoopRuntime` application and tokio on the same thread.
//!
//! [`run_with()`] runs a `ShmEventLoop`.  Nothing else about it changes, but its application can also
//! use tokio's sockets, timers and tasks, once `EventLoopRuntime::on_run()` finishes.
//!
//! A current-thread tokio runtime is the outer loop, and the event loop's `Aio` is one of its event
//! sources.  A driver future waits for `Aio::WaitFd()` with [`AsyncFd`], and then calls
//! `Aio::Poll(false)`.  AOS callbacks run inside of that, between tokio's tasks.  See
//! `documentation/adr/0008-tokio-on-the-event-loop-thread.md`.
//!
//! AOS events run the application's task inside of their callbacks, the same as without tokio.
//! When a socket or something else from tokio wakes the task, it runs outside of any AOS callback.
//! It can still fetch, send and set timers there.  See [`EventLoopRuntime::spawn()`].
//!
//! Tasks from `tokio::task::spawn_local` can use AOS too.  They are part of the application, and
//! are dropped along with it.  Tasks from `tokio::spawn` can't use AOS, and aren't dropped, so keep
//! them in something like a `JoinSet`.  Work that is sent to another thread (`spawn_blocking`,
//! another runtime) comes back through tokio's own channels.
//!
//! On io_uring, the event loop's ring uses the `COOP_TASKRUN` tier instead of `DEFER_TASKRUN`.  Its
//! fd only becomes readable for finished work there.  See `Aio::WaitFd()`.
//!
//! ```no_run
//! # use aos_events_shm_event_loop::ShmEventLoop;
//! # use aos_events_event_loop_runtime::{EventLoopRuntime, RawWatcher};
//! # use futures::never::Never;
//! # use std::path::Path;
//! # use aos_configuration::read_config_from;
//! async fn count_pings(mut pings: RawWatcher) -> Never {
//!     loop {
//!         println!("Got a {}-byte ping", pings.next().await.data().unwrap().len());
//!     }
//! }
//!
//! let config = read_config_from(Path::new("path/to/aos_config.json")).unwrap();
//! // This is instead of ShmEventLoop::new(&config).run_with().
//! aos_events_tokio::run_with(ShmEventLoop::new(&config), |runtime| {
//!     // Make AOS objects here, before the event loop starts.
//!     let channel = runtime.get_raw_channel("/test", "aos.examples.Ping").unwrap();
//!     runtime.spawn(count_pings(runtime.make_raw_watcher(channel)));
//! });
//! ```

use std::{
    future::Future,
    os::fd::{AsRawFd, RawFd},
    pin::Pin,
    sync::{
        atomic::{AtomicBool, AtomicI64, Ordering},
        Arc,
    },
    time::Duration,
};

use aos_events_event_loop_c::{
    aos_aio_poll, aos_aio_prepare_to_wait, aos_aio_should_run, aos_aio_t, aos_aio_wait_fd,
    aos_monotonic_clock_now, aos_shm_event_loop_aio, aos_shm_event_loop_shutdown,
    aos_shm_event_loop_startup,
};
use aos_events_event_loop_runtime::{check_error, ApplicationTask, EventLoopRuntime, TaskFuture};
use aos_events_shm_event_loop::{Scoped, ShmEventLoop};
use tokio::{io::unix::AsyncFd, sync::Notify, task::LocalSet};

/// The `Aio` that an event loop runs on.  tokio drives it.
struct Aio(*mut aos_aio_t);

impl Aio {
    /// Calls `Aio::Poll(false)`, which runs at most one callback.  Returns whether it ran one.
    fn poll(&self) -> bool {
        // SAFETY: self.0 is a live Aio, and this is the thread driving it.
        unsafe { aos_aio_poll(self.0, false) }
    }

    fn should_run(&self) -> bool {
        // SAFETY: as above.
        unsafe { aos_aio_should_run(self.0) }
    }

    /// Calls `Aio::PrepareToWait()`.
    ///
    /// Returns `None` if `poll()` should be called again now.  Otherwise, returns the deadline to
    /// call it by, in nanoseconds on the real monotonic clock.  The deadline is `i64::MAX` if there
    /// isn't one.
    fn prepare_to_wait(&self) -> Option<i64> {
        let mut poll_now = false;
        let mut deadline_ns = i64::MAX;
        // SAFETY: As above, and the out-pointers point to local variables.
        unsafe { aos_aio_prepare_to_wait(self.0, &mut poll_now, &mut deadline_ns) };
        if poll_now {
            None
        } else {
            Some(deadline_ns)
        }
    }

    fn wait_fd(&self) -> RawFd {
        // SAFETY: as above.
        let fd = unsafe { aos_aio_wait_fd(self.0) };
        RawFd::try_from(fd).expect("Aio's wait fd isn't a POSIX fd")
    }
}

/// Wraps the fd from `Aio::WaitFd()`, so that [`AsyncFd`] can wait on it.
struct WaitFd(RawFd);

impl AsRawFd for WaitFd {
    fn as_raw_fd(&self) -> RawFd {
        self.0
    }
}

/// State shared by the driver future and tokio's park hook.
///
/// tokio calls the park hook right before it parks, which is when it puts the thread to sleep.
struct ParkState {
    /// The deadline that the driver is sleeping until, in nanoseconds on the real monotonic clock.
    armed_deadline_ns: AtomicI64,
    /// Wakes the driver.  The park hook uses this when it finds work to do, or an earlier deadline.
    rearm: Notify,
    /// Whether nothing has used the `Aio` since the last `Aio::PrepareToWait()`.  Then, the park hook
    /// doesn't have to call it again.  Only the driver and the application can use the `Aio`,
    /// because AOS objects aren't `Send`.
    prepared: AtomicBool,
}

impl ParkState {
    fn new() -> Self {
        Self {
            armed_deadline_ns: AtomicI64::new(i64::MAX),
            rearm: Notify::new(),
            prepared: AtomicBool::new(false),
        }
    }
}

/// An `Aio` pointer that tokio's park hook can hold.
///
/// The hook has to be `Send + Sync`.  On a current-thread runtime, it only ever runs on the thread
/// that calls `block_on()`, which is the event loop's thread.
struct AioForParkHook(*mut aos_aio_t);

impl AioForParkHook {
    /// Returns the `Aio`.
    ///
    /// This is a method so that a closure captures the whole wrapper, which is `Send`.  Using the
    /// field would capture only the raw pointer, which isn't.
    fn aio(&self) -> Aio {
        Aio(self.0)
    }
}

// SAFETY: This is only used on the event loop's thread.  See the type's documentation.
unsafe impl Send for AioForParkHook {}
// SAFETY: As above.
unsafe impl Sync for AioForParkHook {}

/// Runs the callbacks on `aio` until `keep_going` returns false.
///
/// `wait_fd` is from `Aio::WaitFd()`, and `park` is shared with the park hook.
async fn drive(aio: &Aio, wait_fd: RawFd, park: &ParkState, keep_going: &dyn Fn(&Aio) -> bool) {
    // This is the loop from Aio::PrepareToWait().  Each pass waits for something to do, and then
    // runs at most one callback.  Any of these ends the wait:
    //
    // - `wait_fd` becomes readable, because the kernel has something for the `Aio`.
    // - The `Aio`'s deadline passes.
    // - The park hook notifies `park.rearm`.  A tokio task can use AOS after this starts waiting,
    //   which can add work or an earlier deadline.

    // SAFETY: The Aio owns the fd, and outlives this future.  run() drops the future before the Aio
    // is destroyed.
    let wait_fd =
        unsafe { AsyncFd::register_with_interest(WaitFd(wait_fd), tokio::io::Interest::READABLE) }
            .expect("Failed to register the Aio's wait fd with tokio");
    loop {
        if !keep_going(aio) {
            return;
        }
        let Some(deadline_ns) = aio.prepare_to_wait() else {
            // There is something to run right away, but let tokio's tasks run first.
            tokio::task::yield_now().await;
            aio.poll();
            continue;
        };
        // Nothing is ready, so wait.  Publish the deadline, so the park hook can tell if a new one
        // is earlier.
        park.armed_deadline_ns.store(deadline_ns, Ordering::Relaxed);
        park.prepared.store(true, Ordering::Relaxed);
        let sleep = sleep_until_ns(deadline_ns);
        tokio::select! {
            guard = wait_fd.readable() => {
                // The fd is level-triggered, and Poll() does whatever is needed to clear it.  So,
                // only tell tokio to check the fd again next time.
                guard.expect("Waiting on the Aio's wait fd failed").clear_ready();
            }
            _ = sleep => {}
            _ = park.rearm.notified() => {}
        }
        aio.poll();
    }
}

/// Runs an application's task on tokio.  The task can use the `Aio` whenever tokio polls it, so the
/// park hook has to call `Aio::PrepareToWait()` again after that.
///
/// AOS callbacks also poll the application, but the driver runs those, and calls
/// `Aio::PrepareToWait()` after them.
async fn run_application(mut task: ApplicationTask, park: Arc<ParkState>) {
    std::future::poll_fn(|cx| {
        park.prepared.store(false, Ordering::Relaxed);
        Pin::new(&mut task).poll(cx)
    })
    .await
}

/// Gives an application its own [`LocalSet`], for `spawn_local()`.
///
/// It is part of the application's task.  So AOS callbacks also run the tasks in it, which lets
/// them wait for AOS.  They are dropped along with the application, before its event loop.
fn with_local_set(task: TaskFuture) -> TaskFuture {
    Box::pin(async move { LocalSet::new().run_until(task).await })
}

/// Runs `event_loop` until an exit handle or ^C stops it.  Use this instead of
/// [`ShmEventLoop::run_with()`], and its application can also use tokio.
///
/// `fun` sets up the application before the event loop starts.  The application can only use tokio
/// once [`EventLoopRuntime::on_run()`] finishes.
///
/// # Panics
///
/// Panics if the event loop reports an error when it shuts down.
pub fn run_with<'env, F>(event_loop: ShmEventLoop, fun: F)
where
    F: for<'event_loop> FnOnce(Scoped<'event_loop, 'env, EventLoopRuntime<'event_loop>>),
{
    event_loop.run_with_outer_loop(fun, |event_loop, application| {
        // SAFETY: The event loop is live, and owns its Aio.
        let aio = Aio(unsafe { aos_shm_event_loop_aio(event_loop) });
        // Do this before startup can submit any requests.  On io_uring, it rebuilds the ring so that
        // an outer loop can wait on it, and raw requests would be lost.
        let wait_fd = aio.wait_fd();
        let (runtime, park) = build_runtime(&aio);
        // This is dropped before the runtime, because its tasks may hold tokio objects.
        let local = LocalSet::new();
        let task = application.hand_over(with_local_set);
        let task = task.expect("Nothing else runs this event loop");
        local.spawn_local(run_application(task, park.clone()));
        local.block_on(&runtime, async {
            // This runs the application's OnRun callback, which may use tokio, so do it in here.
            // SAFETY: The event loop is live, and its Aio hasn't been polled yet.
            unsafe { aos_shm_event_loop_startup(event_loop) };
            drive(&aio, wait_fd, &park, &|aio| aio.should_run()).await
        });
        // SAFETY: The event loop is started, and its Aio won't be polled again.
        unsafe { check_error(aos_shm_event_loop_shutdown(event_loop)) };
    });
}

/// Builds the current-thread runtime that drives `aio`, with a park hook that calls
/// `PrepareToWait()`.
fn build_runtime(aio: &Aio) -> (tokio::runtime::Runtime, Arc<ParkState>) {
    let park = Arc::new(ParkState::new());
    let park_hook_state = park.clone();
    let park_hook_aio = AioForParkHook(aio.0);
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        // tokio calls this right before it parks.  The driver has already called prepare_to_wait().
        // If the application has run since then, it may have used AOS, so call it again.
        //
        // prepare_to_wait() runs the before-wait functions.  If it finds work to do, or a deadline
        // earlier than the driver's, wake the driver.  tokio checks for ready tasks again after
        // this hook, so then it runs the driver instead of parking.
        .on_thread_park(move || {
            if park_hook_state.prepared.swap(true, Ordering::Relaxed) {
                return;
            }
            #[cfg(test)]
            tests::HOOK_PREPARES.with(|count| count.set(count.get() + 1));
            let aio = park_hook_aio.aio();
            let wake_driver = match aio.prepare_to_wait() {
                None => true,
                Some(deadline_ns) => {
                    deadline_ns < park_hook_state.armed_deadline_ns.load(Ordering::Relaxed)
                }
            };
            if wake_driver {
                park_hook_state.rearm.notify_one();
            }
        })
        .build()
        .expect("Failed to build the tokio runtime");
    (runtime, park)
}

/// Sleeps until `deadline_ns` on the real monotonic clock, or forever if it is `i64::MAX`.
async fn sleep_until_ns(deadline_ns: i64) {
    if deadline_ns == i64::MAX {
        std::future::pending::<()>().await;
    }
    // SAFETY: This takes no arguments, and only reads a clock.
    let now_ns = unsafe { aos_monotonic_clock_now() };
    let remaining = u64::try_from(deadline_ns.saturating_sub(now_ns)).unwrap_or(0);
    tokio::time::sleep(Duration::from_nanos(remaining)).await;
}

#[cfg(test)]
mod tests {
    use super::*;
    use aos_configuration_fbs::aos::Configuration as RustConfiguration;
    use aos_flatbuffers::Flatbuffer;
    use std::{borrow::Borrow, cell::RefCell, future::Future, path::Path, rc::Rc};

    use aos_configuration::read_config_from;
    use aos_events_event_loop_runtime::{ExitHandle, Sender, ThreadSafeExitHandle, Watcher};
    use aos_events_event_loop_runtime_test_lib::empty_shared_memory;
    use aos_testing_path::artifact_path;
    use futures::never::Never;
    use pong_rust_fbs::aos::examples as pong;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    thread_local! {
        /// How many times the park hook has called `Aio::PrepareToWait()` for a `ShmEventLoop`.
        pub static HOOK_PREPARES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

    fn config() -> impl Flatbuffer<RustConfiguration<'static>> {
        aos_test_init::test_init();
        read_config_from(&artifact_path(Path::new(
            "aos/testing/ping_pong/pingpong_config.json",
        )))
        .unwrap()
    }

    /// Runs `application` until something is sent to `stop`.
    async fn until(
        application: impl Future<Output = Never>,
        stop: tokio::sync::oneshot::Receiver<()>,
        exit: ThreadSafeExitHandle,
    ) -> Never {
        tokio::select! {
            _ = application => unreachable!(),
            _ = stop => exit.exit().await,
        }
    }

    /// An application that waits for tokio and AOS.  It takes a TCP connection, and sends what it
    /// reads as a pong.
    async fn from_socket(
        runtime: EventLoopRuntime<'_>,
        address: tokio::sync::oneshot::Sender<std::net::SocketAddr>,
    ) -> Never {
        let mut sender: Sender<pong::Pong> = runtime.make_sender("/test").unwrap();
        runtime.on_run().borrow().await;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        address.send(listener.local_addr().unwrap()).unwrap();
        let (mut socket, _) = listener.accept().await.unwrap();
        let value = socket.read_i32().await.unwrap();
        let mut builder = sender.make_builder();
        let mut message = pong::PongBuilder::new(builder.fbb());
        message.add_value(value);
        let message = message.finish();
        builder.send(message).unwrap();
        std::future::pending().await
    }

    /// The other side.
    async fn to_socket(
        runtime: EventLoopRuntime<'_>,
        address: tokio::sync::oneshot::Receiver<std::net::SocketAddr>,
        got: Rc<RefCell<Option<i32>>>,
        exit: ExitHandle,
    ) -> Never {
        let mut pongs: Watcher<pong::Pong> = runtime.make_watcher("/test").unwrap();
        runtime.on_run().borrow().await;
        let watch = async { pongs.next().await.message().unwrap().value() };
        // The socket is in a separate tokio task, to check that AOS callbacks can start them.
        let write = tokio::task::spawn_local(async move {
            let address = address.await.unwrap();
            let mut socket = tokio::net::TcpStream::connect(address).await.unwrap();
            socket.write_i32(971).await.unwrap();
        });
        let (value, write) = futures::join!(watch, write);
        write.unwrap();
        *got.borrow_mut() = Some(value);
        exit.exit().await
    }

    /// Runs `application` on a `ShmEventLoop` with tokio, until it returns.
    fn run_one(application: impl AsyncFnOnce(EventLoopRuntime) + 'static) {
        let _lock = empty_shared_memory();
        let config = config();
        let mut event_loop = ShmEventLoop::new(&config);
        let exit = event_loop.make_exit_handle();
        run_with(event_loop, |runtime| {
            let runtime = *runtime;
            runtime.spawn(async move {
                application(runtime).await;
                exit.exit().await
            });
        });
    }

    /// The park hook doesn't have to call PrepareToWait() if only AOS callbacks ran.
    #[test]
    fn prepares_to_wait_once() {
        const TICKS: usize = 100;
        run_one(async |runtime| {
            let mut timer = runtime.add_timer();
            runtime.on_run().borrow().await;
            timer.setup(runtime.monotonic_now(), Some(Duration::from_millis(1)));
            timer.tick().await;
            let before = HOOK_PREPARES.get();
            for _ in 0..TICKS {
                timer.tick().await;
            }
            // tokio polls the application once when it starts, which can be after the first tick.
            let count = HOOK_PREPARES.get() - before;
            assert!(count <= 1, "The hook called it {count} times");
        });
    }

    /// The application can set an earlier timer than the one that the driver is waiting for.
    #[test]
    fn earlier_timer_after_a_socket() {
        let (mut socket, other) = std::os::unix::net::UnixStream::pair().unwrap();
        let writer = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(50));
            std::io::Write::write_all(&mut socket, &[1]).unwrap();
        });
        run_one(async |runtime| {
            let mut late = runtime.add_timer();
            let mut early = runtime.add_timer();
            runtime.on_run().borrow().await;
            late.setup(runtime.monotonic_now() + Duration::from_secs(5), None);
            other.set_nonblocking(true).unwrap();
            let mut other = tokio::net::UnixStream::from_std(other).unwrap();
            other.read_u8().await.unwrap();
            let start = std::time::Instant::now();
            early.setup(runtime.monotonic_now() + Duration::from_millis(10), None);
            tokio::select! {
                _ = early.tick() => {}
                _ = late.tick() => panic!("The driver didn't wait for the earlier timer"),
            }
            // The timing report wakes the driver every second, so this has to be shorter than that.
            let elapsed = start.elapsed();
            assert!(elapsed < Duration::from_millis(500), "It took {elapsed:?}");
        });
        writer.join().unwrap();
    }

    #[test]
    fn sockets_in_processes() {
        let _lock = empty_shared_memory();
        let config = config();
        let (address_tx, address_rx) = tokio::sync::oneshot::channel();
        let (stop_from, stop) = tokio::sync::oneshot::channel();
        std::thread::scope(|scope| {
            let config = &config;
            scope.spawn(move || {
                let mut event_loop = ShmEventLoop::new(config);
                let exit = event_loop.make_exit_handle();
                run_with(event_loop, |runtime| {
                    let runtime = *runtime;
                    runtime.spawn(until(from_socket(runtime, address_tx), stop, exit));
                });
            });
            let mut event_loop = ShmEventLoop::new(config);
            let exit = event_loop.make_exit_handle();
            let got = Rc::new(RefCell::new(None));
            let result = got.clone();
            run_with(event_loop, |runtime| {
                let runtime = *runtime;
                runtime.spawn(to_socket(runtime, address_rx, got, exit.into()));
            });
            stop_from.send(()).unwrap();
            assert_eq!(result.take(), Some(971));
        });
    }
}

/// Runs the tests that every backend has to pass.
#[cfg(test)]
mod event_loop_runtime_tests {
    use super::*;
    use aos_events_event_loop_runtime_test_lib::{
        event_loop_runtime_tests, run_on_threads, Backend, Config, Setup,
    };

    mod shm {
        use super::*;

        struct TokioShm;

        impl Backend for TokioShm {
            fn run(config: &Config, setups: Vec<Setup>) {
                run_on_threads(config, setups, |config, setup| {
                    let mut event_loop = ShmEventLoop::new(config);
                    let exit = event_loop.make_exit_handle();
                    run_with(event_loop, |runtime| setup(*runtime, exit));
                });
            }
        }

        event_loop_runtime_tests!(TokioShm);
    }
}
