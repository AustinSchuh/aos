#![warn(unsafe_op_in_unsafe_fn)]

//! Runs an `EventLoopRuntime` application and tokio on the same thread.
//!
//! [`ShmEventLoop`] takes the same applications as the one in `aos_events_shm_event_loop`.  The
//! application can also use tokio's sockets, timers and tasks.
//!
//! A current-thread tokio runtime is the outer loop, and the event loop's `Aio` is one of its event
//! sources.  A driver future waits for `Aio::WaitFd()` with [`AsyncFd`], and then calls
//! `Aio::Poll(false)`.  AOS callbacks run inside tokio, between tokio tasks, and wake the tasks
//! that are waiting for AOS.  See `documentation/adr/0008-tokio-on-the-event-loop-thread.md`.
//!
//! The application's own task can hold AOS objects, and so can tasks it starts with
//! `tokio::task::spawn_local`.  Those can't borrow the `EventLoopRuntime`, though, so anything that
//! needs its clock belongs in the application's own task.  Work that is sent to another thread
//! (`spawn_blocking`, another runtime) comes back through tokio's own channels.
//!
//! On io_uring, the event loop's ring uses the `COOP_TASKRUN` tier instead of `DEFER_TASKRUN`.  Its
//! fd only becomes readable for finished work there.  See `Aio::WaitFd()`.
//!
//! ```no_run
//! # use aos_events_tokio::ShmEventLoop;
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
//! ShmEventLoop::new(&config).run_with(|runtime| {
//!     // Make AOS objects here, before the event loop starts.
//!     let channel = runtime.get_raw_channel("/test", "aos.examples.Ping").unwrap();
//!     runtime.spawn(count_pings(runtime.make_raw_watcher(channel)));
//! });
//! ```

use std::{
    future::Future,
    marker::PhantomData,
    os::fd::{AsRawFd, RawFd},
    pin::Pin,
    rc::Rc,
    sync::{
        atomic::{AtomicI64, Ordering},
        Arc,
    },
    task::{Context, Poll},
    time::Duration,
};

use aos_configuration::Configuration;
use aos_configuration_fbs::aos::Configuration as RustConfiguration;
use aos_events_event_loop_c::{
    aos_aio_create, aos_aio_destroy, aos_aio_poll, aos_aio_prepare_to_wait, aos_aio_should_run,
    aos_aio_t, aos_aio_wait_fd, aos_error_code, aos_error_destroy, aos_error_t,
    aos_event_loop_destroy, aos_event_loop_t, aos_monotonic_clock_now,
    aos_shm_event_loop_create_on_aio, aos_shm_event_loop_make_exit_handle,
    aos_shm_event_loop_shutdown, aos_shm_event_loop_startup,
};
use aos_events_event_loop_runtime::{EventLoopRuntime, ExecutorState, ExitHandle};
use aos_events_shm_event_loop::Scoped;
use aos_flatbuffers::{transmute_table_to, Flatbuffer};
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

/// The most AOS callbacks to run before giving tokio's tasks a turn.  Each `Poll()` runs one.
///
/// Without a limit, AOS could keep the thread forever.  For example, a simulation at an infinite
/// replay rate rearms its timer for "now" after every event.
const POLLS_PER_TURN: usize = 64;

/// Runs the callbacks on `aio` until `keep_going` returns false.
///
/// `wait_fd` is from `Aio::WaitFd()`, and `park` is shared with the park hook.
async fn drive(aio: &Aio, wait_fd: RawFd, park: &ParkState, keep_going: &dyn Fn(&Aio) -> bool) {
    // Each pass through the loop runs the callbacks that are ready, and then waits for more.  Any
    // of these ends the wait:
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
        // Run the callbacks that are ready, up to the limit.
        let mut polls = 0;
        while polls < POLLS_PER_TURN && aio.poll() {
            if !keep_going(aio) {
                return;
            }
            polls += 1;
        }
        if !keep_going(aio) {
            return;
        }
        // Call this every time, even without waiting, because it runs the before-wait functions.
        let deadline_ns = match aio.prepare_to_wait() {
            Some(deadline_ns) if polls < POLLS_PER_TURN => deadline_ns,
            _ => {
                // There may be more callbacks to run right away, but let tokio's tasks run first.
                tokio::task::yield_now().await;
                continue;
            }
        };
        // Nothing is ready, so wait.  Publish the deadline, so the park hook can tell if a new one
        // is earlier.
        park.armed_deadline_ns.store(deadline_ns, Ordering::Relaxed);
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
    }
}

/// Polls an application's task as part of a tokio task.
#[derive(Clone)]
struct Application(Rc<ExecutorState>);

impl Application {
    fn new() -> Self {
        Self(Rc::new(ExecutorState::with_executor(|| {})))
    }
}

impl Future for Application {
    type Output = ();
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        self.0.poll_with(cx);
        Poll::Pending
    }
}

/// The same as `aos_events_shm_event_loop::ShmEventLoop`, but the application can also use tokio.
pub struct ShmEventLoop<'config> {
    application: Application,
    aio: Aio,
    event_loop: *mut aos_event_loop_t,
    _config: PhantomData<&'config Configuration>,
}

impl Drop for ShmEventLoop<'_> {
    fn drop(&mut self) {
        self.application.0.finish();
        // SAFETY: Both are live, and this owns them.  The event loop is registered with the Aio, so
        // it has to be destroyed first.
        unsafe {
            aos_event_loop_destroy(self.event_loop);
            aos_aio_destroy(self.aio.0);
        }
    }
}

impl<'config> ShmEventLoop<'config> {
    /// Makes the event loop, and an `Aio` for it to run on.
    pub fn new(config: &'config impl Flatbuffer<RustConfiguration<'static>>) -> Self {
        // SAFETY: The configuration outlives the event loop ('config), and the Aio outlives the
        // event loop (see Drop).
        unsafe {
            let aio = aos_aio_create();
            let event_loop = aos_shm_event_loop_create_on_aio(
                transmute_table_to::<Configuration>(&config.message()._tab),
                aio,
            );
            Self {
                application: Application::new(),
                aio: Aio(aio),
                event_loop,
                _config: PhantomData,
            }
        }
    }

    /// Makes a handle that stops the event loop.
    pub fn make_exit_handle(&mut self) -> ExitHandle {
        // SAFETY: The event loop is live.
        unsafe { ExitHandle::new(aos_shm_event_loop_make_exit_handle(self.event_loop)) }
    }

    /// Runs the application until an [`ExitHandle`] or ^C stops the event loop.
    ///
    /// `fun` sets up the application before the event loop starts, the same as for the other
    /// `ShmEventLoop::run_with()`.
    ///
    /// # Panics
    ///
    /// Panics if the event loop reports an error when it shuts down.
    pub fn run_with<'env, F>(self, fun: F)
    where
        F: for<'event_loop> FnOnce(Scoped<'event_loop, 'env, EventLoopRuntime<'event_loop>>),
    {
        // Do this first, before `fun` or startup can submit any requests.  On io_uring, it rebuilds
        // the ring so that an outer loop can wait on it, and raw requests would be lost.
        let wait_fd = self.aio.wait_fd();
        let (runtime, park) = build_runtime(&self.aio);
        let local = LocalSet::new();
        {
            let _runtime = runtime.enter();
            let _local = local.enter();
            // SAFETY: The application is destroyed before the event loop, below or in Drop.
            fun(Scoped::new(unsafe {
                EventLoopRuntime::new(self.event_loop, &self.application.0)
            }));
        }

        // SAFETY: The event loop is live, and the Aio it borrows hasn't been polled yet.
        unsafe { aos_shm_event_loop_startup(self.event_loop) };
        local.block_on(&runtime, async {
            tokio::select! {
                _ = self.application.clone() => {}
                _ = drive(&self.aio, wait_fd, &park, &|aio| aio.should_run()) => {}
            }
        });
        // SAFETY: The event loop is live and started, and its Aio won't be polled again.
        let error = unsafe { aos_shm_event_loop_shutdown(self.event_loop) };
        check_shutdown_error(error, "The event loop shut down");

        // The tasks may hold tokio and AOS objects, so destroy them before either one.
        let _runtime = runtime.enter();
        drop(local);
        self.application.0.finish();
    }
}

/// Panics if `error` isn't null.  Takes ownership of `error`.  `what` is the start of the panic
/// message.
fn check_shutdown_error(error: *mut aos_error_t, what: &str) {
    if !error.is_null() {
        // SAFETY: The caller gave us ownership of the error.
        let code = unsafe {
            let code = aos_error_code(error);
            aos_error_destroy(error);
            code
        };
        panic!("{what} with error code {code}");
    }
}

/// Builds the current-thread runtime that drives `aio`, with a park hook that calls
/// `PrepareToWait()`.
fn build_runtime(aio: &Aio) -> (tokio::runtime::Runtime, Arc<ParkState>) {
    let park = Arc::new(ParkState {
        armed_deadline_ns: AtomicI64::new(i64::MAX),
        rearm: Notify::new(),
    });
    let park_hook_state = park.clone();
    let park_hook_aio = AioForParkHook(aio.0);
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        // tokio calls this right before it parks.  Tasks may have used AOS since the driver started
        // waiting, so its deadline could be out of date.
        //
        // prepare_to_wait() runs the before-wait functions.  If it finds work to do, or a deadline
        // earlier than the driver's, wake the driver.  tokio checks for ready tasks again after
        // this hook, so then it runs the driver instead of parking.
        .on_thread_park(move || {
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
    use std::{borrow::Borrow, cell::RefCell, path::Path};

    use aos_configuration::read_config_from;
    use aos_events_event_loop_runtime::{Sender, Watcher};
    use aos_events_event_loop_runtime_test_lib::empty_shared_memory;
    use aos_testing_path::artifact_path;
    use futures::never::Never;
    use pong_rust_fbs::aos::examples as pong;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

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
        exit: ExitHandle,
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

    /// The other side.  It watches in a separate tokio task, to check that AOS futures work there.
    async fn to_socket(
        runtime: EventLoopRuntime<'_>,
        address: tokio::sync::oneshot::Receiver<std::net::SocketAddr>,
        got: Rc<RefCell<Option<i32>>>,
        exit: ExitHandle,
    ) -> Never {
        let mut pongs: Watcher<pong::Pong> = runtime.make_watcher("/test").unwrap();
        runtime.on_run().borrow().await;
        let watch =
            tokio::task::spawn_local(async move { pongs.next().await.message().unwrap().value() });
        let address = address.await.unwrap();
        let mut socket = tokio::net::TcpStream::connect(address).await.unwrap();
        socket.write_i32(971).await.unwrap();
        *got.borrow_mut() = Some(watch.await.unwrap());
        exit.exit().await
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
                event_loop.run_with(|runtime| {
                    let runtime = *runtime;
                    runtime.spawn(until(from_socket(runtime, address_tx), stop, exit));
                });
            });
            let mut event_loop = ShmEventLoop::new(config);
            let exit = event_loop.make_exit_handle();
            let got = Rc::new(RefCell::new(None));
            let result = got.clone();
            event_loop.run_with(|runtime| {
                let runtime = *runtime;
                runtime.spawn(to_socket(runtime, address_rx, got, exit));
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
                    event_loop.run_with(|runtime| setup(*runtime, exit));
                });
            }
        }

        event_loop_runtime_tests!(TokioShm);
    }
}
