#![warn(unsafe_op_in_unsafe_fn)]

//! Runs an `EventLoopRuntime` application and tokio on the same thread.
//!
//! [`ShmEventLoop`] and [`Simulation`] take the same applications as the ones in
//! `aos_events_shm_event_loop` and `aos_events_simulated_event_loop`.  The application can also use
//! tokio's sockets, timers and tasks.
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
    cell::{Cell, RefCell},
    ffi::CString,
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
    aos_simulated_event_loop_factory_finish_external_run,
    aos_simulated_event_loop_factory_is_running, aos_simulated_event_loop_factory_make_event_loop,
    aos_simulated_event_loop_factory_make_exit_handle,
    aos_simulated_event_loop_factory_scheduler_aio,
    aos_simulated_event_loop_factory_start_external_run, aos_simulated_event_loop_factory_t,
};
use aos_events_event_loop_runtime::{
    EventLoopRuntime, EventLoopRuntimeHolder, ExecutorState, ExitHandle,
};
use aos_events_shm_event_loop::Scoped;
use aos_events_simulated_event_loop::{SimulatedEventLoopFactory, SimulatedEventLoopHolder};
use aos_flatbuffers::{transmute_table_to, Flatbuffer};
use tokio::{io::unix::AsyncFd, runtime::Runtime, sync::Notify, task::LocalSet};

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

thread_local! {
    /// Whether an AOS event has woken a task since this was last cleared.  The simulation's park
    /// hook uses this to know when to stop running events and let the task run.
    static TASK_WOKEN: Cell<bool> = const { Cell::new(false) };

    /// The applications of the simulations that C++ made on this thread.  C++ can run their event
    /// loops again after the simulation is gone, and AOS watchers can't be removed.  So, their
    /// callbacks need these until the thread exits.
    static APPLICATIONS: RefCell<Vec<Application>> = const { RefCell::new(Vec::new()) };
}

/// Polls an application's task as part of a tokio task.
#[derive(Clone)]
struct Application(Rc<ExecutorState>);

impl Application {
    fn new() -> Self {
        Self(Rc::new(ExecutorState::with_executor(|| {
            TASK_WOKEN.with(|woken| woken.set(true))
        })))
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

/// A simulation factory pointer that tokio's park hook can hold.  See [`AioForParkHook`].
struct FactoryForParkHook(*mut aos_simulated_event_loop_factory_t);

impl FactoryForParkHook {
    fn is_running(&self) -> bool {
        // SAFETY: The factory outlives the runtime whose hook this is.
        unsafe { aos_simulated_event_loop_factory_is_running(self.0) }
    }
}

// SAFETY: As for AioForParkHook, this is only used on the simulation's thread.
unsafe impl Send for FactoryForParkHook {}
// SAFETY: As above.
unsafe impl Sync for FactoryForParkHook {}

/// Builds the current-thread runtime for a simulation.  Its park hook runs the simulation.
///
/// Simulated time only advances when tokio has nothing to run.  That way, a task that an event
/// wakes runs at that event's simulated time:
///
/// 1. tokio has no ready tasks, so it calls the park hook.
/// 2. The hook runs simulated events, one per `Poll(false)`, until one wakes a task.  See
///    [`TASK_WOKEN`].
/// 3. tokio checks for ready tasks again after the hook, and runs the task.
/// 4. Once tokio is idle again, it calls the hook, which continues with the next event.
fn build_simulation_runtime(
    aio: &Aio,
    factory: *mut aos_simulated_event_loop_factory_t,
) -> (tokio::runtime::Runtime, Arc<ParkState>) {
    let park = Arc::new(ParkState {
        armed_deadline_ns: AtomicI64::new(i64::MAX),
        rearm: Notify::new(),
    });
    let park_hook_state = park.clone();
    let park_hook_aio = AioForParkHook(aio.0);
    let park_hook_factory = FactoryForParkHook(factory);
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .on_thread_park(move || {
            let aio = park_hook_aio.aio();
            if park_hook_factory.is_running() {
                // Run the before-wait functions, even if there is always another event to run.
                aio.prepare_to_wait();
            }
            for _ in 0..POLLS_PER_TURN {
                if !park_hook_factory.is_running() {
                    // The simulation has stopped.  Wake the driver, which checks for that and
                    // returns.
                    park_hook_state.rearm.notify_one();
                    return;
                }
                // Run one event.
                TASK_WOKEN.with(|woken| woken.set(false));
                if aio.poll() {
                    if TASK_WOKEN.with(|woken| woken.get()) {
                        // Return, so that tokio runs the task instead of parking.
                        return;
                    }
                    continue;
                }
                match aio.prepare_to_wait() {
                    None => continue,
                    Some(deadline_ns) => {
                        // There is nothing to run until the deadline passes or the Aio's fd becomes
                        // readable.  Let tokio park.  The driver waits for both.  If it is waiting
                        // for a later deadline, wake it so that it uses this one.
                        let armed = park_hook_state
                            .armed_deadline_ns
                            .swap(deadline_ns, Ordering::Relaxed);
                        if deadline_ns < armed {
                            park_hook_state.rearm.notify_one();
                        }
                        return;
                    }
                }
            }
            // This ran a lot of events without waking a task.  Return, so that tokio can check its
            // own sockets and timers.  Waking the driver keeps tokio from parking, so it calls this
            // hook again soon.
            park_hook_state.rearm.notify_one();
        })
        .build()
        .expect("Failed to build the tokio runtime");
    (runtime, park)
}

/// Waits until the simulation has stopped.
///
/// The park hook runs the simulation, not this.  tokio only calls the hook when it is about to
/// park, so something has to wake tokio up again.  This does that when the scheduler `Aio`'s fd
/// becomes readable, when its deadline passes, or when the hook asks.
async fn wait_for_simulation(
    wait_fd: RawFd,
    park: &ParkState,
    factory: *mut aos_simulated_event_loop_factory_t,
) {
    // SAFETY: As in drive().
    let wait_fd =
        unsafe { AsyncFd::register_with_interest(WaitFd(wait_fd), tokio::io::Interest::READABLE) }
            .expect("Failed to register the Aio's wait fd with tokio");
    loop {
        // SAFETY: The factory is live for the simulation.
        if !unsafe { aos_simulated_event_loop_factory_is_running(factory) } {
            return;
        }
        let deadline_ns = park.armed_deadline_ns.load(Ordering::Relaxed);
        tokio::select! {
            guard = wait_fd.readable() => {
                guard.expect("Waiting on the Aio's wait fd failed").clear_ready();
            }
            _ = sleep_until_ns(deadline_ns) => {
                park.armed_deadline_ns.store(i64::MAX, Ordering::Relaxed);
            }
            _ = park.rearm.notified() => {}
        }
    }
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

/// A simulation with tokio as the outer loop.  Use this instead of the factory's `run()`.
///
/// tokio drives the simulation scheduler's `Aio`, which runs the simulated events.  Simulated time
/// only advances when no task is ready to run.
///
/// AOS's clock and timers use simulated time.  tokio's own timers and sockets run in real time.
/// See `documentation/adr/0008-tokio-on-the-event-loop-thread.md`.
///
/// C++ can use this too, with `aos/events/tokio_simulation.h`.
pub struct Simulation<'factory> {
    factory: *mut aos_simulated_event_loop_factory_t,
    wait_fd: RawFd,
    /// The applications from [`Simulation::add_application()`].
    applications: Vec<Application>,
    // This has to be dropped before the runtime, because its tasks may hold tokio objects.
    local: LocalSet,
    runtime: Runtime,
    park: Arc<ParkState>,
    _factory: PhantomData<&'factory mut aos_simulated_event_loop_factory_t>,
}

impl<'factory> Simulation<'factory> {
    /// Makes a simulation that runs `factory`.
    pub fn new(factory: &'factory mut SimulatedEventLoopFactory<'_>) -> Self {
        // SAFETY: This borrows the factory for as long as the simulation exists.
        unsafe { Self::from_raw(factory.as_raw()) }
    }

    /// Makes a simulation that runs `factory`.
    ///
    /// # Safety
    ///
    /// `factory` must stay live until this is run or dropped, and nothing else may run it before
    /// then.
    pub unsafe fn from_raw(factory: *mut aos_simulated_event_loop_factory_t) -> Self {
        // SAFETY: The factory is live, and owns its scheduler's Aio.
        let aio = Aio(unsafe { aos_simulated_event_loop_factory_scheduler_aio(factory) });
        // Do this first, before anything can submit raw requests.  See ShmEventLoop::run_with().
        let wait_fd = aio.wait_fd();
        let (runtime, park) = build_simulation_runtime(&aio, factory);
        Self {
            factory,
            wait_fd,
            applications: Vec::new(),
            local: LocalSet::new(),
            runtime,
            park,
            _factory: PhantomData,
        }
    }

    /// Makes an event loop, and sets up an application on it with `fun`.  This is the same as
    /// `SimulatedEventLoopFactory::make_runtime()`.
    pub fn make_runtime<F>(
        &mut self,
        name: &str,
        node_name: &str,
        fun: F,
    ) -> EventLoopRuntimeHolder<SimulatedEventLoopHolder>
    where
        F: for<'event_loop> FnOnce(EventLoopRuntime<'event_loop>),
    {
        let name = CString::new(name).expect("Names can't contain NUL");
        let node_name = CString::new(node_name).expect("Names can't contain NUL");
        // SAFETY: The factory is live, and the holder takes the event loop.
        let holder = unsafe {
            SimulatedEventLoopHolder::new(aos_simulated_event_loop_factory_make_event_loop(
                self.factory,
                name.as_ptr(),
                node_name.as_ptr(),
            ))
        };
        let application = Application::new();
        self.local.spawn_local(application.clone());
        let _runtime = self.runtime.enter();
        let _local = self.local.enter();
        EventLoopRuntimeHolder::with_state(holder, application.0, fun)
    }

    /// Sets up an application with `fun`, on an event loop that C++ made.
    ///
    /// # Safety
    ///
    /// `event_loop` must be one of this simulation's event loops.  It must stay live until this is
    /// run or dropped.
    pub unsafe fn add_application<F>(&mut self, event_loop: *mut aos_event_loop_t, fun: F)
    where
        F: for<'event_loop> FnOnce(EventLoopRuntime<'event_loop>),
    {
        let application = Application::new();
        APPLICATIONS.with_borrow_mut(|all| all.push(application.clone()));
        self.applications.push(application.clone());
        self.local.spawn_local(application.clone());
        let _runtime = self.runtime.enter();
        let _local = self.local.enter();
        // SAFETY: The caller promises that the event loop is live until this is run or dropped, and
        // that destroys the task.  APPLICATIONS keeps the state for the event loop's callbacks.
        unsafe { EventLoopRuntime::with(event_loop, &application.0, fun) };
    }

    /// Makes a handle that stops the whole simulation.
    pub fn make_exit_handle(&mut self) -> ExitHandle {
        // SAFETY: The factory is live.
        unsafe {
            ExitHandle::new(aos_simulated_event_loop_factory_make_exit_handle(
                self.factory,
            ))
        }
    }

    /// Runs the simulation until it runs out of events, or an [`ExitHandle`] stops it.
    ///
    /// # Panics
    ///
    /// Panics if the simulation reports an error.
    pub fn run(self) {
        // SAFETY: The factory is live.
        check_shutdown_error(
            unsafe { aos_simulated_event_loop_factory_start_external_run(self.factory) },
            "The simulation failed to start",
        );
        self.local.block_on(
            &self.runtime,
            wait_for_simulation(self.wait_fd, &self.park, self.factory),
        );
        // SAFETY: The factory is live, and its external run has stopped.
        check_shutdown_error(
            unsafe { aos_simulated_event_loop_factory_finish_external_run(self.factory) },
            "The simulation stopped",
        );
    }
}

impl Drop for Simulation<'_> {
    fn drop(&mut self) {
        let _runtime = self.runtime.enter();
        for application in self.applications.drain(..) {
            application.0.finish();
        }
    }
}

/// The C API for [`Simulation`].  `aos/events/tokio_simulation.h` declares it.
pub mod c_api {
    use super::*;

    /// Makes a simulation that runs `factory`.
    ///
    /// # Safety
    ///
    /// The same as [`Simulation::from_raw()`].
    #[no_mangle]
    pub unsafe extern "C" fn aos_tokio_simulation_create(
        factory: *mut aos_simulated_event_loop_factory_t,
    ) -> *mut Simulation<'static> {
        // SAFETY: The caller makes the same promises that from_raw() needs.
        Box::into_raw(Box::new(unsafe { Simulation::from_raw(factory) }))
    }

    /// Runs the simulation, and destroys it.
    ///
    /// # Safety
    ///
    /// `simulation` must be from [`aos_tokio_simulation_create()`], not yet run or destroyed.
    #[no_mangle]
    pub unsafe extern "C" fn aos_tokio_simulation_run(simulation: *mut Simulation<'static>) {
        // SAFETY: The caller gives us ownership.  The pointer came from Box::into_raw().
        unsafe { Box::from_raw(simulation) }.run();
    }

    /// Destroys a simulation that hasn't run.
    ///
    /// # Safety
    ///
    /// The same as [`aos_tokio_simulation_run()`].
    #[no_mangle]
    pub unsafe extern "C" fn aos_tokio_simulation_destroy(simulation: *mut Simulation<'static>) {
        // SAFETY: The caller gives us ownership.  The pointer came from Box::into_raw().
        drop(unsafe { Box::from_raw(simulation) });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{borrow::Borrow, cell::RefCell, path::Path, time::Duration};

    use aos_configuration::read_config_from;
    use aos_events_event_loop_runtime::{Sender, Watcher};
    use aos_events_event_loop_runtime_test_lib::empty_shared_memory;
    use aos_testing_path::artifact_path;
    use futures::never::Never;
    use ping_lib::PingTask;
    use ping_rust_fbs::aos::examples as ping;
    use pong_rust_fbs::aos::examples as pong;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    fn config() -> impl Flatbuffer<RustConfiguration<'static>> {
        aos_test_init::test_init();
        read_config_from(&artifact_path(Path::new(
            "aos/testing/ping_pong/pingpong_config.json",
        )))
        .unwrap()
    }

    type Log = Rc<RefCell<Vec<(&'static str, i32, i64)>>>;

    /// An application that records every ping and pong, and when it got them.  It doesn't use tokio.
    async fn record(runtime: EventLoopRuntime<'_>, log: Log, exit: ExitHandle) -> Never {
        let mut pings: Watcher<ping::Ping> = runtime.make_watcher("/test").unwrap();
        let mut pongs: Watcher<pong::Pong> = runtime.make_watcher("/test").unwrap();
        let mut timer = runtime.add_timer();
        timer.setup(
            runtime.monotonic_now() + Duration::from_millis(10_005),
            None,
        );
        runtime.on_run().borrow().await;
        let start: i64 = runtime.monotonic_now().into();
        let now = || i64::from(runtime.monotonic_now()) - start;
        let pings = async {
            loop {
                let value = pings.next().await.message().unwrap().value();
                log.borrow_mut().push(("ping", value, now()));
            }
        };
        let pongs = async {
            loop {
                let value = pongs.next().await.message().unwrap().value();
                log.borrow_mut().push(("pong", value, now()));
            }
        };
        tokio::select! {
            biased;
            // tokio::join! rotates which one it polls first, which would change the order here.
            _ = async { futures::join!(pings, pongs) } => unreachable!(),
            _ = timer.tick() => exit.exit().await,
        }
    }

    /// ping_lib and pong_lib don't know about tokio.  They have to give exactly the same results
    /// with it, at the same simulated times.
    #[test]
    fn simulation_matches_without_tokio() {
        let config = config();
        let run = |on_tokio: bool| {
            let log = Log::default();
            let mut factory = SimulatedEventLoopFactory::new(&config);
            let ping_app = |runtime: EventLoopRuntime| {
                let ping = PingTask::new();
                runtime.spawn(async move { ping.tasks(runtime, 10000).await });
            };
            let pong_app = |runtime: EventLoopRuntime| {
                runtime.spawn(async move { pong_lib::pong(runtime).await });
            };
            let exit = factory.make_exit_handle();
            let seen = log.clone();
            let record_app = move |runtime: EventLoopRuntime| {
                runtime.spawn(async move { record(runtime, seen, exit).await });
            };
            if on_tokio {
                let mut simulation = Simulation::new(&mut factory);
                let _ping = simulation.make_runtime("ping", "", ping_app);
                let _pong = simulation.make_runtime("pong", "", pong_app);
                let _record = simulation.make_runtime("record", "", record_app);
                simulation.run();
            } else {
                let _ping = factory.make_runtime("ping", "", ping_app);
                let _pong = factory.make_runtime("pong", "", pong_app);
                let _record = factory.make_runtime("record", "", record_app);
                factory.run();
            }
            log.take()
        };
        let without = run(false);
        let with = run(true);
        assert!(without.len() > 2000);
        assert_eq!(without, with);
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
    fn sockets_in_a_simulation() {
        let config = config();
        let mut factory = SimulatedEventLoopFactory::new(&config);
        let mut simulation = Simulation::new(&mut factory);
        let exit = simulation.make_exit_handle();
        let (tx, rx) = tokio::sync::oneshot::channel();
        let got = Rc::new(RefCell::new(None));
        let result = got.clone();
        let _from = simulation.make_runtime("from", "", move |runtime| {
            runtime.spawn(async move { from_socket(runtime, tx).await });
        });
        let _to = simulation.make_runtime("to", "", move |runtime| {
            runtime.spawn(async move { to_socket(runtime, rx, got, exit).await });
        });
        simulation.run();
        assert_eq!(result.take(), Some(971));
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

    mod simulated {
        use super::*;

        struct TokioSimulated;

        impl Backend for TokioSimulated {
            fn run(config: &Config, setups: Vec<Setup>) {
                let mut factory = SimulatedEventLoopFactory::new(config);
                let mut simulation = Simulation::new(&mut factory);
                let mut runtimes = Vec::new();
                for (i, setup) in setups.into_iter().enumerate() {
                    let exit = simulation.make_exit_handle();
                    runtimes.push(
                        simulation
                            .make_runtime(&format!("app{i}"), "", |runtime| setup(runtime, exit)),
                    );
                }
                simulation.run();
            }
        }

        event_loop_runtime_tests!(TokioSimulated);
    }
}
