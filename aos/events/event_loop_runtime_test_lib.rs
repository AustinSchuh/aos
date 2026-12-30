//! Tests for the [`EventLoopRuntime`] API which every backend runs.
//!
//! A backend implements [`Backend`] in its own tests, and lists the tests with
//! [`event_loop_runtime_tests!`].
//!
//! These test helpers live in their own crate because event_loop_runtime_test.cc also uses them, on
//! an event loop that C++ owns.  It links against the `extern "C"` symbols below, so they have to be
//! a testonly library C++ can depend on rather than `#[cfg(test)]` code inside the runtime crate.

use std::{
    borrow::Borrow,
    cell::RefCell,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    time::Duration,
};

use aos_configuration::read_config_from;
use aos_configuration_fbs::aos::Configuration;
use aos_events_event_loop_runtime::{
    CallbackDeliveryStrategy, CppEventLoop as EventLoop, EventLoopHolder, EventLoopRuntime,
    EventLoopRuntimeHolder, ExitHandle, Fetcher, RawFetcher, SendError, Sender,
    ThreadSafeExitHandle, Timer, Watcher,
};
use aos_flatbuffers::NonSizePrefixedFlatbuffer;
use futures::{
    future::{pending, LocalBoxFuture},
    never::Never,
    FutureExt,
};
use ping_rust_fbs::aos::examples::{root_as_ping, Ping, PingBuilder};
use pong_rust_fbs::aos::examples::{Pong, PongBuilder};

/// Represents a holder of the event loop that is managed in C++.
struct CppEventLoopHolder(*const EventLoop);

// SAFETY: We defer the requirement that the event loop is valid and won't move to C++.
unsafe impl EventLoopHolder for CppEventLoopHolder {
    fn as_raw(&self) -> *const EventLoop {
        self.0
    }
}

#[derive(Debug, Default)]
struct GlobalState {
    creation_count: u32,
    drop_count: u32,
    on_run_count: u32,
    before_count: u32,
    watcher_count: u32,
    after_count: u32,
}

thread_local!(static GLOBAL_STATE: RefCell<GlobalState> = Default::default());

fn completed_test_count_internal() -> u32 {
    GLOBAL_STATE.with(|g| {
        let g = &mut *g.borrow_mut();
        let count = g.creation_count;
        assert_eq!(count, g.on_run_count);
        assert_eq!(count, g.before_count);
        assert_eq!(count, g.watcher_count);
        assert_eq!(count, g.after_count);
        assert_eq!(count, g.drop_count);
        count
    })
}

fn started_test_count_internal() -> u32 {
    GLOBAL_STATE.with(|g| g.borrow().on_run_count)
}

pub struct TestApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
    raw_ping_fetcher: RawFetcher,
}

impl TestApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let mut raw_ping_fetcher = None;
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            let ping_channel = runtime
                .get_raw_channel("/test", "aos.examples.Ping")
                .expect("Should have Ping channel");
            let mut raw_ping_watcher = runtime.make_raw_watcher(ping_channel);
            let mut raw_pong_sender = runtime.make_raw_sender(
                runtime
                    .get_raw_channel("/test", "aos.examples.Pong")
                    .expect("Should have Pong channel"),
            );
            let on_run = runtime.on_run();
            runtime.spawn(async move {
                on_run.borrow().await;
                GLOBAL_STATE.with(|g| {
                    let g = &mut *g.borrow_mut();
                    assert_eq!(g.creation_count, g.drop_count + 1);
                    assert_eq!(g.drop_count, g.on_run_count);
                    assert_eq!(g.drop_count, g.before_count);
                    assert_eq!(g.drop_count, g.watcher_count);
                    assert_eq!(g.drop_count, g.after_count);
                    g.on_run_count += 1;
                });
                loop {
                    let context = raw_ping_watcher.next().await;
                    assert!(!context.monotonic_event_time().is_min_time());
                    assert!(!context.data().is_none());
                    GLOBAL_STATE.with(|g| {
                        let g = &mut *g.borrow_mut();
                        assert_eq!(g.creation_count, g.drop_count + 1);
                        assert_eq!(g.creation_count, g.on_run_count);
                        assert_eq!(g.creation_count, g.before_count);
                        assert_eq!(g.drop_count, g.watcher_count);
                        assert_eq!(g.drop_count, g.after_count);
                        g.watcher_count += 1;
                    });
                    let ping = root_as_ping(context.data().expect("should have the data"))
                        .expect("Ping should be valid");

                    let mut builder = raw_pong_sender.make_builder();
                    let mut pong = PongBuilder::new(builder.fbb());
                    pong.add_value(ping.value());
                    let pong = pong.finish();
                    // SAFETY: We're sending the correct type here.
                    unsafe { builder.send(pong) }.expect("send should succeed");
                }
            });
            raw_ping_fetcher = Some(runtime.make_raw_fetcher(ping_channel));
        });
        Self {
            _runtime: runtime,
            raw_ping_fetcher: raw_ping_fetcher.unwrap(),
        }
    }

    fn before_sending(&mut self) {
        GLOBAL_STATE.with(|g| {
            let g = &mut *g.borrow_mut();
            assert_eq!(g.creation_count, g.drop_count + 1);
            assert_eq!(g.creation_count, g.on_run_count);
            assert_eq!(g.drop_count, g.before_count);
            assert_eq!(g.drop_count, g.watcher_count);
            assert_eq!(g.drop_count, g.after_count);
            g.before_count += 1;
        });
        assert!(
            !self.raw_ping_fetcher.fetch(),
            "should not have message yet"
        );
        assert!(
            !self.raw_ping_fetcher.fetch_next(),
            "should not have message yet"
        );
        let context = self.raw_ping_fetcher.context();
        assert!(context.monotonic_event_time().is_min_time());
        assert!(context.data().is_none());
    }

    fn after_sending(&mut self) {
        GLOBAL_STATE.with(|g| {
            let g = &mut *g.borrow_mut();
            assert_eq!(g.creation_count, g.drop_count + 1);
            assert_eq!(g.creation_count, g.on_run_count);
            assert_eq!(g.creation_count, g.before_count);
            assert_eq!(g.creation_count, g.watcher_count);
            assert_eq!(g.drop_count, g.after_count);
            g.after_count += 1;
        });
        assert!(self.raw_ping_fetcher.fetch(), "should have message now");
        let context = self.raw_ping_fetcher.context();
        assert!(!context.monotonic_event_time().is_min_time());
    }
}

impl Drop for TestApplication {
    fn drop(&mut self) {
        GLOBAL_STATE.with(|g| {
            let g = &mut *g.borrow_mut();
            assert_eq!(g.creation_count, g.drop_count + 1);
            assert_eq!(g.creation_count, g.on_run_count);
            assert_eq!(g.creation_count, g.before_count);
            assert_eq!(g.creation_count, g.watcher_count);
            assert_eq!(g.creation_count, g.after_count);
            g.drop_count += 1;
        });
    }
}

pub struct TypedTestApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
    ping_fetcher: Fetcher<Ping<'static>>,
}

impl TypedTestApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let mut ping_fetcher = None;
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            let mut ping_watcher = runtime.make_watcher::<Ping<'static>>("/test").unwrap();
            let mut pong_sender = runtime.make_sender::<Pong<'static>>("/test").unwrap();
            let on_run = runtime.on_run();
            runtime.spawn(async move {
                on_run.borrow().await;
                GLOBAL_STATE.with(|g| {
                    let g = &mut *g.borrow_mut();
                    assert_eq!(g.creation_count, g.drop_count + 1);
                    assert_eq!(g.drop_count, g.on_run_count);
                    assert_eq!(g.drop_count, g.before_count);
                    assert_eq!(g.drop_count, g.watcher_count);
                    assert_eq!(g.drop_count, g.after_count);
                    g.on_run_count += 1;
                });
                loop {
                    let context = ping_watcher.next().await;
                    assert!(!context.monotonic_event_time().is_min_time());
                    assert!(!context.message().is_none());
                    GLOBAL_STATE.with(|g| {
                        let g = &mut *g.borrow_mut();
                        assert_eq!(g.creation_count, g.drop_count + 1);
                        assert_eq!(g.creation_count, g.on_run_count);
                        assert_eq!(g.creation_count, g.before_count);
                        assert_eq!(g.drop_count, g.watcher_count);
                        assert_eq!(g.drop_count, g.after_count);
                        g.watcher_count += 1;
                    });
                    let ping: Ping<'_> = context.message().unwrap();

                    let mut builder = pong_sender.make_builder();
                    let mut pong = PongBuilder::new(builder.fbb());
                    pong.add_value(ping.value());
                    let pong = pong.finish();
                    builder.send(pong).expect("send should succeed");
                }
            });
            ping_fetcher = Some(runtime.make_fetcher("/test").unwrap());
        });
        Self {
            _runtime: runtime,
            ping_fetcher: ping_fetcher.unwrap(),
        }
    }

    fn before_sending(&mut self) {
        GLOBAL_STATE.with(|g| {
            let g = &mut *g.borrow_mut();
            assert_eq!(g.creation_count, g.drop_count + 1);
            assert_eq!(g.creation_count, g.on_run_count);
            assert_eq!(g.drop_count, g.before_count);
            assert_eq!(g.drop_count, g.watcher_count);
            assert_eq!(g.drop_count, g.after_count);
            g.before_count += 1;
        });
        assert!(!self.ping_fetcher.fetch(), "should not have message yet");
        assert!(
            !self.ping_fetcher.fetch_next(),
            "should not have message yet"
        );
        let context = self.ping_fetcher.context();
        assert!(context.monotonic_event_time().is_min_time());
        assert!(context.message().is_none());
    }

    fn after_sending(&mut self) {
        GLOBAL_STATE.with(|g| {
            let g = &mut *g.borrow_mut();
            assert_eq!(g.creation_count, g.drop_count + 1);
            assert_eq!(g.creation_count, g.on_run_count);
            assert_eq!(g.creation_count, g.before_count);
            assert_eq!(g.creation_count, g.watcher_count);
            assert_eq!(g.drop_count, g.after_count);
            g.after_count += 1;
        });
        assert!(self.ping_fetcher.fetch(), "should have message now");
        let context = self.ping_fetcher.context();
        assert!(!context.monotonic_event_time().is_min_time());
    }
}

impl Drop for TypedTestApplication {
    fn drop(&mut self) {
        GLOBAL_STATE.with(|g| {
            let g = &mut *g.borrow_mut();
            assert_eq!(g.creation_count, g.drop_count + 1);
            assert_eq!(g.creation_count, g.on_run_count);
            assert_eq!(g.creation_count, g.before_count);
            assert_eq!(g.creation_count, g.watcher_count);
            assert_eq!(g.creation_count, g.after_count);
            g.drop_count += 1;
        });
    }
}

async fn panic_application() -> Never {
    panic!("Test Rust panic");
}

pub struct PanicApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
}

impl PanicApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            runtime.spawn(panic_application());
        });

        Self { _runtime: runtime }
    }
}

async fn panic_on_run_application(runtime: EventLoopRuntime<'_>) -> Never {
    runtime.on_run().borrow().await;
    panic!("Test Rust panic");
}

pub struct PanicOnRunApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
}

impl PanicOnRunApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            runtime.spawn(panic_on_run_application(runtime));
        });

        Self { _runtime: runtime }
    }
}

#[no_mangle]
pub unsafe extern "C" fn make_test_application_raw(
    event_loop: *mut EventLoop,
) -> *mut TestApplication {
    GLOBAL_STATE.with(|g| {
        g.borrow_mut().creation_count += 1;
    });
    Box::into_raw(Box::new(TestApplication::new(CppEventLoopHolder(
        event_loop,
    ))))
}

#[no_mangle]
pub unsafe extern "C" fn test_application_before_sending(app: *mut TestApplication) {
    (*app).before_sending();
}

#[no_mangle]
pub unsafe extern "C" fn test_application_after_sending(app: *mut TestApplication) {
    (*app).after_sending();
}

#[no_mangle]
pub unsafe extern "C" fn test_application_destroy(app: *mut TestApplication) {
    let _ = Box::from_raw(app);
}

#[no_mangle]
pub unsafe extern "C" fn make_typed_test_application_raw(
    event_loop: *mut EventLoop,
) -> *mut TypedTestApplication {
    GLOBAL_STATE.with(|g| {
        g.borrow_mut().creation_count += 1;
    });
    Box::into_raw(Box::new(TypedTestApplication::new(CppEventLoopHolder(
        event_loop,
    ))))
}

#[no_mangle]
pub unsafe extern "C" fn typed_test_application_before_sending(app: *mut TypedTestApplication) {
    (*app).before_sending();
}

#[no_mangle]
pub unsafe extern "C" fn typed_test_application_after_sending(app: *mut TypedTestApplication) {
    (*app).after_sending();
}

#[no_mangle]
pub unsafe extern "C" fn typed_test_application_destroy(app: *mut TypedTestApplication) {
    let _ = Box::from_raw(app);
}

#[no_mangle]
pub unsafe extern "C" fn make_panic_application_raw(
    event_loop: *mut EventLoop,
) -> *mut PanicApplication {
    Box::into_raw(Box::new(PanicApplication::new(CppEventLoopHolder(
        event_loop,
    ))))
}

#[no_mangle]
pub unsafe extern "C" fn panic_application_destroy(app: *mut PanicApplication) {
    let _ = Box::from_raw(app);
}

#[no_mangle]
pub unsafe extern "C" fn make_panic_on_run_application_raw(
    event_loop: *mut EventLoop,
) -> *mut PanicOnRunApplication {
    Box::into_raw(Box::new(PanicOnRunApplication::new(CppEventLoopHolder(
        event_loop,
    ))))
}

#[no_mangle]
pub unsafe extern "C" fn panic_on_run_application_destroy(app: *mut PanicOnRunApplication) {
    let _ = Box::from_raw(app);
}

#[no_mangle]
pub extern "C" fn completed_test_count() -> u32 {
    completed_test_count_internal()
}

#[no_mangle]
pub extern "C" fn started_test_count() -> u32 {
    started_test_count_internal()
}

pub type Config = NonSizePrefixedFlatbuffer<Configuration<'static>, Vec<u8>>;

/// Sets up an application on an event loop.  The [`ExitHandle`] stops that event loop.
pub type Setup = Box<dyn for<'a> FnOnce(EventLoopRuntime<'a>, ExitHandle) + Send>;

/// The same as [`Setup`], for backends that use [`run_on_threads()`].
pub type ThreadSafeSetup =
    Box<dyn for<'a> FnOnce(EventLoopRuntime<'a>, ThreadSafeExitHandle) + Send>;

/// Something that runs [`EventLoopRuntime`] applications.  Each one runs the tests that
/// [`event_loop_runtime_tests!`] lists.
pub trait Backend {
    /// Makes an event loop for each of `setups`, and runs all of them until the first one exits.
    /// Then this stops the others.
    ///
    /// Each one is set up in order, before any of the event loops runs its task.  The first one runs
    /// on the calling thread.
    fn run(config: &Config, setups: Vec<Setup>);
}

/// Runs each of `setups` on its own thread, with its own event loop.  They send messages to each
/// other through shared memory, like separate processes do.  Only one test at a time can do this,
/// so this waits for the others.  This implements [`Backend::run()`] for real event loops.
///
/// `run_one` makes one event loop, and runs the application on it until it exits.
pub fn run_on_threads(
    config: &Config,
    mut setups: Vec<Setup>,
    run_one: impl Fn(&Config, ThreadSafeSetup) + Sync,
) {
    let _lock = empty_shared_memory();
    let first = setups.remove(0);
    let exit_handles = Arc::new(Mutex::new(Vec::new()));
    std::thread::scope(|scope| {
        for setup in setups {
            let exit_handles = exit_handles.clone();
            let setup: ThreadSafeSetup = Box::new(move |runtime, exit_handle| {
                exit_handles.lock().unwrap().push(exit_handle.clone());
                setup(runtime, exit_handle.into())
            });
            scope.spawn(|| run_one(config, setup));
        }
        run_one(
            config,
            Box::new(|runtime, exit_handle| first(runtime, exit_handle.into())),
        );
        for exit_handle in exit_handles.lock().unwrap().iter() {
            exit_handle.exit_sync();
        }
    });
}

/// Deletes the messages of earlier tests from shared memory.  The tests in a process run in
/// parallel, but share the queues, so this also keeps the others out until the result is dropped.
pub fn empty_shared_memory() -> MutexGuard<'static, ()> {
    static LOCK: Mutex<()> = Mutex::new(());
    // It doesn't matter if another test failed while it had the lock.
    let lock = LOCK.lock().unwrap_or_else(|error| error.into_inner());
    // test_init() puts the queues here.  Without it, they would be the robot's own.
    let base = std::env::var("TEST_TMPDIR").expect("Run this with bazel, which sets TEST_TMPDIR");
    let _ = std::fs::remove_dir_all(Path::new(&base).join("aos"));
    lock
}

fn test_config() -> Config {
    read_config_from(&aos_testing_path::artifact_path(Path::new(
        "aos/events/event_loop_runtime_test_config.json",
    )))
    .unwrap()
}

/// An application in a test.  It makes its AOS objects, and returns its task.  The task starts once
/// the event loop runs.
type App = Box<dyn for<'a> FnOnce(EventLoopRuntime<'a>) -> LocalBoxFuture<'a, ()> + Send>;

fn app(
    fun: impl for<'a> FnOnce(EventLoopRuntime<'a>) -> LocalBoxFuture<'a, ()> + Send + 'static,
) -> App {
    Box::new(fun)
}

/// Counts the steps that the applications have finished, so that they can wait for each other.
#[derive(Default)]
struct Progress {
    steps: Mutex<usize>,
    changed: Condvar,
}

impl Progress {
    fn finish_step(&self) {
        *self.steps.lock().unwrap() += 1;
        self.changed.notify_all();
    }

    /// Blocks the thread until `count` steps are finished.
    fn wait_for(&self, count: usize) {
        let steps = self.steps.lock().unwrap();
        drop(self.changed.wait_while(steps, |steps| *steps < count));
    }
}

/// Runs `apps`, each on its own event loop, until the task of the last one finishes.
///
/// The last one is set up and started first, and then the others in reverse order.  That way, it is
/// running before they send anything.  An event loop can skip messages from before it runs.
fn run<B: Backend>(apps: Vec<App>) {
    aos_test_init::test_init();
    let config = test_config();
    let count = apps.len();
    // Setting up each application is a step, and then so is starting each event loop.
    //
    // A simulation runs everything on one thread, but in the same order, so it never has to wait.
    let progress = Arc::new(Progress::default());
    let finished = Arc::new(AtomicBool::new(false));
    let setups = apps
        .into_iter()
        .rev()
        .enumerate()
        .map(|(i, app)| {
            let (progress, finished) = (progress.clone(), finished.clone());
            let setup: Setup = Box::new(move |runtime, exit_handle| {
                progress.wait_for(i);
                let task = app(runtime);
                progress.finish_step();

                runtime.spawn(async move {
                    (&runtime.on_run()).await;
                    progress.wait_for(count + i);
                    progress.finish_step();
                    task.await;
                    if i == 0 {
                        finished.store(true, Ordering::SeqCst);
                        exit_handle.exit().await
                    }
                    // Keep running.  The backend stops this one.
                    pending().await
                });
            });
            setup
        })
        .collect();
    B::run(&config, setups);
    assert!(finished.load(Ordering::SeqCst), "The task didn't finish");
}

async fn sleep(runtime: EventLoopRuntime<'_>, timer: &mut Timer, duration: Duration) {
    timer.setup(runtime.monotonic_now() + duration, None);
    timer.tick().await;
}

fn send_ping(sender: &mut Sender<Ping<'static>>, value: i32) -> Result<(), SendError> {
    let mut builder = sender.make_builder();
    let mut ping = PingBuilder::new(builder.fbb());
    ping.add_value(value);
    let ping = ping.finish();
    builder.send(ping)
}

/// Lists the tests for a [`Backend`].
#[macro_export]
macro_rules! event_loop_runtime_tests {
    ($backend:ty) => {
        $crate::event_loop_runtime_tests!(
            $backend,
            [
                smoke_test,
                exit_handle_outlives_event_loop,
                panic_immediately,
                panic_on_run,
                drops_objects_while_running,
                sends_finished_message,
                latest_only_skips_to_the_newest,
                latest_only_survives_falling_behind,
                latest_only_ignores_old_messages,
                events_in_order,
                events_in_order_while_busy,
                latest_only_in_order,
                unpolled_future_does_not_block_others,
            ]
        );

        #[test]
        #[should_panic(expected = "Only one task may be spawned per EventLoopRuntime")]
        fn double_spawn_panics() {
            $crate::double_spawn_panics::<$backend>();
        }
    };
    ($backend:ty, [$($name:ident,)*]) => {
        $(
            #[test]
            fn $name() {
                $crate::$name::<$backend>();
            }
        )*
    };
}

/// Tests basic functionality with 2 event loops.
pub fn smoke_test<B: Backend>() {
    const VALUE: i32 = 3132;
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime
                .make_sender("/test")
                .expect("Can't create `Ping` sender");
            Box::pin(async move { send_ping(&mut sender, VALUE).expect("send should succeed") })
        }),
        app(|runtime| {
            let mut watcher: Watcher<Ping> = runtime
                .make_watcher("/test")
                .expect("Can't create `Ping` watcher");
            let mut fetcher: Fetcher<Ping> = runtime
                .make_fetcher("/test")
                .expect("Can't create `Ping` fetcher");
            assert!(!fetcher.fetch(), "should not have message yet");
            Box::pin(async move {
                assert_eq!(watcher.next().await.message().unwrap().value(), VALUE);
                assert!(fetcher.fetch(), "should have message now");
                assert_eq!(fetcher.context().message().unwrap().value(), VALUE);
            })
        }),
    ]);
}

/// An [`ExitHandle`] does nothing once its event loop is gone.
pub fn exit_handle_outlives_event_loop<B: Backend>() {
    aos_test_init::test_init();
    thread_local!(static KEPT: RefCell<Option<ExitHandle>> = const { RefCell::new(None) });
    B::run(
        &test_config(),
        vec![Box::new(|runtime, exit_handle| {
            KEPT.set(Some(exit_handle.clone()));
            runtime.spawn(async move {
                runtime.on_run().borrow().await;
                exit_handle.exit().await
            });
        })],
    );
    KEPT.take().unwrap().exit_sync();
}

/// Checks that `setup` kills the process with "Test Rust panic".  This runs the current test again
/// in another process, and runs `setup` there.
fn expect_death<B: Backend>(setup: Setup) {
    const IN_CHILD: &str = "AOS_EVENT_LOOP_RUNTIME_DEATH_TEST";
    if std::env::var_os(IN_CHILD).is_some() {
        aos_test_init::test_init();
        B::run(&test_config(), vec![setup]);
        return;
    }
    // The test's thread has the test's name.
    let thread = std::thread::current();
    let name = thread.name().unwrap();
    // The other process empties its shared memory, so don't let it use the same folder as the tests
    // that are running here.
    let tmpdir = Path::new(&std::env::var("TEST_TMPDIR").expect("Run this with bazel"))
        .join(name.replace("::", "_"));
    std::fs::create_dir_all(&tmpdir).unwrap();
    let output = std::process::Command::new(std::env::current_exe().unwrap())
        .args([name, "--exact", "--nocapture"])
        .env("TEST_TMPDIR", &tmpdir)
        .env(IN_CHILD, "1")
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(!output.status.success(), "It didn't die: {stderr}");
    assert!(stderr.contains("Test Rust panic"), "{stderr}");
    // Unwinding through C++ isn't allowed, so it has to abort instead.
    assert!(
        stderr.contains("Rust panic, aborting") || stderr.contains("cannot unwind"),
        "{stderr}"
    );
}

pub fn panic_immediately<B: Backend>() {
    expect_death::<B>(Box::new(|runtime, _exit_handle| {
        runtime.spawn(panic_application())
    }));
}

pub fn panic_on_run<B: Backend>() {
    expect_death::<B>(Box::new(|runtime, _exit_handle| {
        runtime.spawn(panic_on_run_application(runtime))
    }));
}

/// A task can drop its fetchers, senders and watchers while the event loop runs.  A canceled future
/// does this to everything that it owns.
pub fn drops_objects_while_running<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime.make_sender("/test").unwrap();
            Box::pin(async move {
                send_ping(&mut sender, 1).unwrap();
                send_ping(&mut sender, 2).unwrap();
            })
        }),
        app(|runtime| {
            let mut watcher: Watcher<Ping> = runtime.make_watcher("/test").unwrap();
            let fetcher: Fetcher<Ping> = runtime.make_fetcher("/test").unwrap();
            let sender: Sender<Pong> = runtime.make_sender("/test").unwrap();
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                watcher.next().await;
                drop((watcher, fetcher, sender));
                // The dropped watcher's channel can still get messages.
                sleep(runtime, &mut timer, Duration::from_millis(20)).await;
            })
        }),
    ]);
}

/// A message can be built separately from sending it.
pub fn sends_finished_message<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let channel = runtime.get_channel::<Ping>("/test").unwrap();
            let mut sender = runtime.make_raw_sender(channel);
            Box::pin(async move {
                let mut fbb = flatbuffers::FlatBufferBuilder::new();
                let mut ping = PingBuilder::new(&mut fbb);
                ping.add_value(1868);
                let ping = ping.finish();
                fbb.finish_minimal(ping);
                // SAFETY: This is the channel's type.
                unsafe { sender.send_message(fbb.finished_data()) }.unwrap();
            })
        }),
        app(|runtime| {
            let mut watcher: Watcher<Ping> = runtime.make_watcher("/test").unwrap();
            Box::pin(async move {
                assert_eq!(watcher.next().await.message().unwrap().value(), 1868);
            })
        }),
    ]);
}

fn latest_only(runtime: EventLoopRuntime, channel: &str) -> Watcher<Ping<'static>> {
    let mut watcher: Watcher<Ping> = runtime.make_watcher(channel).unwrap();
    watcher.configure_delivery_strategy(CallbackDeliveryStrategy::LatestOnly);
    watcher
}

/// Checks that `watcher` doesn't get a message for a while.
async fn expect_nothing(
    runtime: EventLoopRuntime<'_>,
    timer: &mut Timer,
    watcher: &mut Watcher<Ping<'static>>,
) {
    let timeout = sleep(runtime, timer, Duration::from_millis(20)).fuse();
    futures::pin_mut!(timeout);
    futures::select! {
        ping = watcher.next() => panic!("Got {}", ping.message().unwrap().value()),
        () = timeout => {}
    }
}

/// LatestOnly returns the newest message, and skips the ones before it.
pub fn latest_only_skips_to_the_newest<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime.make_sender("/test").unwrap();
            Box::pin(async move {
                for value in 1..=5 {
                    send_ping(&mut sender, value).unwrap();
                }
            })
        }),
        app(|runtime| {
            let mut watcher = latest_only(runtime, "/test");
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                sleep(runtime, &mut timer, Duration::from_millis(50)).await;
                assert_eq!(watcher.next().await.message().unwrap().value(), 5);
                expect_nothing(runtime, &mut timer, &mut watcher).await;
            })
        }),
    ]);
}

/// LatestOnly doesn't crash if the next message has been overwritten.  /short only stores one
/// message, and only allows one every 100 ms.
pub fn latest_only_survives_falling_behind<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime.make_sender("/short").unwrap();
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                for value in 1..=5 {
                    send_ping(&mut sender, value).unwrap();
                    sleep(runtime, &mut timer, Duration::from_millis(150)).await;
                }
            })
        }),
        app(|runtime| {
            let mut watcher = latest_only(runtime, "/short");
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                sleep(runtime, &mut timer, Duration::from_millis(1000)).await;
                assert_eq!(watcher.next().await.message().unwrap().value(), 5);
            })
        }),
    ]);
}

/// LatestOnly doesn't return a message from before the event loop ran.
pub fn latest_only_ignores_old_messages<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime.make_sender("/test").unwrap();
            send_ping(&mut sender, 1).unwrap();
            Box::pin(pending())
        }),
        app(|runtime| {
            let mut watcher = latest_only(runtime, "/test");
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                expect_nothing(runtime, &mut timer, &mut watcher).await;
            })
        }),
    ]);
}

fn send_pong(sender: &mut Sender<Pong<'static>>, value: i32) -> Result<(), SendError> {
    let mut builder = sender.make_builder();
    let mut pong = PongBuilder::new(builder.fbb());
    pong.add_value(value);
    let pong = pong.finish();
    builder.send(pong)
}

const COUNT: i32 = 100;

/// Sends pairs of a ping and a pong.  Which one is first alternates.
fn send_pairs() -> App {
    app(|runtime| {
        let mut pings = runtime.make_sender("/test").unwrap();
        let mut pongs = runtime.make_sender("/test").unwrap();
        let mut timer = runtime.add_timer();
        Box::pin(async move {
            for value in 0..COUNT {
                sleep(runtime, &mut timer, Duration::from_millis(1)).await;
                if value % 2 == 0 {
                    send_ping(&mut pings, value).unwrap();
                    send_pong(&mut pongs, value).unwrap();
                } else {
                    send_pong(&mut pongs, value).unwrap();
                    send_ping(&mut pings, value).unwrap();
                }
            }
        })
    })
}

fn expected_pairs() -> Vec<(&'static str, i32)> {
    (0..COUNT)
        .flat_map(|i| match i % 2 {
            0 => [("ping", i), ("pong", i)],
            _ => [("pong", i), ("ping", i)],
        })
        .collect()
}

/// Messages are handled in the order that they were sent, even when both have arrived.
pub fn events_in_order<B: Backend>() {
    run::<B>(vec![
        send_pairs(),
        app(|runtime| {
            let mut pings: Watcher<Ping> = runtime.make_watcher("/test").unwrap();
            let mut pongs: Watcher<Pong> = runtime.make_watcher("/test").unwrap();
            Box::pin(async move {
                let mut got = Vec::new();
                while got.len() < 2 * COUNT as usize {
                    // This picks the pong if both are ready.
                    futures::select_biased! {
                        pong = pongs.next() => got.push(("pong", pong.message().unwrap().value())),
                        ping = pings.next() => got.push(("ping", ping.message().unwrap().value())),
                    }
                }
                assert_eq!(got, expected_pairs());
            })
        }),
    ]);
}

/// Messages that arrive while the task waits for something else are also handled in order.
pub fn events_in_order_while_busy<B: Backend>() {
    run::<B>(vec![
        send_pairs(),
        app(|runtime| {
            let mut pings: Watcher<Ping> = runtime.make_watcher("/test").unwrap();
            let mut pongs: Watcher<Pong> = runtime.make_watcher("/test").unwrap();
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                let mut got = Vec::new();
                while got.len() < 2 * COUNT as usize {
                    // This picks a random one if both are ready.
                    futures::select! {
                        pong = pongs.next() => got.push(("pong", pong.message().unwrap().value())),
                        ping = pings.next() => got.push(("ping", ping.message().unwrap().value())),
                    }
                    if got.len() % 10 == 0 {
                        sleep(runtime, &mut timer, Duration::from_millis(8)).await;
                    }
                }
                assert_eq!(got, expected_pairs());
            })
        }),
    ]);
}

/// LatestOnly doesn't return the newest message before earlier messages on other channels.
pub fn latest_only_in_order<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut pings = runtime.make_sender("/test").unwrap();
            let mut pongs = runtime.make_sender("/test").unwrap();
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                for value in 0..COUNT {
                    sleep(runtime, &mut timer, Duration::from_millis(1)).await;
                    send_ping(&mut pings, 2 * value).unwrap();
                    send_pong(&mut pongs, value).unwrap();
                    send_ping(&mut pings, 2 * value + 1).unwrap();
                }
            })
        }),
        app(|runtime| {
            let mut pings = latest_only(runtime, "/test");
            let mut pongs: Watcher<Pong> = runtime.make_watcher("/test").unwrap();
            Box::pin(async move {
                // The next pong that hasn't been returned.
                let mut next_pong = 0;
                loop {
                    futures::select_biased! {
                        ping = pings.next() => {
                            let ping = ping.message().unwrap().value();
                            // This many pongs were sent before it.
                            assert_eq!(next_pong, (ping + 1) / 2, "Got ping {ping} out of order");
                            if ping == 2 * COUNT - 1 {
                                break;
                            }
                        }
                        pong = pongs.next() => {
                            assert_eq!(pong.message().unwrap().value(), next_pong);
                            next_pong += 1;
                        }
                    }
                }
            })
        }),
    ]);
}

/// A task can keep a future that isn't done, and wait for something else first.
pub fn unpolled_future_does_not_block_others<B: Backend>() {
    run::<B>(vec![
        send_pairs(),
        app(|runtime| {
            let mut pings: Watcher<Ping> = runtime.make_watcher("/test").unwrap();
            let mut pongs: Watcher<Pong> = runtime.make_watcher("/test").unwrap();
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                let mut ping = pings.next();
                assert!(futures::poll!(&mut ping).is_pending());
                for value in 0..10 {
                    assert_eq!(pongs.next().await.message().unwrap().value(), value);
                }
                sleep(runtime, &mut timer, Duration::from_millis(5)).await;
                assert_eq!(ping.await.message().unwrap().value(), 0);
            })
        }),
    ]);
}

/// The contract is one task per runtime, so the second spawn has to be loud about it.
pub fn double_spawn_panics<B: Backend>() {
    aos_test_init::test_init();
    B::run(
        &test_config(),
        vec![Box::new(|runtime, _exit_handle| {
            runtime.spawn(pending());
            runtime.spawn(pending());
        })],
    );
}
