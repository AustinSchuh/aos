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
    future::Future,
    path::Path,
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    time::Duration,
};

use aos_configuration::read_config_from;
use aos_configuration_fbs::aos::Configuration;
use aos_events_event_loop_runtime::{
    CallbackDeliveryStrategy, CppEventLoop as EventLoop, EventLoopHolder, EventLoopRuntime,
    EventLoopRuntimeHolder, ExitHandle, Fetcher, SendError, Sender, Timer, Watcher,
};
use aos_flatbuffers::NonSizePrefixedFlatbuffer;
use futures::{
    future::{pending, select, LocalBoxFuture},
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
    drop_count: u32,
    on_run_count: u32,
}

thread_local!(static GLOBAL_STATE: RefCell<GlobalState> = Default::default());

fn completed_test_count_internal() -> u32 {
    GLOBAL_STATE.with(|g| g.borrow().drop_count)
}

fn started_test_count_internal() -> u32 {
    GLOBAL_STATE.with(|g| g.borrow().on_run_count)
}

/// Makes an application that answers pings with pongs, with the untyped API.  Returns its task.
/// Nothing may send a ping until it runs.
pub fn raw_application<'a>(runtime: EventLoopRuntime<'a>) -> impl Future<Output = Never> + 'a {
    let ping_channel = runtime
        .get_raw_channel("/test", "aos.examples.Ping")
        .expect("Should have Ping channel");
    let mut ping_watcher = runtime.make_raw_watcher(ping_channel);
    let mut pong_sender = runtime.make_raw_sender(
        runtime
            .get_raw_channel("/test", "aos.examples.Pong")
            .expect("Should have Pong channel"),
    );
    let mut ping_fetcher = runtime.make_raw_fetcher(ping_channel);
    async move {
        runtime.on_run().borrow().await;
        GLOBAL_STATE.with(|g| g.borrow_mut().on_run_count += 1);

        assert!(!ping_fetcher.fetch(), "should not have message yet");
        assert!(!ping_fetcher.fetch_next(), "should not have message yet");
        let context = ping_fetcher.context();
        assert!(context.monotonic_event_time().is_min_time());
        assert!(context.data().is_none());

        loop {
            let context = ping_watcher.next().await;
            assert!(!context.monotonic_event_time().is_min_time());
            let ping = root_as_ping(context.data().expect("should have the data"))
                .expect("Ping should be valid");

            assert!(ping_fetcher.fetch(), "should have message now");
            assert!(!ping_fetcher.context().monotonic_event_time().is_min_time());

            let mut builder = pong_sender.make_builder();
            let mut pong = PongBuilder::new(builder.fbb());
            pong.add_value(ping.value());
            let pong = pong.finish();
            // SAFETY: We're sending the correct type here.
            unsafe { builder.send(pong) }.expect("send should succeed");
        }
    }
}

pub struct TestApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
}

impl TestApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            runtime.spawn(raw_application(runtime));
        });
        Self { _runtime: runtime }
    }
}

impl Drop for TestApplication {
    fn drop(&mut self) {
        GLOBAL_STATE.with(|g| g.borrow_mut().drop_count += 1);
    }
}

/// The same as [`raw_application()`], with the typed API.
pub fn typed_application<'a>(runtime: EventLoopRuntime<'a>) -> impl Future<Output = Never> + 'a {
    let mut ping_watcher: Watcher<Ping> = runtime.make_watcher("/test").unwrap();
    let mut pong_sender: Sender<Pong> = runtime.make_sender("/test").unwrap();
    let mut ping_fetcher: Fetcher<Ping> = runtime.make_fetcher("/test").unwrap();
    async move {
        runtime.on_run().borrow().await;
        GLOBAL_STATE.with(|g| g.borrow_mut().on_run_count += 1);

        assert!(!ping_fetcher.fetch(), "should not have message yet");
        assert!(!ping_fetcher.fetch_next(), "should not have message yet");
        let context = ping_fetcher.context();
        assert!(context.monotonic_event_time().is_min_time());
        assert!(context.message().is_none());

        loop {
            let context = ping_watcher.next().await;
            assert!(!context.monotonic_event_time().is_min_time());
            let ping = context.message().expect("should have the message");

            assert!(ping_fetcher.fetch(), "should have message now");
            assert!(!ping_fetcher.context().monotonic_event_time().is_min_time());

            let mut builder = pong_sender.make_builder();
            let mut pong = PongBuilder::new(builder.fbb());
            pong.add_value(ping.value());
            let pong = pong.finish();
            builder.send(pong).expect("send should succeed");
        }
    }
}

pub struct TypedTestApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
}

impl TypedTestApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            runtime.spawn(typed_application(runtime));
        });
        Self { _runtime: runtime }
    }
}

impl Drop for TypedTestApplication {
    fn drop(&mut self) {
        GLOBAL_STATE.with(|g| g.borrow_mut().drop_count += 1);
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
    Box::into_raw(Box::new(TestApplication::new(CppEventLoopHolder(
        event_loop,
    ))))
}

#[no_mangle]
pub unsafe extern "C" fn test_application_destroy(app: *mut TestApplication) {
    let _ = Box::from_raw(app);
}

#[no_mangle]
pub unsafe extern "C" fn make_typed_test_application_raw(
    event_loop: *mut EventLoop,
) -> *mut TypedTestApplication {
    Box::into_raw(Box::new(TypedTestApplication::new(CppEventLoopHolder(
        event_loop,
    ))))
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

/// Something that runs [`EventLoopRuntime`] applications.  Each one runs the tests that
/// [`event_loop_runtime_tests!`] lists.
pub trait Backend {
    /// Makes an event loop for each of `setups`, and runs all of them until they exit.  A
    /// simulation can stop as soon as one exits.
    ///
    /// Each one is set up in order, before any of the event loops runs its task.  The last one runs
    /// on the calling thread.
    fn run(config: &Config, setups: Vec<Setup>);
}

/// Runs each of `setups` on its own thread, with its own event loop in shared memory.  This
/// implements [`Backend::run()`] for real event loops.
///
/// `run_one` makes one event loop, and runs the application on it until it exits.
pub fn run_on_threads(
    config: &Config,
    mut setups: Vec<Setup>,
    run_one: impl Fn(&Config, Setup) + Sync,
) {
    let _lock = empty_shared_memory();
    let last = setups.pop().expect("There has to be an application");
    std::thread::scope(|scope| {
        for setup in setups {
            scope.spawn(|| run_one(config, setup));
        }
        run_one(config, last);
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

/// Runs `apps`, each on its own event loop, until the task of the last one finishes.  They are set
/// up in order.  Then the tasks start, and the last one starts after the others.
fn run<B: Backend>(apps: Vec<App>) {
    aos_test_init::test_init();
    let config = test_config();
    let count = apps.len();
    // How many applications have been set up.
    let set_up = Arc::new((Mutex::new(0), Condvar::new()));
    // How many applications other than the last one have started their tasks.
    let started = Arc::new(AtomicUsize::new(0));
    let finished = Arc::new(AtomicBool::new(false));
    let setups = apps
        .into_iter()
        .enumerate()
        .map(|(i, app)| {
            let (set_up, started, finished) = (set_up.clone(), started.clone(), finished.clone());
            let setup: Setup = Box::new(move |runtime, exit| {
                let (lock, changed) = &*set_up;
                drop(changed.wait_while(lock.lock().unwrap(), |n| *n != i));
                let last = i + 1 == count;
                let task = app(runtime);
                let mut timer = runtime.add_timer();
                // The last application sends on /stop once it's done, and the others watch it.
                let mut stop_sender: Option<Sender<Ping>> =
                    last.then(|| runtime.make_sender("/stop").unwrap());
                let mut stop: Option<Watcher<Ping>> =
                    (!last).then(|| runtime.make_watcher("/stop").unwrap());
                *lock.lock().unwrap() += 1;
                changed.notify_all();

                runtime.spawn(async move {
                    (&runtime.on_run()).await;
                    // Don't send anything until everyone has made their watchers.
                    let (lock, changed) = &*set_up;
                    drop(changed.wait_while(lock.lock().unwrap(), |n| *n != count));
                    if let Some(sender) = &mut stop_sender {
                        while started.load(Ordering::SeqCst) + 1 < count {
                            sleep(runtime, &mut timer, Duration::from_millis(1)).await;
                        }
                        task.await;
                        finished.store(true, Ordering::SeqCst);
                        send(sender, 0).unwrap();
                    } else if let Some(stop) = &mut stop {
                        // Keep watching after the task finishes.
                        let mut task = task.then(|()| pending::<()>()).boxed_local();
                        assert!(futures::poll!(&mut task).is_pending());
                        started.fetch_add(1, Ordering::SeqCst);
                        select(task, stop.next().map(|_| ()).boxed_local()).await;
                    }
                    exit.exit().await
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

fn send(sender: &mut Sender<Ping<'static>>, value: i32) -> Result<(), SendError> {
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
                raw_application_once,
                raw_application_twice,
                typed_application_twice,
                panic_immediately,
                panic_on_run,
                drops_objects_while_running,
                sends_finished_message,
                latest_only_skips_to_the_newest,
                latest_only_survives_falling_behind,
                latest_only_ignores_old_messages,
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
            Box::pin(async move { send(&mut sender, VALUE).expect("send should succeed") })
        }),
        app(|runtime| {
            let mut watcher: Watcher<Ping> = runtime
                .make_watcher("/test")
                .expect("Can't create `Ping` watcher");
            Box::pin(async move {
                assert_eq!(watcher.next().await.message().unwrap().value(), VALUE);
            })
        }),
    ]);
}

/// Sends a ping to `application`, and checks its answer.
fn test_application<B: Backend>(value: i32, application: App) {
    run::<B>(vec![
        application,
        app(move |runtime| {
            let mut ping_sender = runtime.make_sender("/test").unwrap();
            let mut pong_fetcher: Fetcher<Pong> = runtime.make_fetcher("/test").unwrap();
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                assert!(!pong_fetcher.fetch());
                send(&mut ping_sender, value).unwrap();
                while !pong_fetcher.fetch() {
                    sleep(runtime, &mut timer, Duration::from_millis(1)).await;
                }
                assert_eq!(pong_fetcher.context().message().unwrap().value(), value);
            })
        }),
    ]);
}

fn raw() -> App {
    app(|runtime| raw_application(runtime).map(|_| ()).boxed_local())
}

fn typed() -> App {
    app(|runtime| typed_application(runtime).map(|_| ()).boxed_local())
}

pub fn raw_application_once<B: Backend>() {
    test_application::<B>(649, raw());
}

pub fn raw_application_twice<B: Backend>() {
    test_application::<B>(649, raw());
    test_application::<B>(254, raw());
}

pub fn typed_application_twice<B: Backend>() {
    test_application::<B>(649, typed());
    test_application::<B>(254, typed());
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
    expect_death::<B>(Box::new(|runtime, _exit| {
        runtime.spawn(panic_application())
    }));
}

pub fn panic_on_run<B: Backend>() {
    expect_death::<B>(Box::new(|runtime, _exit| {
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
                send(&mut sender, 1).unwrap();
                send(&mut sender, 2).unwrap();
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

/// LatestOnly returns the newest message, and skips the ones before it.
pub fn latest_only_skips_to_the_newest<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime.make_sender("/test").unwrap();
            Box::pin(async move {
                for value in 1..=5 {
                    send(&mut sender, value).unwrap();
                }
            })
        }),
        app(|runtime| {
            let mut watcher = latest_only(runtime, "/test");
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                sleep(runtime, &mut timer, Duration::from_millis(50)).await;
                assert_eq!(watcher.next().await.message().unwrap().value(), 5);
                assert!(watcher.next().now_or_never().is_none());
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
                    send(&mut sender, value).unwrap();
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

/// LatestOnly doesn't return a message from before the watcher was made.
pub fn latest_only_ignores_old_messages<B: Backend>() {
    run::<B>(vec![
        app(|runtime| {
            let mut sender = runtime.make_sender("/test").unwrap();
            send(&mut sender, 1).unwrap();
            Box::pin(pending())
        }),
        app(|runtime| {
            let mut watcher = latest_only(runtime, "/test");
            let mut timer = runtime.add_timer();
            Box::pin(async move {
                sleep(runtime, &mut timer, Duration::from_millis(20)).await;
                assert!(watcher.next().now_or_never().is_none());
            })
        }),
    ]);
}

/// The contract is one task per runtime, so the second spawn has to be loud about it.
pub fn double_spawn_panics<B: Backend>() {
    aos_test_init::test_init();
    B::run(
        &test_config(),
        vec![Box::new(|runtime, _exit| {
            runtime.spawn(pending());
            runtime.spawn(pending());
        })],
    );
}
