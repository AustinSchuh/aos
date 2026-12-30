//! These test helpers live in their own crate because they are the Rust half of a C++ test:
//! event_loop_runtime_test.cc links against the `extern "C"` symbols below, so they have to be a
//! testonly library C++ can depend on rather than `#[cfg(test)]` code inside the runtime crate.

use std::{borrow::Borrow, cell::RefCell};

use aos_events_event_loop_runtime::{
    CppEventLoop as EventLoop, EventLoopHolder, EventLoopRuntimeHolder, Fetcher, RawFetcher,
};
use ping_rust_fbs::aos::examples::{root_as_ping, Ping};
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

pub struct PanicApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
}

impl PanicApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            runtime.spawn(async move {
                panic!("Test Rust panic");
            });
        });

        Self { _runtime: runtime }
    }
}

pub struct PanicOnRunApplication {
    _runtime: EventLoopRuntimeHolder<CppEventLoopHolder>,
}

impl PanicOnRunApplication {
    fn new(event_loop: CppEventLoopHolder) -> Self {
        let runtime = EventLoopRuntimeHolder::new(event_loop, |runtime| {
            let on_run = runtime.on_run();
            runtime.spawn(async move {
                on_run.borrow().await;
                panic!("Test Rust panic");
            });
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    use aos_configuration::read_config_from;
    use aos_events_event_loop_runtime::{Sender, Watcher};
    use aos_events_shm_event_loop::ShmEventLoop;
    use aos_events_simulated_event_loop::SimulatedEventLoopFactory;
    use aos_test_init::test_init;
    use aos_testing_path::artifact_path;
    use futures::future::pending;
    use ping_rust_fbs::aos::examples as ping;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Barrier;

    /// Tests basic functionality with 2 threads operating their own event loops.
    #[test]
    fn smoke_test() {
        test_init();

        let config = read_config_from(&artifact_path(Path::new(
            "aos/testing/ping_pong/pingpong_config.json",
        )))
        .unwrap();

        const VALUE: i32 = 3132;
        let barrier = Barrier::new(2);
        let count = AtomicUsize::new(0);

        std::thread::scope(|s| {
            let config = &config;
            let barrier = &barrier;
            let count = &count;
            s.spawn(move || {
                let mut event_loop = ShmEventLoop::new(config);
                let exit_handle = event_loop.make_exit_handle();
                event_loop.run_with(|runtime| {
                    runtime.spawn(async move {
                        let mut watcher: Watcher<ping::Ping> = runtime
                            .make_watcher("/test")
                            .expect("Can't create `Ping` watcher");
                        let mut fetcher: Fetcher<ping::Ping> = runtime
                            .make_fetcher("/test")
                            .expect("Can't create `Ping` fetcher");
                        assert!(!fetcher.fetch(), "should not have message yet");
                        runtime.on_run().borrow().await;
                        barrier.wait();
                        let ping = watcher.next().await;
                        assert_eq!(ping.message().unwrap().value(), VALUE);
                        assert!(fetcher.fetch(), "should have message now");
                        assert_eq!(fetcher.context().message().unwrap().value(), VALUE);
                        count.fetch_add(1, Ordering::Relaxed);
                        exit_handle.exit().await
                    });
                });
            });
            s.spawn(move || {
                let mut event_loop = ShmEventLoop::new(config);
                let exit_handle = event_loop.make_exit_handle();
                event_loop.run_with(|runtime| {
                    runtime.spawn(async move {
                        let mut sender: Sender<ping::Ping> = runtime
                            .make_sender("/test")
                            .expect("Can't create `Ping` sender");
                        runtime.on_run().borrow().await;
                        // Give the waiting thread a chance to start.
                        barrier.wait();
                        let mut sender = sender.make_builder();
                        let mut ping = ping::PingBuilder::new(sender.fbb());
                        ping.add_value(VALUE);
                        let ping = ping.finish();
                        sender.send(ping).expect("send should succeed");
                        count.fetch_add(1, Ordering::Relaxed);
                        exit_handle.exit().await
                    });
                });
            });
        });

        assert_eq!(count.into_inner(), 2, "Not all event loops ran.");
    }

    // Spawning twice used to overwrite the first task, dropping that future and
    // everything it had registered without a word.  The contract is one task
    // per runtime, so the second spawn has to be loud about it.
    #[test]
    #[should_panic(expected = "Only one task may be spawned per EventLoopRuntime")]
    fn double_spawn_panics() {
        test_init();
        let config = read_config_from(&artifact_path(Path::new(
            "aos/testing/ping_pong/multinode_pingpong_test_combined_config.json",
        )))
        .unwrap();
        let mut event_loop_factory = SimulatedEventLoopFactory::new(&config);

        let _runtime = event_loop_factory.make_runtime("runtime", "pi1", |runtime| {
            runtime.spawn(async move { pending().await });
            runtime.spawn(async move { pending().await });
        });
    }
}
