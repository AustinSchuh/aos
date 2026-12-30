#![warn(unsafe_op_in_unsafe_fn)]

//! This module provides a Rust async runtime on top of the C++ `aos::EventLoop` interface.
//!
//! # Rust async with `aos::EventLoop`
//!
//! The async runtimes we create are not general-purpose. They may only await the objects provided
//! by this module. Awaiting anything else will hang, until it is woken which will panic. Also,
//! doing any long-running task (besides await) will block the C++ EventLoop thread, which is
//! usually bad.
//!
//! ## Multiple tasks
//!
//! This runtime only supports a single task (aka a single [`Future`]) at a time. For many use
//! cases, this is sufficient. If you want more than that, one of these may be appropriate:
//!
//! 1. If you have a small number of tasks determined at compile time, [`futures::join`] can await
//!    them all simultaneously.
//! 2. [`futures::stream::FuturesUnordered`] can wait on a variable number of futures. It also
//!    supports adding them at runtime. Consider something like
//!    `FuturesUnordered<Pin<Box<dyn Future<Output = ()>>>` if you want a generic "container of any
//!    future".
//! 3. Multiple applications are better suited to multiple `EventLoopRuntime`s, on separate
//!    `aos::EventLoop`s. Otherwise they can't send messages to each other, among other
//!    restrictions. <https://github.com/frc971/971-Robot-Code/issues/12> covers creating an adapter
//!    that provides multiple `EventLoop`s on top of a single underlying implementation.
//!
//! ## Design
//!
//! The design of this is tricky. This is a complicated API interface between C++ and Rust. The big
//! considerations in arriving at this design include:
//!   * `EventLoop` implementations alias the objects they're returning from C++, which means
//!     creating Rust unique references to them is unsound. Everything from C++ is held as a raw
//!     pointer or a shared reference for that reason, never `&mut`.
//!   * The C API in `aos/events/event_loop_c.h` only deals in pointers and plain data, so the
//!     ergonomic C++ types don't cross the boundary at all. That and the previous point mean we
//!     wrap all of the C++ objects specifically for this class.
//!   * Rust's lifetimes are only flexible enough to track everything with a single big lifetime.
//!     All the callbacks can store references to things tied to the event loop's lifetime, but no
//!     other lifetimes.
//!   * We can't use [`futures::stream::Stream`] and all of its nice [`futures::stream::StreamExt`]
//!     helpers for watchers because we need lifetime-generic `Item` types. Effectively we're making
//!     a lending stream. This is very close to lending iterators, which is one of the motivating
//!     examples for generic associated types (<https://github.com/rust-lang/rust/issues/44265>).

use std::{
    cell::{Cell, RefCell},
    fmt,
    future::Future,
    io::{PipeReader, PipeWriter, Read, Write},
    marker::PhantomData,
    ops::{Add, Deref, DerefMut},
    os::raw::{c_char, c_void},
    pin::Pin,
    rc::{Rc, Weak},
    sync::{
        atomic::{AtomicUsize, Ordering},
        Arc, Mutex,
    },
    task::{Poll, Waker},
    time::Duration,
};

use flatbuffers::{root_unchecked, FlatBufferBuilder, Follow, FollowWith, FullyQualifiedName};
use futures::{future::pending, future::FusedFuture, never::Never};
use thiserror::Error;
use uuid::Uuid;

pub use aos_configuration::{Channel, Configuration, Node};
use aos_configuration::{ChannelLookupError, ConfigurationExt};
pub use aos_uuid::UUID;

use aos_events_event_loop_c::{
    aos_configuration_channel_name, aos_configuration_channel_type,
    aos_configuration_node_has_name, aos_configuration_queue_size,
    aos_const_raw_sender_error_invalid_redzone, aos_const_raw_sender_error_messages_sent_too_fast,
    aos_const_raw_sender_error_ok, aos_const_realtime_policy_no_mode,
    aos_const_realtime_policy_realtime_mode_deny_malloc, aos_const_scheduling_policy_fifo,
    aos_const_scheduling_policy_other, aos_error_code, aos_error_destroy, aos_event_loop_add_timer,
    aos_event_loop_configuration, aos_event_loop_get_name, aos_event_loop_is_running,
    aos_event_loop_make_fetcher, aos_event_loop_make_no_arg_watcher, aos_event_loop_make_sender,
    aos_event_loop_monotonic_now, aos_event_loop_node, aos_event_loop_on_run,
    aos_event_loop_realtime_now, aos_event_loop_set_runtime_realtime_priority,
    aos_exit_handle_destroy, aos_exit_handle_exit, aos_fetcher_context, aos_fetcher_destroy,
    aos_fetcher_fetch, aos_fetcher_fetch_next, aos_sender_data, aos_sender_destroy,
    aos_sender_send, aos_sender_send_copy, aos_sender_size, aos_timer_get_name,
    aos_timer_handler_disable, aos_timer_handler_is_disabled, aos_timer_handler_schedule,
    aos_timer_set_name,
};
pub use aos_events_event_loop_c::{
    aos_context_t, aos_error_t, aos_event_loop_t, aos_exit_handle_t, aos_fetcher_t, aos_sender_t,
    aos_timer_handler_t,
};

pub struct CppEventLoop {
    _private: [u8; 0],
}

unsafe impl cxx::ExternType for CppEventLoop {
    type Id = cxx::type_id!("aos::EventLoop");
    type Kind = cxx::kind::Opaque;
}

/// A marker type which is invariant with respect to the given lifetime.
///
/// When interacting with functions that take and return things with a given lifetime, the lifetime
/// becomes invariant. Because we don't store these functions as Rust types, we need a type like
/// this to tell the Rust compiler that it can't substitute a shorter _or_ longer lifetime.
pub type InvariantLifetime<'a> = PhantomData<fn(&'a ()) -> &'a ()>;

/// An application's task.
pub type TaskFuture = Pin<Box<dyn Future<Output = Never>>>;

/// Something that AOS calls a callback for, which is a timer or a watcher's channel.
///
/// The callback shares this with the [`Timer`] or [`RawWatcher`].
struct EventSource {
    executor_state: *const ExecutorState,
    /// When AOS called the callback for the oldest event that the future hasn't returned yet.  This
    /// is from [`ExecutorState::next_order`].
    ready: Cell<Option<u64>>,
    /// Whether there is a future that has returned [`Poll::Pending`], and still exists.
    waiting: Cell<bool>,
    /// Whether the future didn't get polled the last time that it was its turn.
    skipped: Cell<bool>,
    /// Wakes whatever polls the future.
    waker: RefCell<Option<Waker>>,
}

impl EventSource {
    fn new(executor_state: &ExecutorState) -> Rc<Self> {
        let source = Rc::new(Self {
            executor_state,
            ready: Cell::new(None),
            waiting: Cell::new(false),
            skipped: Cell::new(false),
            waker: RefCell::new(None),
        });
        executor_state.sources.borrow_mut().push(source.clone());
        source
    }

    /// Handles a callback from AOS.
    ///
    /// # Safety
    ///
    /// The executor's state must still be live.
    unsafe fn on_event(&self, order: u64) {
        if self.ready.get().is_none() {
            self.ready.set(Some(order));
        }
        // SAFETY: As the caller promises.
        unsafe { &*self.executor_state }.on_event();
    }

    /// The future was dropped, or is done.
    fn stop_waiting(&self) {
        self.waiting.set(false);
        self.waker.take();
    }
}

/// The state shared between a [`RawWatcher`] and the C callback it registers.
struct WatcherState {
    source: Rc<EventSource>,
    /// The queue indices of the first and latest messages that AOS has called the callback for.
    delivered: Cell<Option<(u32, u32)>>,
    /// When AOS called the callback for each message that is still in the queue.  A message is at
    /// its queue index, modulo the size.
    order: Box<[Cell<u64>]>,
}

/// The state of an application's task.  Backends make this, and applications don't use it.
pub struct ExecutorState {
    pub task: RefCell<Option<TaskFuture>>,
    pub is_running: Cell<bool>,
    /// What is waiting for the event loop to start.
    waiting: RefCell<Vec<Waker>>,
    sources: RefCell<Vec<Rc<EventSource>>>,
    /// AOS can call a watcher's callback after the [`RawWatcher`] is dropped, so keep these.
    watchers: RefCell<Vec<Rc<WatcherState>>>,
    /// Counts the callbacks from AOS.
    events: Cell<u64>,
    /// The only source whose future can finish now.  Null if there isn't one.
    turn: Cell<*const EventSource>,
    /// Whether another executor also polls the task, through an [`ApplicationTask`].
    handed_over: Cell<bool>,
    /// Whether [`ExecutorState::hand_over`] has wrapped the task.
    wrapped: Cell<bool>,
    /// What wakes the [`ApplicationTask`], once the other executor has polled it.
    task_waker: RefCell<Option<Waker>>,
    /// Whether something is polling the task right now.
    polling: Cell<bool>,
    /// Null until there is an [`EventLoopRuntime`].
    event_loop: Cell<*mut aos_event_loop_t>,
    /// Fetchers and senders that were dropped while the event loop was running.  AOS can't destroy
    /// them until it stops.
    dropped: RefCell<Vec<Dropped>>,
}

enum Dropped {
    Fetcher(*mut aos_fetcher_t),
    Sender(*mut aos_sender_t),
}

impl Dropped {
    /// # Safety
    ///
    /// The event loop must not be running, or destroyed yet.
    unsafe fn destroy(self) {
        // SAFETY: As the caller promises.
        unsafe {
            match self {
                Dropped::Fetcher(fetcher) => aos_fetcher_destroy(fetcher),
                Dropped::Sender(sender) => aos_sender_destroy(sender),
            }
        }
    }
}

impl ExecutorState {
    /// Destroys the task, and everything it made.  For a backend to call once the event loop has
    /// stopped, if the event loop could be destroyed before this is.
    pub fn finish(&self) {
        // The task's fetchers and senders use this when they are dropped, so do that first.
        self.task.borrow_mut().take();
        for dropped in self.dropped.take() {
            // SAFETY: The event loop is still live, and has stopped.
            unsafe { dropped.destroy() };
        }
        // Let the ApplicationTask finish.
        if let Some(waker) = self.task_waker.take() {
            waker.wake();
        }
    }
}

impl Drop for ExecutorState {
    fn drop(&mut self) {
        self.finish();
    }
}

impl Default for ExecutorState {
    fn default() -> Self {
        Self::new()
    }
}

impl ExecutorState {
    pub fn new() -> Self {
        Self {
            task: RefCell::new(None),
            is_running: Cell::new(false),
            waiting: RefCell::new(Vec::new()),
            sources: RefCell::new(Vec::new()),
            watchers: RefCell::new(Vec::new()),
            events: Cell::new(0),
            turn: Cell::new(std::ptr::null()),
            handed_over: Cell::new(false),
            wrapped: Cell::new(false),
            task_waker: RefCell::new(None),
            polling: Cell::new(false),
            event_loop: Cell::new(std::ptr::null_mut()),
            dropped: RefCell::new(Vec::new()),
        }
    }

    /// Destroys a fetcher or sender now if it can, or once the event loop stops.
    fn destroy(&self, dropped: Dropped) {
        // SAFETY: The event loop outlives its fetchers and senders.
        unsafe {
            if aos_event_loop_is_running(self.event_loop.get()) {
                self.dropped.borrow_mut().push(dropped);
            } else {
                dropped.destroy();
            }
        }
    }

    /// Returns the position of a new callback in the order that AOS calls them.
    fn next_order(&self) -> u64 {
        self.events.set(self.events.get() + 1);
        self.events.get()
    }

    /// Handles an AOS event, which is a message, a timer, or the event loop starting.
    ///
    /// This always polls the task before it returns, so the application handles the event inside of
    /// the AOS callback, unless it is busy with something else.
    fn on_event(&self) {
        match self.task_waker.borrow().clone() {
            Some(waker) => self.poll_events(&mut std::task::Context::from_waker(&waker)),
            None => self.poll_events(&mut std::task::Context::from_waker(Waker::noop())),
        }
    }

    /// Polls the task, until it isn't waiting for any more events that AOS has called the callbacks
    /// for.
    ///
    /// Only one timer or watcher can finish waiting in each poll.  If the task was busy with
    /// something else during earlier callbacks, there can be more events that it is waiting for.
    /// They get their turns in the order that AOS called the callbacks.  So, `select!` never has two
    /// of them to choose from.
    fn poll_events(&self, cx: &mut std::task::Context) {
        let task_waker = cx.waker().clone();
        let wake = |waker: &Waker| {
            // Things like FuturesUnordered only poll the futures that were woken.  The task itself
            // is about to be polled, so it doesn't have to be.
            if !task_waker.will_wake(waker) {
                waker.wake_by_ref();
            }
        };
        if self.is_running.get() {
            self.waiting
                .borrow_mut()
                .drain(..)
                .for_each(|waker| wake(&waker));
        }
        let mut next = self.next_source();
        loop {
            if let Some(source) = &next {
                // Polling the future clears this.
                source.skipped.set(true);
                self.turn.set(Rc::as_ptr(source));
                if let Some(waker) = &*source.waker.borrow() {
                    wake(waker);
                }
            }
            self.poll_with(cx);
            self.turn.set(std::ptr::null());
            next = self.next_source();
            if next.is_none() {
                break;
            }
        }
    }

    /// Returns the source with the oldest event that a future is waiting for.
    ///
    /// A task can keep a future without polling it, like the one that `futures::future::select()`
    /// returns.  That one doesn't hold up the others.
    // TODO(austin): Use a heap, like aos::EventLoop does for its events.  This checks every source.
    fn next_source(&self) -> Option<Rc<EventSource>> {
        self.sources
            .borrow()
            .iter()
            .filter(|source| {
                source.waiting.get() && !source.skipped.get() && source.ready.get().is_some()
            })
            .min_by_key(|source| source.ready.get())
            .cloned()
    }

    /// Polls the future for `source`, which has set [`EventSource::ready`].  Returns whether the
    /// future is done.
    ///
    /// # Panics
    ///
    /// Panics if this isn't polled as part of the application's task.  AOS callbacks can't poll
    /// anything else.
    fn poll_source(&self, source: &EventSource, cx: &std::task::Context) -> bool {
        self.check_polling();
        source.skipped.set(false);
        if source.ready.get().is_some() && std::ptr::eq(self.turn.get(), source) {
            self.turn.set(std::ptr::null());
            source.ready.set(None);
            source.stop_waiting();
            return true;
        }
        source.waiting.set(true);
        let mut waker = source.waker.borrow_mut();
        if !waker
            .as_ref()
            .is_some_and(|waker| waker.will_wake(cx.waker()))
        {
            *waker = Some(cx.waker().clone());
        }
        false
    }

    fn check_polling(&self) {
        assert!(
            self.polling.get(),
            "Only the application's own tasks can wait for AOS"
        );
    }

    /// Lets another executor, like tokio, also poll the task until the result is dropped.  This is
    /// for backends, before the event loop runs.
    ///
    /// AOS events still poll the task inside of their callbacks.  The other executor polls it when
    /// something else wakes it, like a socket.  That is outside of any AOS callback, like a C++
    /// `Aio::OnReadable()` callback.  The task can get messages there too, if AOS called their
    /// callbacks while it was busy.
    ///
    /// The first time, this replaces the task with `wrap(task)`.  The wrapper can hold what the
    /// executor needs for as long as the task exists, and add more for AOS callbacks to poll.
    ///
    /// Returns `None` if another executor already has the task.
    pub fn hand_over(
        self: &Rc<Self>,
        wrap: impl FnOnce(TaskFuture) -> TaskFuture,
    ) -> Option<ApplicationTask> {
        if self.handed_over.replace(true) {
            return None;
        }
        if !self.wrapped.replace(true) {
            let task = self.task.take();
            self.task.replace(task.map(wrap));
        }
        Some(ApplicationTask(Rc::downgrade(self)))
    }

    /// Polls the task once, before there are any events.
    fn poll(&self) {
        self.poll_with(&mut std::task::Context::from_waker(Waker::noop()));
    }

    fn poll_with(&self, cx: &mut std::task::Context) {
        if let Some(ref mut task) = *self.task.borrow_mut() {
            self.polling.set(true);
            let _ = task.as_mut().poll(cx);
            self.polling.set(false);
        }
    }
}

/// An application's task, for another executor to poll.  It finishes once the application is
/// destroyed.
pub struct ApplicationTask(Weak<ExecutorState>);

impl Future for ApplicationTask {
    type Output = ();
    fn poll(self: Pin<&mut Self>, cx: &mut std::task::Context) -> Poll<()> {
        let Some(state) = self.0.upgrade() else {
            return Poll::Ready(());
        };
        state.task_waker.replace(Some(cx.waker().clone()));
        abort_on_panic(|| state.poll_events(cx));
        Poll::Pending
    }
}

impl Drop for ApplicationTask {
    fn drop(&mut self) {
        if let Some(state) = self.0.upgrade() {
            state.handed_over.set(false);
            state.task_waker.take();
        }
    }
}

/// Every application that an [`EventLoopRuntimeHolder`] owns, in the order they were made.
///
/// This is how a simulation's run finds the application on each event loop, because C++ only knows
/// about the event loops.
static APPLICATIONS: Mutex<Vec<ListedApplication>> = Mutex::new(Vec::new());

struct ListedApplication {
    event_loop: *mut aos_event_loop_t,
    state: Weak<ExecutorState>,
}

// SAFETY: Only the application's own thread adds, uses or removes `state`.  Other threads only
// compare `event_loop`.
unsafe impl Send for ListedApplication {}

/// Returns the application on `event_loop`, if there is one.  This is for backends.
///
/// # Safety
///
/// `event_loop` must be live, and on this thread.
pub unsafe fn application_on(event_loop: *mut aos_event_loop_t) -> Option<Rc<ExecutorState>> {
    APPLICATIONS
        .lock()
        .unwrap()
        .iter()
        .find(|application| application.event_loop == event_loop)
        .and_then(|application| application.state.upgrade())
}

/// Polls the task, aborting instead of unwinding if it panics.
///
/// The callbacks C++ invokes are all `extern "C"`, which already aborts on an escaping panic
/// without any help from us. This is for the one poll which happens inline in
/// [`EventLoopRuntime::spawn`], where there is Rust (and potentially C++) up the stack which is
/// not prepared for an unwind.
fn poll_and_catch_panic(state: &ExecutorState) {
    abort_on_panic(|| state.poll());
}

/// Runs `fun`, and aborts if it panics.
fn abort_on_panic(fun: impl FnOnce()) {
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(fun));
    if res.is_err() {
        eprintln!("Rust panic, aborting");
        std::process::abort();
    }
}

/// Destroys `error`, panicking if it isn't null.
///
/// The C API's `non_fatal` entry points hand back an `aos_error_t *` rather than dying in C++, so
/// that each language runtime gets to decide how to report the failure. Rust's answer is a panic,
/// which we can turn into a `Result` here if somebody ever wants to handle these.
///
/// # Safety
///
/// `error` must be null, or a pointer to an error which nothing else will destroy.
pub unsafe fn check_error(error: *mut aos_error_t) {
    if error.is_null() {
        return;
    }
    // SAFETY: We just checked it's non-null, and our caller promises we own it.
    let code = unsafe {
        let code = aos_error_code(error);
        aos_error_destroy(error);
        code
    };
    panic!("aos returned an error with exit code {code}");
}

/// An abstraction for objects which hold an `aos::EventLoop` from Rust code.
///
/// If you have an `aos::EventLoop` provided from C++ code, don't use this, just call
/// [`EventLoopRuntime::new`] directly.
///
/// # Safety
///
/// Objects implementing this trait must guarantee that the underlying event loop (as returned
/// from [`EventLoopHolder::as_raw`]), must be valid for as long as this object is. One way to do
/// this may be by managing ownership of the event loop with Rust's ownership semantics. However,
/// this is not strictly necessary.
///
/// This also implies semantics similar to `Pin<&mut CppEventLoop>` for the underlying object.
/// Implementations of this trait must guarantee that the underlying object must not be moved while
/// this object exists.
pub unsafe trait EventLoopHolder {
    /// Returns the raw C++ pointer of the underlying event loop.
    ///
    /// Caller can only assume this pointer is valid while `self` is still alive.
    fn as_raw(&self) -> *const CppEventLoop;
}

/// Owns an [`EventLoopRuntime`] and its underlying `aos::EventLoop`, with safe management of the
/// associated Rust lifetimes.
pub struct EventLoopRuntimeHolder<T: EventLoopHolder> {
    // NOTE: `runtime` must get dropped first, so we declare it before the event_loop:
    // https://doc.rust-lang.org/reference/destructors.html
    runtime: Option<Rc<ExecutorState>>,
    _event_loop: T,
}

impl<T: EventLoopHolder> EventLoopRuntimeHolder<T> {
    /// Creates a new [`EventLoopRuntime`] and runs an initialization function on it. This is a
    /// safe wrapper around [`EventLoopRuntime::new`] (although see [`EventLoopHolder`]'s safety
    /// requirements, part of them are just delegated there).
    ///
    /// If you have an `aos::EventLoop` provided from C++ code, don't use this, just call
    /// [`EventLoopRuntime::new`] directly.
    ///
    /// All setup of the runtime must be performed with `fun`, which is called before this function
    /// returns. `fun` may create further objects to use in async functions via [`EventLoopRuntime::spawn`]
    /// etc, but it is the only place to set things up before the EventLoop is run.
    ///
    /// `fun` cannot capture things outside of the event loop, because the event loop might outlive
    /// them:
    /// ```compile_fail
    /// # use aos_events_event_loop_runtime::*;
    /// # fn bad(event_loop: impl EventLoopHolder) {
    /// let mut x = 0;
    /// EventLoopRuntimeHolder::new(event_loop, |runtime| {
    ///     runtime.spawn(async {
    ///         x = 1;
    ///         loop {}
    ///     });
    /// });
    /// # }
    /// ```
    ///
    /// But it can capture `'event_loop` references:
    /// ```no_run
    /// # use aos_events_event_loop_runtime::*;
    /// # use aos_configuration::ChannelExt;
    /// # fn good(event_loop: impl EventLoopHolder) {
    /// EventLoopRuntimeHolder::new(event_loop, |runtime| {
    ///     let channel = runtime.get_raw_channel("/test", "aos.examples.Ping").unwrap();
    ///     runtime.spawn(async {
    ///         loop {
    ///             eprintln!("{:?}", channel.type_());
    ///         }
    ///     });
    /// });
    /// # }
    /// ```
    pub fn new<F>(event_loop: T, fun: F) -> Self
    where
        F: for<'event_loop> FnOnce(EventLoopRuntime<'event_loop>),
    {
        let event_loop_ptr = event_loop.as_raw() as *mut aos_event_loop_t;
        let state = Rc::new(ExecutorState::new());
        // SAFETY: The event loop pointer produced by as_raw must be valid, and both it and `state`
        // get dropped after the runtime (see
        // https://doc.rust-lang.org/reference/destructors.html).
        unsafe { EventLoopRuntime::with(event_loop_ptr, &state, fun) };
        APPLICATIONS.lock().unwrap().push(ListedApplication {
            event_loop: event_loop_ptr,
            state: Rc::downgrade(&state),
        });
        Self {
            runtime: Some(state),
            _event_loop: event_loop,
        }
    }
}

impl<T: EventLoopHolder> Drop for EventLoopRuntimeHolder<T> {
    fn drop(&mut self) {
        let event_loop = self._event_loop.as_raw() as *mut aos_event_loop_t;
        APPLICATIONS
            .lock()
            .unwrap()
            .retain(|application| application.event_loop != event_loop);
        self.runtime.take();
    }
}

/// Manages the Rust interface to a *single* `aos::EventLoop`.
///
/// This is intended to be used by a single application.
#[derive(Clone, Copy)]
pub struct EventLoopRuntime<'event_loop> {
    event_loop: *mut aos_event_loop_t,
    state: &'event_loop ExecutorState,
    // See documentation of [`new`] for details.
    _lifetime: InvariantLifetime<'event_loop>,
}

impl<'event_loop> EventLoopRuntime<'event_loop> {
    /// Creates a new runtime for the underlying event loop.
    ///
    /// Consider using [`EventLoopRuntimeHolder::new`] instead, if you're working with an
    /// `aos::EventLoop` owned (indirectly) by Rust code or using [`EventLoopRuntime::with`] as a
    /// safe alternative.
    ///
    /// One common pattern is wrapping the lifetime behind a higher-rank trait bound (such as
    /// [`FnOnce`]). This would constraint the lifetime to `'static` and objects with `'event_loop`
    /// returned by this runtime.
    ///
    /// Call [`EventLoopRuntime::spawn`] to respond to events. The non-event-driven APIs may be used without calling
    /// this.
    ///
    /// This is an async runtime, but it's a somewhat unusual one. See the module-level
    /// documentation for details.
    ///
    /// # Safety
    ///
    /// This function is where all the tricky lifetime guarantees to ensure soundness come
    /// together. It all boils down to choosing `'event_loop` correctly, which is very complicated.
    /// Here are the rules:
    ///
    /// 1. `'event_loop` extends until after the last time the underlying `aos::EventLoop` is run.
    ///    **This is often beyond the lifetime of this Rust `EventLoopRuntime` object**.
    /// 2. `'event_loop` must outlive this object, because this object stores references to the
    ///    underlying `aos::EventLoop`.
    /// 3. Any other references stored in the underlying `aos::EventLoop` must be valid for
    ///    `'event_loop`. The easiest way to ensure this is by not using the `aos::EventLoop` before
    ///    passing it to this object.
    ///
    /// Here are some corollaries:
    ///
    /// 1. The underlying `aos::EventLoop` must be dropped after this object.
    /// 2. This object will store various references valid for `'event_loop` with a duration of
    ///   `'event_loop`, which is safe as long as
    ///
    /// * `'event_loop` outlives the underlying event loop, and
    /// * `'event_loop` references are not used once the event loop is destroyed
    ///
    /// Note that this requires this type to be invariant with respect to `'event_loop`. This can
    /// be achieved by using [`EventLoopRuntime::with`] since `'event_loop` references can't leave
    /// `fun` and the runtime holding `'event_loop` references will be destroyed before the event
    /// loop.
    ///
    /// `aos::EventLoop`'s public API is exclusively for consumers of the event loop. Some
    /// subclasses extend this API. Additionally, all useful implementations of `aos::EventLoop`
    /// must have some way to process events. Sometimes this is additional API surface (such as
    /// `aos::ShmEventLoop`), in other cases comes via other objects holding references to the
    /// `aos::EventLoop` (such as `aos::SimulatedEventLoopFactory`). This access to run the event
    /// loop functions independently of the consuming functions in every way except lifetime of the
    /// `aos::EventLoop`, and may be used independently of `'event_loop`.
    ///
    /// ## Alternatives and why they don't work
    ///
    /// Making the argument `Pin<&'event_loop mut EventLoop>` would express some (but not all) of
    /// these restrictions within the Rust type system. However, having an actual Rust mutable
    /// reference like that prevents anything else from creating one via other pointers to the
    /// same object from C++, which is a common operation. See the module-level documentation for
    /// details.
    ///
    /// spawned tasks need to hold `&'event_loop` references to things like channels. Using a
    /// separate `'config` lifetime wouldn't change much; the tasks still need to do things which
    /// require them to not outlive something they don't control. This is fundamental to
    /// self-referential objects, which `aos::EventLoop` is based around, but Rust requires unsafe
    /// code to manage manually.
    ///
    /// ## Final cautions
    ///
    /// Following these rules is very tricky. Be very cautious calling this function. The
    /// exposed lifetime doesn't actually convey all the rules to the compiler. To the compiler,
    /// `'event_loop` ends when this object is dropped which is not the case!
    pub unsafe fn new(
        event_loop: *mut aos_event_loop_t,
        state: &'event_loop ExecutorState,
    ) -> Self {
        state.event_loop.set(event_loop);
        Self {
            event_loop,
            state,
            _lifetime: InvariantLifetime::default(),
        }
    }

    /// Safely builds a "constrained" EventLoopRuntime with `fun`.
    ///
    /// We constrain the scope of the `[EventLoopRuntime]` by tying it to **any** `'a` lifetime. The
    /// idea is that the only things that satisfy this lifetime are either ``static` or produced by
    /// the event loop itself with a '`event_loop` runtime.
    ///
    /// # Safety
    ///
    /// `event_loop` must satisfy all the requirements of [`EventLoopRuntime::new`], and `state`
    /// must be the executor state which the callbacks registered on `event_loop` use.
    pub unsafe fn with<F>(
        event_loop: *mut aos_event_loop_t,
        state: &'event_loop ExecutorState,
        fun: F,
    ) where
        F: for<'a> FnOnce(EventLoopRuntime<'a>),
    {
        // SAFETY: We satisfy the event loop lifetime constraint by scoping it inside of a higher-
        // rank lifetime in FnOnce. This is similar to what is done in std::thread::scope, and the
        // point is that `fun` can only assume that `'static` and types produced by this type with a
        // 'event_loop lifetime are the only lifetimes that will satisfy `'a`. This is possible due
        // to this type's invariance over its lifetime, otherwise, one could easily make a Subtype
        // that, due to its shorter lifetime, would include things from its outer scope.
        unsafe {
            fun(Self::new(event_loop, state));
        }
    }

    /// Returns the pointer passed into the constructor.
    ///
    /// The returned value should only be used for destroying it (_after_ `self` is dropped) or
    /// calling other C++ APIs.
    pub fn raw_event_loop(&self) -> *mut CppEventLoop {
        self.event_loop as *mut CppEventLoop
    }

    /// Returns a reference to the name of this EventLoop.
    ///
    /// TODO(Brian): Come up with a nice way to expose this safely, without memory allocations, for
    /// logging etc.
    ///
    /// # Safety
    ///
    /// The result must not be used after C++ could change it. Unfortunately C++ can change this
    /// name from most places, so you should be really careful what you do with the result.
    pub unsafe fn raw_name(&self) -> &str {
        unsafe {
            let mut ptr = std::ptr::null();
            let mut size = 0;
            aos_event_loop_get_name(self.event_loop, &mut ptr, &mut size);
            let slice = std::slice::from_raw_parts(ptr as *const u8, size);
            std::str::from_utf8(slice).unwrap()
        }
    }

    pub fn get_raw_channel(
        &self,
        name: &str,
        typename: &str,
    ) -> Result<&'event_loop Channel, ChannelLookupError> {
        self.configuration().get_channel(
            name,
            typename,
            // SAFETY: We're not calling any EventLoop methods while C++ is using this for the
            // channel lookup.
            unsafe { self.raw_name() },
            self.node(),
        )
    }

    pub fn get_channel<T: FullyQualifiedName>(
        &self,
        name: &str,
    ) -> Result<&'event_loop Channel, ChannelLookupError> {
        self.get_raw_channel(name, T::get_fully_qualified_name())
    }

    /// Starts running the given `task`, which may not return (as specified by its type). If you
    /// want your task to stop, return the result of awaiting [`futures::future::pending`], which
    /// will never complete. `task` will not be polled after the underlying `aos::EventLoop` exits.
    ///
    /// Note that task will be polled immediately, to give it a chance to initialize. If you want to
    /// defer work until the event loop starts running, await [`EventLoopRuntime::on_run`] in the task.
    ///
    /// # Panics
    ///
    /// Panics if called more than once. See the module-level documentation for alternatives if you
    /// want to do this.
    ///
    /// # Examples with interesting return types
    ///
    /// These are all valid futures which never return:
    /// ```no_run
    /// # fn compile_check(mut runtime: aos_events_event_loop_runtime::EventLoopRuntime) {
    /// # use futures::{never::Never, future::pending};
    /// async fn pending_wrapper() -> Never {
    ///     pending().await
    /// }
    /// async fn loop_forever() -> Never {
    ///     loop {}
    /// }
    ///
    /// runtime.spawn(pending());
    /// runtime.spawn(async { pending().await });
    /// runtime.spawn(pending_wrapper());
    /// runtime.spawn(async { loop {} });
    /// runtime.spawn(loop_forever());
    /// runtime.spawn(async { println!("all done"); pending().await });
    /// # }
    /// ```
    /// but this is not:
    /// ```compile_fail
    /// # fn compile_check(mut runtime: aos_events_event_loop_runtime::EventLoopRuntime) {
    /// # use futures::ready;
    /// runtime.spawn(ready());
    /// # }
    /// ```
    /// and neither is this:
    /// ```compile_fail
    /// # fn compile_check(mut runtime: aos_events_event_loop_runtime::EventLoopRuntime) {
    /// # use futures::ready;
    /// runtime.spawn(async { println!("all done") });
    /// # }
    /// ```
    ///
    /// # Examples with capturing
    ///
    /// The future can capture things. This is important to access other objects created from the
    /// runtime, either before calling this function:
    /// ```no_run
    /// # fn compile_check<'event_loop>(
    /// #     mut runtime: aos_events_event_loop_runtime::EventLoopRuntime<'event_loop>,
    /// #     channel1: &'event_loop aos_events_event_loop_runtime::Channel,
    /// #     channel2: &'event_loop aos_events_event_loop_runtime::Channel,
    /// # ) {
    /// let mut watcher1 = runtime.make_raw_watcher(channel1);
    /// let mut watcher2 = runtime.make_raw_watcher(channel2);
    /// runtime.spawn(async move { loop {
    ///     watcher1.next().await;
    ///     watcher2.next().await;
    /// }});
    /// # }
    /// ```
    /// or after:
    /// ```no_run
    /// # fn compile_check<'event_loop>(
    /// #     mut runtime: aos_events_event_loop_runtime::EventLoopRuntime<'event_loop>,
    /// #     channel1: &'event_loop aos_events_event_loop_runtime::Channel,
    /// #     channel2: &'event_loop aos_events_event_loop_runtime::Channel,
    /// # ) {
    /// # use std::{cell::RefCell, rc::Rc};
    /// let runtime = Rc::new(RefCell::new(runtime));
    /// runtime.borrow_mut().spawn({
    ///     let mut runtime = runtime.clone();
    ///     async move {
    ///         let mut runtime = runtime.borrow_mut();
    ///         let mut watcher1 = runtime.make_raw_watcher(channel1);
    ///         let mut watcher2 = runtime.make_raw_watcher(channel2);
    ///         loop {
    ///             watcher1.next().await;
    ///             watcher2.next().await;
    ///         }
    ///     }
    /// });
    /// # }
    /// ```
    /// or both:
    /// ```no_run
    /// # fn compile_check<'event_loop>(
    /// #     mut runtime: aos_events_event_loop_runtime::EventLoopRuntime<'event_loop>,
    /// #     channel1: &'event_loop aos_events_event_loop_runtime::Channel,
    /// #     channel2: &'event_loop aos_events_event_loop_runtime::Channel,
    /// # ) {
    /// # use std::{cell::RefCell, rc::Rc};
    /// let mut watcher1 = runtime.make_raw_watcher(channel1);
    /// let runtime = Rc::new(RefCell::new(runtime));
    /// runtime.borrow_mut().spawn({
    ///     let mut runtime = runtime.clone();
    ///     async move {
    ///         let mut runtime = runtime.borrow_mut();
    ///         let mut watcher2 = runtime.make_raw_watcher(channel2);
    ///         loop {
    ///             watcher1.next().await;
    ///             watcher2.next().await;
    ///         }
    ///     }
    /// });
    /// # }
    /// ```
    ///
    /// But you cannot capture local variables:
    /// ```compile_fail
    /// # fn compile_check<'event_loop>(
    /// #     mut runtime: aos_events_event_loop_runtime::EventLoopRuntime<'event_loop>,
    /// # ) {
    /// let mut local: i32 = 1323;
    /// let local = &mut local;
    /// runtime.spawn(async move { loop {
    ///     println!("have: {}", local);
    /// }});
    /// # }
    /// ```
    ///
    /// Each AOS event polls `task` inside of its callback.  Some backends also let `task` wait for
    /// other things, like a socket.  When one of those is ready, `task` continues outside of any
    /// AOS callback, like a C++ `Aio::OnReadable()` callback.  It can still fetch, send and set
    /// timers there.
    ///
    /// Watchers and timers finish waiting once AOS has called the callback for the event.  If `task`
    /// was busy during the callback, it gets the event the next time that it waits for it.
    pub fn spawn(&self, task: impl Future<Output = Never> + 'event_loop) {
        let pin_task: Pin<Box<dyn Future<Output = Never> + 'event_loop>> = Box::pin(task);
        let static_task: Pin<Box<dyn Future<Output = Never> + 'static>> =
            unsafe { std::mem::transmute(pin_task) };
        {
            let mut task_slot = self.state.task.borrow_mut();
            // Overwriting would drop the first future on the floor along with
            // everything it had registered, silently.
            assert!(
                task_slot.is_none(),
                "Only one task may be spawned per EventLoopRuntime"
            );
            *task_slot = Some(static_task);
        }
        // This one poll happens with Rust (and maybe C++) up the stack, rather than directly under
        // an `extern "C"` boundary, so it needs to abort on a panic itself.
        poll_and_catch_panic(self.state);

        unsafe extern "C" fn on_run_trigger(user_data: *mut c_void) {
            let state = unsafe { &*(user_data as *const ExecutorState) };
            state.is_running.set(true);
            state.on_event();
        }
        unsafe {
            aos_event_loop_on_run(self.event_loop, Some(on_run_trigger), self.user_data());
        }
    }

    /// Returns the pointer to pass to the C API as the `user_data` for our callbacks.
    fn user_data(&self) -> *mut c_void {
        self.state as *const ExecutorState as *mut c_void
    }

    pub fn configuration(&self) -> &'event_loop Configuration {
        // SAFETY: It's always a pointer valid for longer than the underlying EventLoop.
        unsafe { &*aos_event_loop_configuration(self.event_loop) }
    }

    pub fn node(&self) -> Option<&'event_loop Node> {
        // SAFETY: It's always a pointer valid for longer than the underlying EventLoop, or null.
        unsafe { aos_event_loop_node(self.event_loop).as_ref() }
    }

    pub fn monotonic_now(&self) -> MonotonicInstant {
        MonotonicInstant(unsafe { aos_event_loop_monotonic_now(self.event_loop) })
    }

    pub fn realtime_now(&self) -> RealtimeInstant {
        RealtimeInstant(unsafe { aos_event_loop_realtime_now(self.event_loop) })
    }

    /// Note that the `'event_loop` input lifetime is intentional. The C++ API requires that it is
    /// part of `self.configuration()`, which will always have this lifetime.
    ///
    /// # Panics
    ///
    /// Dropping `self` before the returned object is dropped will panic.
    pub fn make_raw_watcher(&self, channel: &'event_loop Channel) -> RawWatcher {
        // SAFETY: `channel` is valid for the necessary lifetime, all other requirements fall under
        // the usual C FFI safety.
        unsafe {
            let name_ptr = aos_configuration_channel_name(channel);
            let type_ptr = aos_configuration_channel_type(channel);

            unsafe extern "C" fn watcher_trigger(
                context: *const aos_context_t,
                user_data: *mut c_void,
            ) {
                // SAFETY: ExecutorState::watchers keeps this, and AOS passes a valid context.
                let (state, index) =
                    unsafe { (&*(user_data as *const WatcherState), (*context).queue_index) };
                // SAFETY: The executor's state outlives the callbacks.
                let order = unsafe { &*state.source.executor_state }.next_order();
                state.order[index as usize % state.order.len()].set(order);
                let first = state.delivered.get().map_or(index, |(first, _)| first);
                state.delivered.set(Some((first, index)));
                // SAFETY: The executor's state outlives the callbacks.
                unsafe { state.source.on_event(order) };
            }
            let queue_size = aos_configuration_queue_size(self.configuration(), channel);
            let state = Rc::new(WatcherState {
                source: EventSource::new(self.state),
                delivered: Cell::new(None),
                order: vec![Cell::new(0); queue_size].into(),
            });
            self.state.watchers.borrow_mut().push(state.clone());

            aos_event_loop_make_no_arg_watcher(
                self.event_loop,
                name_ptr,
                type_ptr,
                Some(watcher_trigger),
                Rc::as_ptr(&state) as *mut c_void,
            );

            let fetcher = aos_event_loop_make_fetcher(self.event_loop, name_ptr, type_ptr);
            RawWatcher {
                fetcher: RawFetcher {
                    fetcher,
                    last_context: aos_fetcher_context(fetcher),
                    state: self.state,
                },
                strategy: CallbackDeliveryStrategy::Crash,
                state,
                last: None,
                fetched: false,
            }
        }
    }

    /// Provides type-safe async blocking access to messages on a channel. `T` should be a
    /// generated flatbuffers table type, the lifetime parameter does not matter, using `'static`
    /// is easiest.
    ///
    /// # Panics
    ///
    /// Dropping `self` before the returned object is dropped will panic.
    pub fn make_watcher<T>(&self, channel_name: &str) -> Result<Watcher<T>, ChannelLookupError>
    where
        for<'a> T: FollowWith<'a>,
        for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
        T: FullyQualifiedName,
    {
        let channel = self.get_channel::<T>(channel_name)?;
        Ok(Watcher(self.make_raw_watcher(channel), PhantomData))
    }

    /// Note that the `'event_loop` input lifetime is intentional. The C++ API requires that it is
    /// part of `self.configuration()`, which will always have this lifetime.
    ///
    /// # Panics
    ///
    /// Dropping `self` before the returned object is dropped will panic.
    pub fn make_raw_sender(&self, channel: &'event_loop Channel) -> RawSender {
        // SAFETY: `channel` is valid for the necessary lifetime, all other requirements fall under
        // the usual C FFI safety.
        unsafe {
            let name_ptr = aos_configuration_channel_name(channel);
            let type_ptr = aos_configuration_channel_type(channel);
            RawSender(
                aos_event_loop_make_sender(self.event_loop, name_ptr, type_ptr),
                self.state,
            )
        }
    }

    /// Allows sending messages on a channel with a type-safe API.
    ///
    /// # Panics
    ///
    /// Dropping `self` before the returned object is dropped will panic.
    pub fn make_sender<T>(&self, channel_name: &str) -> Result<Sender<T>, ChannelLookupError>
    where
        for<'a> T: FollowWith<'a>,
        for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
        T: FullyQualifiedName,
    {
        let channel = self.get_channel::<T>(channel_name)?;
        Ok(Sender(self.make_raw_sender(channel), PhantomData))
    }

    /// Note that the `'event_loop` input lifetime is intentional. The C++ API requires that it is
    /// part of `self.configuration()`, which will always have this lifetime.
    ///
    /// # Panics
    ///
    /// Dropping `self` before the returned object is dropped will panic.
    pub fn make_raw_fetcher(&self, channel: &'event_loop Channel) -> RawFetcher {
        // SAFETY: `channel` is valid for the necessary lifetime, all other requirements fall under
        // the usual C FFI safety.
        unsafe {
            let name_ptr = aos_configuration_channel_name(channel);
            let type_ptr = aos_configuration_channel_type(channel);
            let fetcher = aos_event_loop_make_fetcher(self.event_loop, name_ptr, type_ptr);
            RawFetcher {
                fetcher,
                last_context: aos_fetcher_context(fetcher),
                state: self.state,
            }
        }
    }

    /// Provides type-safe access to messages on a channel, without the ability to wait for a new
    /// one. This provides APIs to get the latest message, and to follow along and retrieve each
    /// message in order.
    ///
    /// # Panics
    ///
    /// Dropping `self` before the returned object is dropped will panic.
    pub fn make_fetcher<T>(&self, channel_name: &str) -> Result<Fetcher<T>, ChannelLookupError>
    where
        for<'a> T: FollowWith<'a>,
        for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
        T: FullyQualifiedName,
    {
        let channel = self.get_channel::<T>(channel_name)?;
        Ok(Fetcher(self.make_raw_fetcher(channel), PhantomData))
    }

    // TODO(Brian): Expose timers and phased loops. Should we have `sleep`-style methods for those,
    // instead of / in addition to mirroring C++ with separate setup and wait?
    /// Returns a Future to wait until the underlying EventLoop is running. Once this resolves, all
    /// subsequent code will have any realtime scheduling applied. This means it can rely on
    /// consistent timing, but it can no longer create any EventLoop child objects or do anything
    /// else non-realtime.
    pub fn on_run(&self) -> OnRun<'event_loop> {
        OnRun { state: self.state }
    }

    pub fn is_running(&self) -> bool {
        unsafe { aos_event_loop_is_running(self.event_loop) }
    }

    /// Returns an unarmed timer.
    pub fn add_timer(&self) -> Timer {
        unsafe extern "C" fn timer_trigger(user_data: *mut c_void) {
            // SAFETY: ExecutorState::sources keeps this, and outlives the callbacks.
            unsafe {
                let source = &*(user_data as *const EventSource);
                source.on_event((*source.executor_state).next_order());
            }
        }
        let source = EventSource::new(self.state);
        // SAFETY: The event loop is live.
        let handler = unsafe {
            aos_event_loop_add_timer(
                self.event_loop,
                Some(timer_trigger),
                Rc::as_ptr(&source) as *mut c_void,
            )
        };
        Timer { handler, source }
    }

    /// Returns a timer that goes off every `duration`-long ticks.
    pub fn add_interval(&self, duration: Duration) -> Timer {
        let mut timer = self.add_timer();
        timer.setup(self.monotonic_now(), Some(duration));
        timer
    }

    /// Sets the scheduler priority to run the event loop at.
    ///
    /// A priority above zero has to come with a realtime policy: C++ CHECKs
    /// that the two agree, so asking for priority 5 under SCHED_OTHER aborts
    /// rather than returning an error.  Match what C++ picks by default --
    /// SCHED_FIFO, and a realtime mode that forbids malloc -- so the two sides
    /// behave the same way.
    pub fn set_realtime_priority(&self, priority: i32) {
        unsafe {
            let (scheduling_policy, realtime_policy) = if priority > 0 {
                (
                    aos_const_scheduling_policy_fifo(),
                    aos_const_realtime_policy_realtime_mode_deny_malloc(),
                )
            } else {
                (
                    aos_const_scheduling_policy_other(),
                    aos_const_realtime_policy_no_mode(),
                )
            };
            aos_event_loop_set_runtime_realtime_priority(
                self.event_loop,
                priority,
                scheduling_policy,
                realtime_policy,
            );
        }
    }
}

/// An event loop primitive that allows sleeping asynchronously.
///
/// # Examples
///
/// ```no_run
/// # use aos_events_event_loop_runtime::EventLoopRuntime;
/// # use std::time::Duration;
/// # fn compile_check(runtime: &mut EventLoopRuntime<'_>) {
/// # let mut timer = runtime.add_timer();
/// // Goes as soon as awaited.
/// timer.setup(runtime.monotonic_now(), None);
/// // Goes off once in 2 seconds.
/// timer.setup(runtime.monotonic_now() + Duration::from_secs(2), None);
/// // Goes off as soon as awaited and every 2 seconds afterwards.
/// timer.setup(runtime.monotonic_now(), Some(Duration::from_secs(1)));
/// async {
///   for i in 0..10 {
///     timer.tick().await;
///   }
///   // Timer won't off anymore. Next `tick` will never return.
///   timer.disable();
///   timer.tick().await;
/// };
/// # }
/// ```
pub struct Timer {
    handler: *mut aos_timer_handler_t,
    source: Rc<EventSource>,
}

impl Drop for Timer {
    fn drop(&mut self) {
        unsafe {
            aos_timer_handler_disable(self.handler);
        }
    }
}

/// A "tick" for a [`Timer`].
///
/// This is the raw future generated by the [`Timer::tick`] function.
pub struct TimerTick<'a>(&'a mut Timer);

impl Timer {
    /// Arms the timer.
    ///
    /// The timer should sleep until `base`, `base + repeat`, `base + repeat * 2`, ...
    /// If `repeat` is `None`, then the timer only expires once at `base`.
    pub fn setup(&mut self, base: MonotonicInstant, repeat: Option<Duration>) {
        unsafe {
            aos_timer_handler_schedule(
                self.handler,
                base.0,
                repeat.unwrap_or(Duration::from_nanos(0)).as_nanos() as i64,
            );
        }
    }

    /// Disarms the timer.
    ///
    /// Can be re-enabled by calling `setup` again.
    pub fn disable(&mut self) {
        unsafe {
            aos_timer_handler_disable(self.handler);
        }
    }

    /// Returns `true` if the timer is enabled.
    pub fn is_enabled(&self) -> bool {
        unsafe { !aos_timer_handler_is_disabled(self.handler) }
    }

    /// Sets the name of the timer.
    ///
    /// This can be useful to get a descriptive name in the timing reports.
    pub fn set_name(&mut self, name: &str) {
        unsafe {
            aos_timer_set_name(self.handler, name.as_ptr() as *const c_char, name.len());
        }
    }

    /// Gets the name of the timer.
    pub fn name(&self) -> &str {
        unsafe {
            let mut ptr = std::ptr::null();
            let mut size = 0;
            aos_timer_get_name(self.handler, &mut ptr, &mut size);
            let slice = std::slice::from_raw_parts(ptr as *const u8, size);
            std::str::from_utf8(slice).unwrap()
        }
    }

    /// Returns a tick which can be `.await`ed.
    ///
    /// This tick will resolve on the next timer expired.
    pub fn tick(&mut self) -> TimerTick<'_> {
        TimerTick(self)
    }
}

impl Future for TimerTick<'_> {
    type Output = ();

    fn poll(self: Pin<&mut Self>, cx: &mut std::task::Context) -> Poll<()> {
        let source = &self.0.source;
        // SAFETY: The executor's state outlives the timer.
        if unsafe { &*source.executor_state }.poll_source(source, cx) {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    }
}

impl Drop for TimerTick<'_> {
    fn drop(&mut self) {
        self.0.source.stop_waiting();
    }
}

/// Provides async blocking access to messages on a channel. This will return every message on the
/// channel, in order.
///
/// Use [`EventLoopRuntime::make_raw_watcher`] to create one of these.
///
/// This is the non-typed API, which is mainly useful for reflection and does not provide safe APIs
/// for actually interpreting messages. You probably want a [`Watcher`] instead.
///
/// This is the same concept as [`futures::stream::Stream`], but can't follow that API for technical
/// reasons.
///
/// # Design
///
/// We can't use [`futures::stream::Stream`] because our `Item` type is `Context<'_>`, which means
/// it's different for each `self` lifetime so we can't write a single type alias for it. We could
/// write an intermediate type with a generic lifetime that implements `Stream` and is returned
/// from a `make_stream` method, but that's what `Stream` is doing in the first place so adding
/// another level doesn't help anything.
///
/// We also drop the extraneous `cx` argument that isn't used by this implementation anyways.
///
/// We also run into some limitations in the borrow checker trying to implement `poll`, I think it's
/// the same one mentioned here:
/// <https://blog.rust-lang.org/2022/08/05/nll-by-default.html#looking-forward-what-can-we-expect-for-the-borrow-checker-of-the-future>
/// We get around that one by moving the unbounded lifetime from the pointer dereference into the
/// function with the if statement.
pub struct RawWatcher {
    fetcher: RawFetcher,
    strategy: CallbackDeliveryStrategy,
    state: Rc<WatcherState>,
    /// The queue index of the last message that this fetched.
    last: Option<u32>,
    /// Whether the fetcher has a message that [`RawWatcher::next()`] hasn't returned.
    fetched: bool,
}

/// Which messages a watcher returns, and what it does if it falls behind.  This is
/// `aos::CallbackDeliveryStrategy`.
// TODO(austin): Add UseOldest, and set the strategy in C++, once aos::CallbackDeliveryStrategy lands
// (https://realtimeroboticsgroup.org/gerrit/c/RealtimeRoboticsGroup/aos/+/1846).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CallbackDeliveryStrategy {
    /// Return every message in order.  Crash if the next one has already been overwritten.  This is
    /// the default.
    Crash,
    /// Return only the newest message, and skip any older ones that haven't been returned.
    LatestOnly,
}

impl RawWatcher {
    /// Sets which messages [`RawWatcher::next()`] returns, and what it does if it falls behind.
    ///
    /// Call this before the event loop runs.
    pub fn configure_delivery_strategy(&mut self, strategy: CallbackDeliveryStrategy) {
        self.strategy = strategy;
        if strategy == CallbackDeliveryStrategy::LatestOnly {
            // The first fetch() can return a message from before the watcher was made.  Do that
            // now, so that next() only returns newer ones.
            self.fetcher.fetch();
        }
    }

    /// Fetches the message to return next, if the fetcher doesn't have it already.
    ///
    /// Returns when AOS called the callback for it.  Returns `None` if AOS hasn't, even if there is a
    /// message in the queue.  Other events might come before that message.
    fn fetch(&mut self) -> Option<u64> {
        let (first, latest) = self.state.delivered.get()?;
        // Queue indices wrap around.
        let is_older = |index: u32| (index.wrapping_sub(latest) as i32) < 0;
        match self.strategy {
            CallbackDeliveryStrategy::Crash => {
                while !self.fetched && self.last != Some(latest) && self.fetcher.fetch_next() {
                    let index = self.fetcher.last_context.queue_index;
                    // The fetcher starts with messages from before the event loop ran.  Skip those.
                    if self.last.is_some() || index == first {
                        self.last = Some(index);
                        self.fetched = true;
                    }
                }
            }
            CallbackDeliveryStrategy::LatestOnly => {
                // This can get a message that AOS hasn't called the callback for yet.  Then, keep it
                // until AOS does.
                if self.last.is_none_or(is_older) && self.fetcher.fetch() {
                    self.last = Some(self.fetcher.last_context.queue_index);
                    self.fetched = true;
                }
            }
        }
        let index = self.last.filter(|_| self.fetched)?;
        (index == latest || is_older(index))
            .then(|| self.state.order[index as usize % self.state.order.len()].get())
    }

    /// Returns a Future to await the next value. This can be canceled (ie dropped) at will,
    /// without skipping any messages.
    ///
    /// This returns messages that are sent after the event loop starts, in order with the
    /// application's other watchers and timers.  Only one of them finishes at a time, so
    /// `now_or_never()` never gets a message from this.  Use a [`RawFetcher`] to check for a message
    /// without waiting.
    ///
    /// Remember not to call `poll` after it returns `Poll::Ready`, just like any other future. You
    /// will need to call this function again to get the succeeding message.
    ///
    /// # Examples
    ///
    /// The common use case is immediately awaiting the next message:
    /// ```no_run
    /// # async fn await_message(mut watcher: aos_events_event_loop_runtime::RawWatcher) {
    /// println!("received: {:?}", watcher.next().await);
    /// # }
    /// ```
    ///
    /// You can also await the first message from any of a set of channels:
    /// ```no_run
    /// # async fn select(
    /// #     mut watcher1: aos_events_event_loop_runtime::RawWatcher,
    /// #     mut watcher2: aos_events_event_loop_runtime::RawWatcher,
    /// # ) {
    /// futures::select! {
    ///     message1 = watcher1.next() => println!("channel 1: {:?}", message1),
    ///     message2 = watcher2.next() => println!("channel 2: {:?}", message2),
    /// }
    /// # }
    /// ```
    ///
    /// Note that due to the returned object borrowing the `self` reference, the borrow checker will
    /// enforce only having a single of these returned objects at a time. Drop the previous message
    /// before asking for the next one. That means this will not compile:
    /// ```compile_fail
    /// # async fn compile_check(mut watcher: aos_events_event_loop_runtime::RawWatcher) {
    /// let first = watcher.next();
    /// let second = watcher.next();
    /// first.await;
    /// # }
    /// ```
    /// and nor will this:
    /// ```compile_fail
    /// # async fn compile_check(mut watcher: aos_events_event_loop_runtime::RawWatcher) {
    /// let first = watcher.next().await;
    /// watcher.next();
    /// println!("still have: {:?}", first);
    /// # }
    /// ```
    /// but this is fine:
    /// ```no_run
    /// # async fn compile_check(mut watcher: aos_events_event_loop_runtime::RawWatcher) {
    /// let first = watcher.next().await;
    /// println!("have: {:?}", first);
    /// watcher.next();
    /// # }
    /// ```
    pub fn next(&mut self) -> RawWatcherNext<'_> {
        RawWatcherNext(Some(self))
    }
}

/// The type returned from [`RawWatcher::next`], see there for details.
pub struct RawWatcherNext<'a>(Option<&'a mut RawWatcher>);

impl<'a> Future for RawWatcherNext<'a> {
    type Output = Context<'a>;
    fn poll(mut self: Pin<&mut Self>, cx: &mut std::task::Context) -> Poll<Context<'a>> {
        let inner = self
            .0
            .take()
            .expect("May not call poll after it returns Ready");
        let ready = inner.fetch();
        let source = &inner.state.source;
        source.ready.set(ready);
        // SAFETY: See RawFetcher::state.
        if unsafe { &*inner.fetcher.state }.poll_source(source, cx) {
            inner.fetched = false;
            Poll::Ready(inner.fetcher.context())
        } else {
            self.0.replace(inner);
            Poll::Pending
        }
    }
}

impl Drop for RawWatcherNext<'_> {
    fn drop(&mut self) {
        if let Some(watcher) = &self.0 {
            watcher.state.source.stop_waiting();
        }
    }
}

impl FusedFuture for RawWatcherNext<'_> {
    fn is_terminated(&self) -> bool {
        self.0.is_none()
    }
}

/// Provides async blocking access to messages on a channel. This will return every message on the
/// channel, in order.
///
/// Use [`EventLoopRuntime::make_watcher`] to create one of these.
///
/// This is the same concept as [`futures::stream::Stream`], but can't follow that API for technical
/// reasons. See [`RawWatcher`]'s documentation for details.
pub struct Watcher<T>(RawWatcher, PhantomData<*mut T>)
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>;

impl<T> Watcher<T>
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
{
    /// Sets which messages [`Watcher::next()`] returns, and what it does if it falls behind.
    ///
    /// Call this before the event loop runs.
    pub fn configure_delivery_strategy(&mut self, strategy: CallbackDeliveryStrategy) {
        self.0.configure_delivery_strategy(strategy);
    }

    /// Returns a Future to await the next value. This can be canceled (ie dropped) at will,
    /// without skipping any messages.
    ///
    /// Remember not to call `poll` after it returns `Poll::Ready`, just like any other future. You
    /// will need to call this function again to get the succeeding message.
    ///
    /// # Examples
    ///
    /// The common use case is immediately awaiting the next message:
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::Pong;
    /// # async fn await_message(mut watcher: aos_events_event_loop_runtime::Watcher<Pong<'static>>) {
    /// println!("received: {:?}", watcher.next().await);
    /// # }
    /// ```
    ///
    /// You can also await the first message from any of a set of channels:
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::Pong;
    /// # async fn select(
    /// #     mut watcher1: aos_events_event_loop_runtime::Watcher<Pong<'static>>,
    /// #     mut watcher2: aos_events_event_loop_runtime::Watcher<Pong<'static>>,
    /// # ) {
    /// futures::select! {
    ///     message1 = watcher1.next() => println!("channel 1: {:?}", message1),
    ///     message2 = watcher2.next() => println!("channel 2: {:?}", message2),
    /// }
    /// # }
    /// ```
    ///
    /// Note that due to the returned object borrowing the `self` reference, the borrow checker will
    /// enforce only having a single of these returned objects at a time. Drop the previous message
    /// before asking for the next one. That means this will not compile:
    /// ```compile_fail
    /// # use pong_rust_fbs::aos::examples::Pong;
    /// # async fn compile_check(mut watcher: aos_events_event_loop_runtime::Watcher<Pong<'static>>) {
    /// let first = watcher.next();
    /// let second = watcher.next();
    /// first.await;
    /// # }
    /// ```
    /// and nor will this:
    /// ```compile_fail
    /// # use pong_rust_fbs::aos::examples::Pong;
    /// # async fn compile_check(mut watcher: aos_events_event_loop_runtime::Watcher<Pong<'static>>) {
    /// let first = watcher.next().await;
    /// watcher.next();
    /// println!("still have: {:?}", first);
    /// # }
    /// ```
    /// but this is fine:
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::Pong;
    /// # async fn compile_check(mut watcher: aos_events_event_loop_runtime::Watcher<Pong<'static>>) {
    /// let first = watcher.next().await;
    /// println!("have: {:?}", first);
    /// watcher.next();
    /// # }
    /// ```
    pub fn next(&mut self) -> WatcherNext<'_, <T as FollowWith<'_>>::Inner> {
        WatcherNext(self.0.next(), PhantomData)
    }
}

/// The type returned from [`Watcher::next`], see there for details.
pub struct WatcherNext<'watcher, T>(RawWatcherNext<'watcher>, PhantomData<*mut T>)
where
    T: Follow<'watcher> + 'watcher;

impl<'watcher, T> Future for WatcherNext<'watcher, T>
where
    T: Follow<'watcher> + 'watcher,
{
    type Output = TypedContext<'watcher, T>;

    fn poll(self: Pin<&mut Self>, cx: &mut std::task::Context) -> Poll<Self::Output> {
        Pin::new(&mut self.get_mut().0)
            .poll(cx)
            .map(|context| TypedContext(context, PhantomData))
    }
}

impl<'watcher, T> FusedFuture for WatcherNext<'watcher, T>
where
    T: Follow<'watcher> + 'watcher,
{
    fn is_terminated(&self) -> bool {
        self.0.is_terminated()
    }
}

/// A wrapper around [`Context`] which exposes the flatbuffer message with the appropriate type.
pub struct TypedContext<'a, T>(Context<'a>, PhantomData<*mut T>)
where
    T: Follow<'a> + 'a;

impl<'a, T> TypedContext<'a, T>
where
    T: Follow<'a> + 'a,
{
    pub fn message(&self) -> Option<T::Inner> {
        self.0
            .data()
            .map(|data| unsafe { root_unchecked::<T>(data) })
    }

    pub fn monotonic_event_time(&self) -> MonotonicInstant {
        self.0.monotonic_event_time()
    }
    pub fn monotonic_remote_time(&self) -> MonotonicInstant {
        self.0.monotonic_remote_time()
    }
    pub fn realtime_event_time(&self) -> RealtimeInstant {
        self.0.realtime_event_time()
    }
    pub fn realtime_remote_time(&self) -> RealtimeInstant {
        self.0.realtime_remote_time()
    }
    pub fn queue_index(&self) -> u32 {
        self.0.queue_index()
    }
    pub fn remote_queue_index(&self) -> u32 {
        self.0.remote_queue_index()
    }
    pub fn buffer_index(&self) -> i32 {
        self.0.buffer_index()
    }
    pub fn source_boot_uuid(&self) -> &Uuid {
        self.0.source_boot_uuid()
    }
}

impl<'a, T> fmt::Debug for TypedContext<'a, T>
where
    T: Follow<'a> + 'a,
    T::Inner: fmt::Debug,
{
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.debug_struct("TypedContext")
            .field("monotonic_event_time", &self.monotonic_event_time())
            .field("monotonic_remote_time", &self.monotonic_remote_time())
            .field("realtime_event_time", &self.realtime_event_time())
            .field("realtime_remote_time", &self.realtime_remote_time())
            .field("queue_index", &self.queue_index())
            .field("remote_queue_index", &self.remote_queue_index())
            .field("message", &self.message())
            .field("buffer_index", &self.buffer_index())
            .field("source_boot_uuid", &self.source_boot_uuid())
            .finish()
    }
}

/// Provides access to messages on a channel, without the ability to wait for a new one. This
/// provides APIs to get the latest message, and to follow along and retrieve each message in order.
///
/// Use [`EventLoopRuntime::make_raw_fetcher`] to create one of these.
///
/// This is the non-typed API, which is mainly useful for reflection and does not provide safe APIs
/// for actually interpreting messages. You probably want a [`Fetcher`] instead.
pub struct RawFetcher {
    fetcher: *mut aos_fetcher_t,
    // Not a Cell: fetching overwrites this while context() hands out a
    // reference to it, so the two have to be exclusive.  Interior mutability
    // would let both happen at once behind &self and leave the returned
    // Context pointing at a message that has since been replaced.
    last_context: aos_context_t,
    /// This outlives the fetcher.  The task that owns the fetcher is part of it.
    state: *const ExecutorState,
}

impl Drop for RawFetcher {
    fn drop(&mut self) {
        // SAFETY: See RawFetcher::state.
        unsafe { &*self.state }.destroy(Dropped::Fetcher(self.fetcher));
    }
}

impl RawFetcher {
    pub fn fetch_next(&mut self) -> bool {
        unsafe {
            if aos_fetcher_fetch_next(self.fetcher) {
                self.last_context = aos_fetcher_context(self.fetcher);
                true
            } else {
                false
            }
        }
    }

    pub fn fetch(&mut self) -> bool {
        unsafe {
            if aos_fetcher_fetch(self.fetcher) {
                self.last_context = aos_fetcher_context(self.fetcher);
                true
            } else {
                false
            }
        }
    }

    pub fn context(&self) -> Context<'_> {
        Context(&self.last_context)
    }
}

/// Provides access to messages on a channel, without the ability to wait for a new one. This
/// provides APIs to get the latest message, and to follow along and retrieve each message in order.
///
/// Use [`EventLoopRuntime::make_fetcher`] to create one of these.
pub struct Fetcher<T>(RawFetcher, PhantomData<*mut T>)
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>;

impl<T> Fetcher<T>
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
{
    pub fn fetch_next(&mut self) -> bool {
        self.0.fetch_next()
    }
    pub fn fetch(&mut self) -> bool {
        self.0.fetch()
    }

    pub fn context(&self) -> TypedContext<'_, <T as FollowWith<'_>>::Inner> {
        TypedContext(self.0.context(), PhantomData)
    }
}

/// Allows sending messages on a channel.
///
/// This is the non-typed API, which is mainly useful for reflection and does not provide safe APIs
/// for actually creating messages to send. You probably want a [`Sender`] instead.
///
/// Use [`EventLoopRuntime::make_raw_sender`] to create one of these.
pub struct RawSender(*mut aos_sender_t, *const ExecutorState);

impl Drop for RawSender {
    fn drop(&mut self) {
        // SAFETY: The same as for RawFetcher.
        unsafe { &*self.1 }.destroy(Dropped::Sender(self.0));
    }
}

impl RawSender {
    /// Sends a message that was already built.  This is for messages whose type isn't known at
    /// compile time.  This copies `message`.  Use [`RawSender::make_builder`] otherwise.
    ///
    /// This crashes if `message` is bigger than the channel's `max_size`.
    ///
    /// # Safety
    ///
    /// `message` must be a valid flatbuffer of the channel's type.
    pub unsafe fn send_message(&mut self, message: &[u8]) -> Result<(), SendError> {
        // SAFETY: The sender is live, and `message` is valid for its length.
        check_send(unsafe {
            aos_sender_send_copy(self.0, message.as_ptr() as *const c_void, message.len())
        })
    }

    /// Returns an object which can be used to build a message.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::PongBuilder;
    /// # fn compile_check(mut sender: aos_events_event_loop_runtime::RawSender) {
    /// # unsafe {
    /// let mut builder = sender.make_builder();
    /// let pong = PongBuilder::new(builder.fbb()).finish();
    /// builder.send(pong);
    /// # }
    /// # }
    /// ```
    ///
    /// You can bail out of building a message and build another one:
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::PongBuilder;
    /// # fn compile_check(mut sender: aos_events_event_loop_runtime::RawSender) {
    /// # unsafe {
    /// let mut builder1 = sender.make_builder();
    /// builder1.fbb();
    /// drop(builder1);
    /// let mut builder2 = sender.make_builder();
    /// let pong = PongBuilder::new(builder2.fbb()).finish();
    /// builder2.send(pong);
    /// # }
    /// # }
    /// ```
    /// but you cannot build two messages at the same time with a single builder:
    /// ```compile_fail
    /// # use pong_rust_fbs::aos::examples::PongBuilder;
    /// # fn compile_check(mut sender: aos_events_event_loop_runtime::RawSender) {
    /// # unsafe {
    /// let mut builder1 = sender.make_builder();
    /// let mut builder2 = sender.make_builder();
    /// PongBuilder::new(builder2.fbb()).finish();
    /// PongBuilder::new(builder1.fbb()).finish();
    /// # }
    /// # }
    /// ```
    pub fn make_builder(&mut self) -> RawBuilder<'_> {
        let allocator = ChannelPreallocatedAllocator::new(unsafe {
            std::slice::from_raw_parts_mut(
                aos_sender_data(self.0) as *mut u8,
                aos_sender_size(self.0),
            )
        });
        let fbb = FlatBufferBuilder::new_in(allocator);
        RawBuilder {
            raw_sender: self,
            fbb,
        }
    }
}

/// Used for building a message. See [`RawSender::make_builder`] for details.
pub struct RawBuilder<'sender> {
    raw_sender: &'sender mut RawSender,
    fbb: FlatBufferBuilder<'sender, ChannelPreallocatedAllocator<'sender>>,
}

impl<'sender> RawBuilder<'sender> {
    pub fn fbb(
        &mut self,
    ) -> &mut FlatBufferBuilder<'sender, ChannelPreallocatedAllocator<'sender>> {
        &mut self.fbb
    }

    /// # Safety
    ///
    /// `T` must match the type of the channel of the sender this builder was created from.
    pub unsafe fn send<T>(mut self, root: flatbuffers::WIPOffset<T>) -> Result<(), SendError> {
        self.fbb.finish_minimal(root);
        let data = self.fbb.finished_data();
        // SAFETY: The message is at the end of the sender's buffer.
        check_send(unsafe { aos_sender_send(self.raw_sender.0, data.len()) })
    }
}

/// Converts one of the `aos_const_raw_sender_error_*` values.
fn check_send(res: std::os::raw::c_int) -> Result<(), SendError> {
    unsafe {
        if res == aos_const_raw_sender_error_ok() {
            Ok(())
        } else if res == aos_const_raw_sender_error_messages_sent_too_fast() {
            Err(SendError::MessagesSentTooFast)
        } else if res == aos_const_raw_sender_error_invalid_redzone() {
            Err(SendError::InvalidRedzone)
        } else {
            panic!("Unknown sender error: {}", res);
        }
    }
}

/// Allows sending messages on a channel with a type-safe API.
///
/// Use [`EventLoopRuntime::make_raw_sender`] to create one of these.
pub struct Sender<T>(RawSender, PhantomData<*mut T>)
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>;

impl<T> Sender<T>
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
{
    /// Returns an object which can be used to build a message.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::{Pong, PongBuilder};
    /// # fn compile_check(mut sender: aos_events_event_loop_runtime::Sender<Pong<'static>>) {
    /// let mut builder = sender.make_builder();
    /// let pong = PongBuilder::new(builder.fbb()).finish();
    /// builder.send(pong);
    /// # }
    /// ```
    ///
    /// You can bail out of building a message and build another one:
    /// ```no_run
    /// # use pong_rust_fbs::aos::examples::{Pong, PongBuilder};
    /// # fn compile_check(mut sender: aos_events_event_loop_runtime::Sender<Pong<'static>>) {
    /// let mut builder1 = sender.make_builder();
    /// builder1.fbb();
    /// drop(builder1);
    /// let mut builder2 = sender.make_builder();
    /// let pong = PongBuilder::new(builder2.fbb()).finish();
    /// builder2.send(pong);
    /// # }
    /// ```
    /// but you cannot build two messages at the same time with a single builder:
    /// ```compile_fail
    /// # use pong_rust_fbs::aos::examples::{Pong, PongBuilder};
    /// # fn compile_check(mut sender: aos_events_event_loop_runtime::Sender<Pong<'static>>) {
    /// let mut builder1 = sender.make_builder();
    /// let mut builder2 = sender.make_builder();
    /// PongBuilder::new(builder2.fbb()).finish();
    /// PongBuilder::new(builder1.fbb()).finish();
    /// # }
    /// ```
    pub fn make_builder(&mut self) -> Builder<'_, T> {
        Builder(self.0.make_builder(), PhantomData)
    }
}

/// Used for building a message. See [`Sender::make_builder`] for details.
pub struct Builder<'sender, T>(RawBuilder<'sender>, PhantomData<*mut T>)
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>;

impl<'sender, T> Builder<'sender, T>
where
    for<'a> T: FollowWith<'a>,
    for<'a> <T as FollowWith<'a>>::Inner: Follow<'a>,
{
    pub fn fbb(
        &mut self,
    ) -> &mut FlatBufferBuilder<'sender, ChannelPreallocatedAllocator<'sender>> {
        self.0.fbb()
    }

    pub fn send<'a>(
        self,
        root: flatbuffers::WIPOffset<<T as FollowWith<'a>>::Inner>,
    ) -> Result<(), SendError> {
        unsafe { self.0.send(root) }
    }
}

#[derive(Clone, Copy, Eq, PartialEq, Debug, Error)]
pub enum SendError {
    #[error("messages have been sent too fast on this channel")]
    MessagesSentTooFast,
    #[error("invalid redzone data, shared memory corruption detected")]
    InvalidRedzone,
}

#[derive(Clone, Copy)]
pub struct Context<'context>(&'context aos_context_t);

impl fmt::Debug for Context<'_> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.debug_struct("Context")
            .field("monotonic_event_time", &self.monotonic_event_time())
            .field("monotonic_remote_time", &self.monotonic_remote_time())
            .field("realtime_event_time", &self.realtime_event_time())
            .field("realtime_remote_time", &self.realtime_remote_time())
            .field("queue_index", &self.queue_index())
            .field("remote_queue_index", &self.remote_queue_index())
            .field("size", &self.data().map(|data| data.len()))
            .field("buffer_index", &self.buffer_index())
            .field("source_boot_uuid", &self.source_boot_uuid())
            .finish()
    }
}

impl<'context> Context<'context> {
    pub fn monotonic_event_time(self) -> MonotonicInstant {
        MonotonicInstant(self.0.monotonic_event_time)
    }

    pub fn monotonic_remote_time(self) -> MonotonicInstant {
        MonotonicInstant(self.0.monotonic_remote_time)
    }

    pub fn realtime_event_time(self) -> RealtimeInstant {
        RealtimeInstant(self.0.realtime_event_time)
    }

    pub fn realtime_remote_time(self) -> RealtimeInstant {
        RealtimeInstant(self.0.realtime_remote_time)
    }

    pub fn queue_index(self) -> u32 {
        self.0.queue_index
    }
    pub fn remote_queue_index(self) -> u32 {
        self.0.remote_queue_index
    }

    pub fn data(self) -> Option<&'context [u8]> {
        if self.0.data.is_null() {
            None
        } else {
            // SAFETY:
            //  * `u8` has no alignment requirements
            //  * It must be a single initialized flatbuffers buffer
            //  * The borrow in `self.0` guarantees it won't be modified for `'context`
            Some(unsafe { std::slice::from_raw_parts(self.0.data as *const u8, self.0.size) })
        }
    }

    pub fn buffer_index(self) -> i32 {
        self.0.buffer_index
    }

    pub fn source_boot_uuid(self) -> &'context Uuid {
        Uuid::from_bytes_ref(&self.0.source_boot_uuid)
    }
}

/// The type returned from [`EventLoopRuntime::on_run`], see there for details.
pub struct OnRun<'event_loop> {
    state: &'event_loop ExecutorState,
}

impl Future for &'_ OnRun<'_> {
    type Output = ();

    fn poll(self: Pin<&mut Self>, cx: &mut std::task::Context) -> Poll<()> {
        let state = self.state;
        state.check_polling();
        if state.is_running.get() {
            return Poll::Ready(());
        }
        // poll() uses a waker that does nothing.  Realtime applications can't allocate memory for it.
        if !cx.waker().will_wake(Waker::noop()) {
            state.waiting.borrow_mut().push(cx.waker().clone());
        }
        Poll::Pending
    }
}

/// Represents a `aos::monotonic_clock::time_point` in a natural Rust way. This
/// is intended to have the same API as [`std::time::Instant`], any missing
/// functionality can be added if useful.
#[repr(transparent)]
#[derive(Clone, Copy, Eq, PartialEq)]
pub struct MonotonicInstant(i64);

impl MonotonicInstant {
    /// `aos::monotonic_clock::min_time`, commonly used as a sentinel value.
    pub const MIN_TIME: Self = Self(i64::MIN);

    pub fn is_min_time(self) -> bool {
        self == Self::MIN_TIME
    }

    pub fn duration_since_epoch(self) -> Option<Duration> {
        if self.is_min_time() {
            None
        } else {
            Some(Duration::from_nanos(self.0.try_into().expect(
                "monotonic_clock::time_point should always be after the epoch",
            )))
        }
    }
}

impl Add<Duration> for MonotonicInstant {
    type Output = MonotonicInstant;

    fn add(self, rhs: Duration) -> Self::Output {
        Self(self.0 + i64::try_from(rhs.as_nanos()).unwrap())
    }
}

impl From<MonotonicInstant> for i64 {
    fn from(value: MonotonicInstant) -> Self {
        value.0
    }
}

impl fmt::Debug for MonotonicInstant {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        self.duration_since_epoch().fmt(f)
    }
}

#[repr(transparent)]
#[derive(Clone, Copy, Eq, PartialEq)]
pub struct RealtimeInstant(i64);

impl RealtimeInstant {
    /// `aos::monotonic_clock::min_time`, commonly used as a sentinel value.
    pub const MIN_TIME: Self = Self(i64::MIN);

    pub fn is_min_time(self) -> bool {
        self == Self::MIN_TIME
    }

    pub fn duration_since_epoch(self) -> Option<Duration> {
        if self.is_min_time() {
            None
        } else {
            Some(Duration::from_nanos(self.0.try_into().expect(
                "monotonic_clock::time_point should always be after the epoch",
            )))
        }
    }
}

impl From<RealtimeInstant> for i64 {
    fn from(value: RealtimeInstant) -> Self {
        value.0
    }
}

impl fmt::Debug for RealtimeInstant {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        self.duration_since_epoch().fmt(f)
    }
}

/// Stops an event loop, or a whole simulation, from the thread that it is on.
///
/// This works at any time, but doesn't wait for the event loop to stop.  Once the event loop is
/// gone, it does nothing.  A simulation also ignores it before it runs, but a `ShmEventLoop`
/// remembers it, and stops as soon as it does run.
///
/// To stop an event loop from another thread, use [`ThreadSafeExitHandle`].
#[derive(Clone)]
pub struct ExitHandle(Arc<ExitState>);

/// The same as [`ExitHandle`], but any thread can use it.  A signal handler can call
/// [`ThreadSafeExitHandle::exit_sync()`], but can't drop or close a handle.
///
/// Simulations don't have one of these, because they are single threaded on purpose.  Convert this
/// to an [`ExitHandle`] for code that stays on the event loop's thread, so that it also works in a
/// simulation.
#[derive(Clone)]
pub struct ThreadSafeExitHandle(ExitHandle);

// SAFETY: new()'s caller promises that any thread can exit the event loop.  ExitState keeps the
// event loop from being destroyed until that finishes.
unsafe impl Send for ThreadSafeExitHandle {}
unsafe impl Sync for ThreadSafeExitHandle {}

/// Owns the C++ handle, and counts who is using it.  This is instead of a mutex, because a signal
/// handler can't wait for one.  Only close() waits.
struct ExitState {
    /// This is a pointer, so ExitState can't leave its thread without ThreadSafeExitHandle.
    handle: *mut aos_exit_handle_t,
    /// How many calls to exit() are using the handle, plus CLOSED once close() has been called.
    users: AtomicUsize,
    /// If close() has to wait, the last user writes a byte here.  This is a pipe because a signal
    /// handler can write to one.
    done: (PipeReader, PipeWriter),
}

impl ExitState {
    const CLOSED: usize = 1 << (usize::BITS - 1);

    fn exit(&self) {
        // Once this is closed, users can only go down.
        let add_user = |users| (users & Self::CLOSED == 0).then_some(users + 1);
        if self
            .users
            .try_update(Ordering::SeqCst, Ordering::SeqCst, add_user)
            .is_err()
        {
            return;
        }
        // SAFETY: close() doesn't destroy the handle until this call is done.
        unsafe { aos_exit_handle_exit(self.handle) };
        if self.users.fetch_sub(1, Ordering::SeqCst) == Self::CLOSED + 1 {
            // This can't block, because it is the only byte that is ever written.
            let _ = (&self.done.1).write(&[0]);
        }
    }

    fn close(&self) {
        let users = self.users.fetch_or(Self::CLOSED, Ordering::SeqCst);
        if users & Self::CLOSED != 0 {
            return;
        }
        if users > 0 {
            (&self.done.0).read_exact(&mut [0]).unwrap();
        }
        // SAFETY: This owns the handle, and nothing is using it, or will use it again.
        unsafe { aos_exit_handle_destroy(self.handle) };
    }
}

impl Drop for ExitState {
    fn drop(&mut self) {
        self.close();
    }
}

impl From<ThreadSafeExitHandle> for ExitHandle {
    fn from(handle: ThreadSafeExitHandle) -> Self {
        handle.0
    }
}

impl ThreadSafeExitHandle {
    /// Takes ownership of an exit handle from the C API.
    ///
    /// # Safety
    ///
    /// The same as [`ExitHandle::new()`], and any thread must be able to exit with `inner`.
    pub unsafe fn new(inner: *mut aos_exit_handle_t) -> Self {
        // SAFETY: The caller makes the same promises.
        Self(unsafe { ExitHandle::new(inner) })
    }

    /// See [`ExitHandle::close()`].
    ///
    /// # Safety
    ///
    /// The same as [`ExitHandle::close()`].
    pub unsafe fn close(&self) {
        // SAFETY: The caller makes the same promises.
        unsafe { self.0.close() };
    }

    /// See [`ExitHandle::exit_sync()`].
    pub fn exit_sync(&self) {
        self.0.exit_sync();
    }

    /// See [`ExitHandle::exit()`].
    pub async fn exit(self) -> Never {
        self.0.exit().await
    }
}

impl ExitHandle {
    /// Takes ownership of an exit handle from the C API.
    ///
    /// # Safety
    ///
    /// `inner` must be a valid exit handle, and nothing else may use or destroy it.  Call
    /// [`ExitHandle::close()`] before destroying the event loop.
    pub unsafe fn new(inner: *mut aos_exit_handle_t) -> Self {
        Self(Arc::new(ExitState {
            handle: inner,
            users: AtomicUsize::new(0),
            done: std::io::pipe().expect("Failed to make a pipe"),
        }))
    }

    /// Makes this handle and its clones do nothing from now on.  This waits for any calls that are
    /// using the event loop.
    ///
    /// # Safety
    ///
    /// Only the owner of the event loop may call this, on the event loop's thread, right before
    /// destroying it.  If something else already called this, it wouldn't wait.
    pub unsafe fn close(&self) {
        self.0.close();
    }

    /// Exits the EventLoops represented by this handle. You probably want to immediately return
    /// from the context this is called in. Awaiting [`ExitHandle::exit`] instead of using this
    /// function is an easy way to do that.
    pub fn exit_sync(&self) {
        self.0.exit();
    }

    /// Exits the EventLoops represented by this handle, and never returns. Immediately awaiting
    /// this from a [`EventLoopRuntime::spawn`]ed task is usually what you want, it will ensure
    /// that no more code from that task runs.
    pub async fn exit(self) -> Never {
        self.exit_sync();
        pending().await
    }
}

pub struct ChannelPreallocatedAllocator<'a> {
    buffer: &'a mut [u8],
}

impl<'a> ChannelPreallocatedAllocator<'a> {
    pub fn new(buffer: &'a mut [u8]) -> Self {
        Self { buffer }
    }
}

#[derive(Debug, Error)]
#[error("Can't allocate more memory with a fixed size allocator")]
pub struct OutOfMemory;

unsafe impl flatbuffers::Allocator for ChannelPreallocatedAllocator<'_> {
    type Error = OutOfMemory;
    fn grow_downwards(&mut self) -> Result<(), Self::Error> {
        Err(OutOfMemory)
    }

    fn len(&self) -> usize {
        self.buffer.len()
    }
}

impl Deref for ChannelPreallocatedAllocator<'_> {
    type Target = [u8];

    fn deref(&self) -> &Self::Target {
        self.buffer
    }
}

impl DerefMut for ChannelPreallocatedAllocator<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.buffer
    }
}

/// Helper to check if a Node has a name.
pub fn node_has_name(node: &Node) -> bool {
    // SAFETY: `node` is a valid reference, and C++ doesn't hold onto it.
    unsafe { aos_configuration_node_has_name(node) }
}
