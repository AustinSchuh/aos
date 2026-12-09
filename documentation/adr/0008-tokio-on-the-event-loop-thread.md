# ADR 0008: Tokio as a guest on the event loop's thread, driven by its Aio

## Status

Accepted. This works on Linux, with both io_uring and epoll. It's written for macOS, but we haven't tested it there. It doesn't support Windows yet.

## Context

We want to use Rust's async libraries in AOS processes. The robot's web server (ADR 0007) uses axum and hyper for HTTP, rustls for TLS, and tungstenite for websockets. Almost all of these libraries are built on tokio, and many need a tokio runtime to be running.

Every AOS watcher, fetcher, sender and timer belongs to its event loop's thread. Other threads can't use them.

AOS already has an async API for Rust applications, `EventLoopRuntime`. The same application runs on a `ShmEventLoop` or in a simulation, because each one is a backend for that API. But those backends can only wait for AOS objects, so they can't run code that uses tokio.

Tokio could run on its own thread, with queues to the AOS thread. But then every request that uses AOS costs two context switches. It also wouldn't work in simulation, because the tokio thread doesn't know about simulated time.

## Decision

1. **Tokio and AOS share one thread.** Tokio runs the outer loop, and calls AOS when AOS has work to do.
2. **`Aio` lets another event loop drive it.** `WaitFd()` and `PrepareToWait()` tell the outer loop what to wait for. `Poll(false)` does the work.
3. **Applications keep using `EventLoopRuntime`.** Tokio is another backend for it, in the `aos_events_tokio` crate. An application that already uses `EventLoopRuntime` runs on it without changes, and can start to use tokio.
4. **Simulation works too.** Simulated time only advances once every ready task has run. So a task sees the time of the event that woke it.
5. **Realtime processes don't use tokio.** This is for things like web servers and tools.
6. **Windows can be added later**, without changing the design.

## Design

```
               one thread
  +--------------------------------------------------------------+
  |  tokio                                                       |
  |    tasks: HTTP, TLS, websockets, MCP ...                     |
  |      |                                          ^            |
  |      | use fetchers, senders, timers            | wake tasks |
  |      v                                          |            |
  |  Aio --> AOS callbacks: watchers, timers, simulated events   |
  +--------------------------------------------------------------+
```

For example, a browser asks for a channel's latest message. A task accepts the connection, parses the request, calls a fetcher, and writes the reply. All of that happens on one thread.

A task can also stream a channel to a browser. It waits for a message, fetches it, and writes it to a websocket. If the browser is slow, the task decides whether to wait or to skip messages.

### Driving an `Aio` from another event loop

The outer loop repeats these steps:

1. Call `PrepareToWait()`. It returns either a deadline, or that there is more to do now.
2. Take a turn. If there is nothing else to do, wait until `WaitFd()` is readable, or until the deadline.
3. Call `Poll(false)`. It runs at most one callback.

This splits a blocking `Poll()` in two. `PrepareToWait()` does the part before the wait, and `Poll(false)` does the part after it.

`WaitFd()` returns the fd of the io_uring ring, the epoll or the kqueue.

### io_uring

AOS normally creates its ring with `DEFER_TASKRUN`. The kernel then holds on to finished requests until the thread asks for them, which it does when it waits on the ring. With tokio, the thread waits on tokio's epoll instead. So it never asks, and the ring's fd never becomes readable.

`WaitFd()` fixes this by switching the ring to `COOP_TASKRUN`. Then, a finished request wakes the thread wherever it is waiting, and the ring's fd becomes readable. Switching rebuilds the ring, so `WaitFd()` has to be called before any `AsyncRead()` or `AsyncWrite()`.

This loses `DEFER_TASKRUN`'s batching. That is fine for a process that isn't realtime. Realtime processes still use `DEFER_TASKRUN`.

### The tokio backend

`aos_events_tokio` has its own `ShmEventLoop` and `Simulation`. They set up applications the same way as the ones without tokio. The application chooses its backend when it starts, and the rest of its code is the same.

The tests for the `EventLoopRuntime` API are shared. Every backend has to pass them, with and without tokio. This is like `event_loop_param_test` for the C++ API.

An `EventLoopRuntime` application is one async task. Without tokio, each AOS event polls that task directly. With tokio, the task is part of a tokio task. When it waits for a message or a timer, it registers tokio's waker, and the next AOS event wakes it. Then tokio polls it, like any other task.

This also gives the application's task access to tokio's sockets, timers and `spawn_local()`:

- **Work that uses AOS** belongs in the application's own task. It can wait for many things at once, with `select!` or `FuturesUnordered`.
- **Work that doesn't use AOS**, like a websocket session, can be a separate tokio task.
- **Work on other threads**, like reading files, wakes a task on this thread through tokio, the same as in any other tokio program. AOS objects aren't `Send`, so the compiler doesn't let other threads use them.

Async code often drops a task before it finishes, along with its fetchers and senders. AOS can't destroy those while the event loop is running. So `EventLoopRuntime` keeps the dropped ones until it stops, with every backend.

### In a process

A tokio task drives the `Aio` of a `ShmEventLoop`. It runs up to 64 callbacks at a time, and then lets the other tasks run.

Other tasks can schedule AOS timers and send messages while that task is waiting. So right before tokio sleeps, it calls a hook which calls `PrepareToWait()` again. If there is new work or an earlier deadline, the hook wakes the task that drives the `Aio`.

### In simulation

The same hook runs the simulation. Tokio only calls it when no task is ready, which is what keeps simulated time from getting ahead of the tasks:

1. The hook runs simulated events one at a time, until one wakes a task.
2. Tokio runs that task. The simulated time is still the time of the event.
3. When no task is ready again, tokio calls the hook, and it continues with the next event.

The hook also stops after 64 events, so that tokio can check its sockets. Network traffic happens in real time, even in simulation.

`SimulatedEventLoopFactory::Run()` waits for events itself, so it can't be used here. `StartExternalRun()` and `FinishExternalRun()` do the parts of `Run()` before and after that.

Rust programs use `Simulation` for this. C++ programs use `TokioSimulation`, which can add Rust applications to a simulation with C++ ones. It's how `robot_server_replay` replays a log with the web server running.

### Windows

Windows' I/O completion ports don't have an fd that another event loop can wait for. Supporting Windows will take a second thread, which waits on the port and wakes tokio.

## Consequences

Positive:

- Libraries that use tokio work in AOS processes without changes.
- Using AOS from a tokio task is a function call, not two context switches.
- Applications have one API to learn. Moving one to tokio only changes how it starts.
- The same code runs on the robot, in simulation, and with a replayed log.

Trade-offs:

- Every AOS event wakes everything in the process that is waiting for AOS, and not only the task it is for. `EventLoopRuntime` works this way without tokio too.
- `spawn_local()` only takes tasks that don't borrow anything. So a task that needs the event loop's clock has to be part of the application's own task.
- Reading files uses tokio's thread pool. In simulation, the timing of that can change from run to run.
- A simulation that tokio drives returns to the `Aio` after every event. `Run()` doesn't have to at an infinite replay rate, so it's faster.
- It doesn't work on Windows yet.

## Alternatives considered

- **Two threads joined by queues.** This costs two context switches for each request, and doesn't work in simulation.
- **A separate API for using AOS from tokio tasks.** We built this first. Applications had to be written for either tokio or `EventLoopRuntime`, and each fetcher, sender, watcher and timer had two implementations.
- **Libraries that don't need tokio**, like hyper by itself, on an AOS executor. Some of what we need only works with tokio, like serving files. We would have this problem again with each new library.
- **AOS as the outer loop, calling tokio.** Tokio doesn't have a way to run its ready tasks without blocking, or to ask when its next timer is.
- **Tokio using `Aio` for its I/O.** Tokio doesn't let you replace its I/O driver. We would have to maintain a fork.
- **Keeping `DEFER_TASKRUN`, and registering an eventfd with the ring.** The eventfd is signaled 20 to 40 ms late when the event came from another eventfd, like for `Quit()`.
- **Running the simulation from a task, like in a process.** Simulated time got hundreds of seconds ahead of the tasks that the events had woken.
- **Running many simulated events in each callback**, like `Run()` does at an infinite replay rate. A task that was only waiting for a socket never ran, so the simulation never ended.

## Verification

On an Orin with a 6.18 realtime kernel, and on a desktop with a 7.1 kernel:

- `aio_test` runs all of its tests a second time with another event loop doing the waiting. It uses the same calls as tokio, on io_uring and on epoll.
- `event_loop_runtime_test_lib.rs` has the shared tests for `EventLoopRuntime`. They run on shared memory and in simulation, each with and without tokio.
- The tests in `tokio_event_loop.rs` run the same applications, `ping_lib` and `pong_lib`, in a simulation with and without tokio. Every message has to arrive in the same order, at the same simulated time. They also check applications that wait for AOS and sockets at once.
- `ExternalRunMatchesRun` checks that a simulation gives the same results as with `Run()`.

Still to do:

- Run these tests on macOS.
- Measure how much slower a long replay is with tokio than with `Run()`.

## References

- ADR 0001 (io_uring), ADR 0002 (kqueue), ADR 0003 (Windows) and ADR 0007 (the web server).
- `aos/events/aio.h`, `aos/events/event_loop_runtime.rs`, `aos/events/tokio_event_loop.rs` and `aos/events/tokio_simulation.h`.
- [tokio-uring](https://github.com/tokio-rs/tokio-uring), which also drives an io_uring ring from tokio's thread.
