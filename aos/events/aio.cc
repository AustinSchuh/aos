#include "aos/events/aio.h"

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/events/aio_internal.h"
#ifndef _WIN32
#include "aos/events/aio_unix.h"
#endif
#include "aos/ipc_lib/thread_signal.h"
#include "aos/realtime.h"

namespace aos {
namespace {

// Returns a count that is different in a forked child.  Windows doesn't have
// fork().
size_t ForkCount() {
#ifdef _WIN32
  return 0;
#else
  return internal::ForkCount();
#endif
}

}  // namespace

void Aio::Impl::CheckNoRawRequestsInFlightOnFork() const {
  ABSL_CHECK(!HasRawRequestsInFlight())
      << ": a forked child touched an Aio with caller-submitted "
         "AsyncRead/AsyncWrite requests in flight at the fork.  A request "
         "is in flight until its callback has run: let it complete, or "
         "Cancel() it, and Poll() until the callback has been delivered "
         "before forking, or keep the child away from this Aio.";
}

Aio::~Aio() = default;

// The calls below that register, replace or remove something allocate or
// free on every backend, if only sometimes -- a freelist miss, a
// std::function capture, a registration table growing.  Something that only
// sometimes allocates only sometimes trips the realtime malloc hook, a
// data-dependent crash, so they are all illegal under realtime outright and
// say so here, once, for every backend.

void Aio::Run() { impl_->Run(); }

bool Aio::Poll(bool block) { return impl_->Poll(block); }

void Aio::Quit() { impl_->Quit(); }

bool Aio::should_run() const { return impl_->should_run(); }

Aio::ExternalWait Aio::PrepareToWait() {
  // The answer would be out of date before the callback returned.
  impl_->CheckNotInPoll("Aio::PrepareToWait()");
  ABSL_CHECK(impl_->wait_fd_fork_count_ == ForkCount())
      << ": Call Aio::WaitFd() before Aio::PrepareToWait(), and again after a "
         "fork()";
  ExternalWait wait = impl_->PrepareToWait();
  // A before-wait function can fork.  Then the child has to call WaitFd() again
  // before it waits.
  if (impl_->wait_fd_fork_count_ != ForkCount()) {
    wait.poll_now = true;
  }
  return wait;
}

FileDescriptor Aio::WaitFd() {
  // The first call can rebuild the kernel objects that Poll() is using.
  impl_->CheckNotInPoll("Aio::WaitFd()");
  // A forked child needs its own kernel objects before this returns one.
  impl_->CheckForFork();
  // Check this here instead of in the backends that need it, so that a program
  // which works with one backend works with all of them.
  if (impl_->wait_fd_fork_count_ != ForkCount()) {
    ABSL_CHECK(!impl_->HasRawRequestsInFlight())
        << ": Call Aio::WaitFd() before submitting AsyncRead/AsyncWrite";
    impl_->wait_fd_fork_count_ = ForkCount();
  }
  return impl_->WaitFd();
}

bool Aio::Impl::InPoll() const {
  ABSL_LOG(FATAL) << "This Aio backend can't be driven by another event loop";
}

void Aio::Impl::CheckNotInPoll(const char *function) const {
  ABSL_CHECK(!InPoll())
      << ": " << function
      << " reentered from inside a completion callback, a before-wait "
         "function, or a destructor the loop ran; call it from the outer loop, "
         "between Poll()s";
}

Aio::ExternalWait Aio::Impl::PrepareToWait() {
  ABSL_LOG(FATAL) << "This Aio backend can't be driven by another event loop";
}

FileDescriptor Aio::Impl::WaitFd() {
  ABSL_LOG(FATAL) << "This Aio backend can't be driven by another event loop";
}

void Aio::AsyncRead(FileDescriptor fd, std::span<char> buffer,
                    AsyncRequest *request) {
  impl_->AsyncRead(fd, buffer, request);
}

void Aio::AsyncWrite(FileDescriptor fd, std::span<const char> buffer,
                     AsyncRequest *request) {
  impl_->AsyncWrite(fd, buffer, request);
}

void Aio::Cancel(AsyncRequest *request) { impl_->Cancel(request); }

Aio::BeforeWaitId Aio::BeforeWait(std::function<void()> function) {
  aos::CheckNotRealtime();
  return impl_->BeforeWait(std::move(function));
}

void Aio::RemoveBeforeWait(BeforeWaitId id) {
  aos::CheckNotRealtime();
  impl_->RemoveBeforeWait(id);
}

void Aio::OnReadable(FileDescriptor fd, std::function<void()> callback) {
  aos::CheckNotRealtime();
  impl_->OnReadable(fd, std::move(callback));
}

void Aio::OnError(FileDescriptor fd, std::function<void()> callback) {
  aos::CheckNotRealtime();
  impl_->OnError(fd, std::move(callback));
}

void Aio::OnWritable(FileDescriptor fd, std::function<void()> callback) {
  aos::CheckNotRealtime();
  impl_->OnWritable(fd, std::move(callback));
}

void Aio::OnEvents(FileDescriptor fd, std::function<void(uint32_t)> callback) {
  aos::CheckNotRealtime();
  impl_->OnEvents(fd, std::move(callback));
}

void Aio::DeleteFd(FileDescriptor fd) {
  aos::CheckNotRealtime();
  impl_->DeleteFd(fd);
}

void Aio::ForgetClosedFd(FileDescriptor fd) {
  aos::CheckNotRealtime();
  impl_->ForgetClosedFd(fd);
}

void Aio::EnableWritable(FileDescriptor fd) { impl_->EnableWritable(fd); }

void Aio::DisableWritable(FileDescriptor fd) { impl_->DisableWritable(fd); }

void Aio::SetEvents(FileDescriptor fd, uint32_t events) {
  impl_->SetEvents(fd, events);
}

void Aio::RegisterThreadSignalReceiver(ipc_lib::ThreadSignalReceiver *receiver,
                                       std::function<void()> callback) {
  aos::CheckNotRealtime();
  impl_->RegisterThreadSignalReceiver(receiver, std::move(callback));
}

void Aio::UnregisterThreadSignalReceiver(
    ipc_lib::ThreadSignalReceiver *receiver) {
  aos::CheckNotRealtime();
  impl_->UnregisterThreadSignalReceiver(receiver);
  // The receiver's hold on its thread ends with its registration, not with
  // the receiver (UnregisteredReceiverFreesItsThreadWhileAlive).
  receiver->ReleaseThread();
}

void Aio::ConsumeThreadSignalReceiver(ipc_lib::ThreadSignalReceiver *receiver) {
  impl_->ConsumeThreadSignalReceiver(receiver);
}

Aio::Timer::Timer(Aio *aio) {
  aos::CheckNotRealtime();
  state_ = aio->impl_->MakeTimerState();
  state_->aio = aio;
  state_->Initialize();
}

Aio::Timer::~Timer() {
  aos::CheckNotRealtime();
  if (state_ != nullptr) {
    Aio *aio = state_->aio;
    aio->impl_->DestroyTimerState(std::move(state_));
  }
}

void Aio::Timer::Schedule(aos::monotonic_clock::time_point deadline,
                          CompletionCallback callback, void *context) {
  state_->Schedule(deadline, callback, context);
}

void Aio::Timer::Cancel() { state_->Cancel(false); }

}  // namespace aos
