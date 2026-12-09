// The Aio contract suite, run against the backends that own their own loop.
//
// The bodies are in aio_test_lib.cc, compiled once into
// //aos/events:aio_test_lib.  This file only says which backends to run them
// against.  See aio_test_lib.h for why the two are separate.

#include <vector>

#include "gtest/gtest.h"

#include "aos/events/aio_test_lib.h"

namespace aos::testing {
namespace {

std::unique_ptr<TestAioDriver> MakeHosting() {
  return std::make_unique<HostingAioDriver>();
}

#ifndef _WIN32
std::unique_ptr<TestAioDriver> MakeExternal() {
  return std::make_unique<ExternalAioDriver>();
}
#endif

// The backends this platform has.  --aio_backend is fatal on any name the
// platform has no backend for (see UnknownBackendDies).
std::vector<AioBackend> Backends() {
#if defined(__linux__)
  return {
      AioBackend{.name = "io_uring",
                 .make = &MakeHosting,
                 .timers_are_descriptors = false,
                 .is_io_uring = true},
      AioBackend{.name = "epoll", .make = &MakeHosting},
  };
#elif defined(_WIN32)
  return {AioBackend{.name = "iocp", .make = &MakeHosting}};
#else
  return {AioBackend{
      .name = "kqueue", .make = &MakeHosting, .timers_are_descriptors = false}};
#endif
}

// The same backends, driven by another event loop.
std::vector<AioBackend> ExternalBackends() {
#ifdef _WIN32
  return {};
#else
  std::vector<AioBackend> result = Backends();
  for (AioBackend &backend : result) {
    backend.make = &MakeExternal;
    backend.driven_externally = true;
  }
  return result;
#endif
}

// io_uring's own behavior.  Empty everywhere else, which instantiates the
// suite with no parameters -- gtest is told that is deliberate below.
std::vector<AioBackend> IoUringBackend() {
  std::vector<AioBackend> result;
  for (const AioBackend &backend : Backends()) {
    if (backend.is_io_uring) result.push_back(backend);
  }
  return result;
}

}  // namespace

INSTANTIATE_TEST_SUITE_P(AioBackends, AioTest, ::testing::ValuesIn(Backends()),
                         &BackendTestName);

INSTANTIATE_TEST_SUITE_P(ExternalAioBackends, AioTest,
                         ::testing::ValuesIn(ExternalBackends()),
                         &BackendTestName);

INSTANTIATE_TEST_SUITE_P(IoUring, AioIoUringTest,
                         ::testing::ValuesIn(IoUringBackend()),
                         &BackendTestName);

// Every platform but Linux has no io_uring, so AioIoUringTest is instantiated
// with nothing there.  That is the point of the suite -- these are io_uring's
// contract, not one the others fail to meet -- so tell gtest rather than have
// it warn about a suite nobody instantiated.  Not where io_uring is one of
// the backends, where an empty suite can only be a bug.
#if !defined(__linux__) || defined(AOS_EPOLL_ONLY)
GTEST_ALLOW_UNINSTANTIATED_PARAMETERIZED_TEST(AioIoUringTest);
#endif
}  // namespace aos::testing
