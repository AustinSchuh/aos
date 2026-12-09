#include "aos/events/tokio_simulation.h"

#include <chrono>

#include "gtest/gtest.h"

#include "aos/configuration.h"
#include "aos/network/testing_time_converter.h"
#include "aos/testing/path.h"
#include "aos/testing/ping_pong/ping_generated.h"

extern "C" {

struct PingSeen {
  int32_t value;
  int64_t monotonic_now_ns;
};

struct SocketCounts {
  int32_t connected;
  int32_t pings;
  int32_t dropped;
};

// Implemented in tokio_simulation_test_lib.rs.
aos_rust_application_t *tokio_simulation_test_watch_pings(
    aos_event_loop_t *event_loop, PingSeen *seen);
aos_rust_application_t *tokio_simulation_test_use_sockets(
    aos_event_loop_t *event_loop, SocketCounts *counts);
}

namespace aos::testing {
namespace {

namespace chrono = std::chrono;

class TokioSimulationTest : public ::testing::Test {
 protected:
  TokioSimulationTest()
      : config_(configuration::ReadConfig(
            ArtifactPath("aos/testing/ping_pong/pingpong_config.json"))),
        factory_(&config_.message()) {}

  FlatbufferDetachedBuffer<Configuration> config_;
  SimulatedEventLoopFactory factory_;
};

// Tests a simulation with a C++ application and a Rust one.  The C++
// application sends a ping after one simulated second.  The Rust application's
// tokio task has to get it at exactly that simulated time.
TEST_F(TokioSimulationTest, RunsRustTasksOnSimulatedTime) {
  std::unique_ptr<EventLoop> sender_loop = factory_.MakeEventLoop("sender");
  Sender<examples::Ping> sender =
      sender_loop->MakeSender<examples::Ping>("/test");
  TimerHandler *timer = sender_loop->AddTimer([&]() {
    auto builder = sender.MakeBuilder();
    examples::Ping::Builder ping = builder.MakeBuilder<examples::Ping>();
    ping.add_value(7);
    builder.CheckOk(builder.Send(ping.Finish()));
  });
  // Timing reports keep a simulation going forever, so end it after the ping.
  TimerHandler *exit = sender_loop->AddTimer([&]() { factory_.Exit(); });
  sender_loop->OnRun([&]() {
    timer->Schedule(sender_loop->monotonic_now() + chrono::seconds(1));
    exit->Schedule(sender_loop->monotonic_now() + chrono::seconds(2));
  });

  std::unique_ptr<EventLoop> rust_loop = factory_.MakeEventLoop("rust");
  PingSeen seen{.value = -1, .monotonic_now_ns = -1};
  const RustApplication rust_application(
      tokio_simulation_test_watch_pings(ForRust(rust_loop.get()), &seen));
  RunOnTokio(&factory_);

  EXPECT_EQ(seen.value, 7);
  EXPECT_EQ(seen.monotonic_now_ns,
            (monotonic_clock::epoch() + chrono::seconds(1))
                .time_since_epoch()
                .count());
}

// Tests destroying a Rust application that never ran.
TEST_F(TokioSimulationTest, DestroysUnrunApplications) {
  std::unique_ptr<EventLoop> rust_loop = factory_.MakeEventLoop("rust");
  PingSeen seen{.value = -1, .monotonic_now_ns = -1};
  const RustApplication rust_application(
      tokio_simulation_test_watch_pings(ForRust(rust_loop.get()), &seen));
}

// Tests Rust applications which are made when a node starts up, and destroyed
// when it shuts down.  They have to be able to use tokio after each reboot, and
// their tasks have to stop with them.
TEST(TokioSimulationRebootTest, StartupAndShutdown) {
  const FlatbufferDetachedBuffer<Configuration> config =
      configuration::ReadConfig(
          ArtifactPath("aos/testing/ping_pong/"
                       "multinode_pingpong_test_split_config.json"));
  message_bridge::TestingTimeConverter time(
      configuration::NodesCount(&config.message()));

  // The factory calls OnShutdown() when it is destroyed, so these have to
  // outlive it.
  SocketCounts counts{.connected = 0, .pings = 0, .dropped = 0};
  int starts = 0;
  int pings_before_reboot = 0;
  std::unique_ptr<EventLoop> rust_loop;
  RustApplication rust_application;

  SimulatedEventLoopFactory factory(&config.message());
  factory.SetTimeConverter(&time);
  time.StartEqual();
  time.RebootAt(0, distributed_clock::epoch() + chrono::seconds(1));
  // The sockets work in real time.
  factory.SetRealtimeReplayRate(1.0);

  // Sends pings.
  struct Pinger {
    explicit Pinger(EventLoop *event_loop)
        : sender(event_loop->MakeSender<examples::Ping>("/test")) {
      TimerHandler *timer = event_loop->AddTimer([this]() {
        auto builder = sender.MakeBuilder();
        builder.CheckOk(
            builder.Send(builder.MakeBuilder<examples::Ping>().Finish()));
      });
      event_loop->OnRun([timer, event_loop]() {
        timer->Schedule(event_loop->monotonic_now(), chrono::milliseconds(100));
      });
    }
    Sender<examples::Ping> sender;
  };

  NodeEventLoopFactory *pi1 = factory.GetNodeEventLoopFactory("pi1");
  pi1->OnStartup([&]() {
    ++starts;
    pings_before_reboot = counts.pings;
    pi1->AlwaysStart<Pinger>("pinger");
    rust_loop = pi1->MakeEventLoop("rust");
    // This uses tokio's sockets and spawn_local(), which panic if tokio isn't
    // running.  It only counts as connected once tokio has run its sockets.
    rust_application.reset(
        tokio_simulation_test_use_sockets(ForRust(rust_loop.get()), &counts));
  });
  pi1->OnShutdown([&]() {
    EXPECT_EQ(counts.connected, starts);
    EXPECT_EQ(counts.dropped, starts - 1);
    rust_application.reset();
    EXPECT_EQ(counts.dropped, starts);
    rust_loop.reset();
  });

  std::unique_ptr<EventLoop> pi2 = factory.MakeEventLoop(
      "exit", configuration::GetNode(factory.configuration(), "pi2"));
  TimerHandler *exit = pi2->AddTimer([&]() { factory.Exit(); });
  exit->Schedule(monotonic_clock::epoch() + chrono::seconds(2));
  RunOnTokio(&factory);

  EXPECT_EQ(starts, 2);
  EXPECT_EQ(counts.connected, 2);
  EXPECT_GT(pings_before_reboot, 5);
  EXPECT_GT(counts.pings, pings_before_reboot + 5);
  EXPECT_EQ(counts.dropped, 1);
}

}  // namespace
}  // namespace aos::testing
