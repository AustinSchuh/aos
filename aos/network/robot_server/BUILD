load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("//tools/rust:defs.bzl", "rust_binary", "rust_library")

package(default_visibility = ["//visibility:public"])

# The robot's HTTPS server.  See lib.rs and
# documentation/adr/0007-robot-web-server-tls-mcp-logs.md.
rust_library(
    name = "robot_server_lib",
    srcs = [
        "api.rs",
        "lib.rs",
    ],
    crate_name = "robot_server",
    test_data = glob(["testdata/*"]),
    test_deps = [
        "//aos/testing:path_rs",
        "@crate_index//:tower",
    ],
    deps = [
        "//aos:configuration_rs",
        "//aos:configuration_rust_fbs",
        "//aos:flatbuffers_rs",
        "//aos/events:event_loop_c_rs",
        "//aos/events:event_loop_runtime",
        "//aos/events:tokio_event_loop_rs",
        "@crate_index//:anyhow",
        "@crate_index//:axum",
        "@crate_index//:clap",
        "@crate_index//:futures",
        "@crate_index//:hyper",
        "@crate_index//:hyper-util",
        "@crate_index//:libc",
        "@crate_index//:log",
        "@crate_index//:rustls",
        "@crate_index//:rustls-pki-types",
        "@crate_index//:serde_json",
        "@crate_index//:tokio",
        "@crate_index//:tokio-rustls",
        "@crate_index//:tokio-tungstenite",
        "@crate_index//:tower-http",
    ],
)

_BINARY_DEPS = [
    ":robot_server_lib",
    "//aos:configuration_rs",
    "//aos:flatbuffers_rs",
    "//aos:init_rs",
    "//aos/events:shm_event_loop_rs",
    "//aos/events:tokio_event_loop_rs",
    "@crate_index//:clap",
    "@crate_index//:libc",
    "@crate_index//:log",
    "@crate_index//:tokio",
]

rust_binary(
    name = "robot_server",
    srcs = ["main.rs"],
    deps = _BINARY_DEPS,
)

# robot_downloader deploys the .stripped version of each binary.  cc_binary
# creates that target implicitly, but rust_binary doesn't.
rust_binary(
    name = "robot_server.stripped",
    srcs = ["main.rs"],
    crate_name = "robot_server_main",
    rustc_flags = ["-Cstrip=symbols"],
    deps = _BINARY_DEPS,
)

# Replays a log with robot_server and web_proxy running, to use the robot's
# pages and /api with a log.  See robot_server_replay.cc.
cc_binary(
    name = "robot_server_replay",
    srcs = ["robot_server_replay.cc"],
    target_compatible_with = ["//tools/platforms/rust:has_support"],
    deps = [
        ":robot_server_lib",
        "//aos:configuration",
        "//aos:flatbuffer_merge",
        "//aos:init",
        "//aos/events:simulated_event_loop",
        "//aos/events:tokio_simulation",
        "//aos/events/logging:log_reader",
        "//aos/network:web_proxy",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)
