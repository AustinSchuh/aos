load("//tools/rust:defs.bzl", "rust_binary", "rust_library")

package(default_visibility = ["//visibility:public"])

# The vision robot's web server.  This is robot_server, and it also runs
# calibration_server while the vision page uses it.  See lib.rs.
rust_library(
    name = "vision_server_lib",
    srcs = [
        "lib.rs",
        "session.rs",
    ],
    crate_name = "vision_server",
    test_data = ["//frc/vision/calibration:calibration_server_test_config"],
    test_deps = [
        "//aos:flatbuffers_rs",
        "//aos:test_init_rs",
        "//aos/events:simulated_event_loop_rs",
        "//aos/testing:path_rs",
        "@crate_index//:futures",
    ],
    deps = [
        "//aos:configuration_rs",
        "//aos:configuration_rust_fbs",
        "//aos/events:event_loop_c_rs",
        "//aos/events:event_loop_runtime",
        "//aos/events:tokio_event_loop_rs",
        "//aos/network/robot_server:robot_server_lib",
        "@crate_index//:clap",
        "@crate_index//:log",
        "@crate_index//:serde_json",
        "@crate_index//:tokio",
    ],
)

_BINARY_DEPS = [
    ":vision_server_lib",
    "//aos:init_rs",
]

rust_binary(
    name = "vision_server",
    srcs = ["main.rs"],
    crate_name = "vision_server_main",
    deps = _BINARY_DEPS,
)

# robot_downloader deploys this.  See robot_server.stripped.
rust_binary(
    name = "vision_server.stripped",
    srcs = ["main.rs"],
    crate_name = "vision_server_main",
    rustc_flags = ["-Cstrip=symbols"],
    deps = _BINARY_DEPS,
)
