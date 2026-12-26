load("//tools/rust:defs.bzl", "rust_binary", "rust_library")

package(default_visibility = ["//visibility:public"])

# The parts that don't use GStreamer.  They build and test on any platform.  See
# core.rs.
rust_library(
    name = "camera_streamer_core",
    srcs = [
        "annotations.rs",
        "core.rs",
        "draw.rs",
        "frame.rs",
        "join.rs",
        "overlay.rs",
        "signalling.rs",
        "tag_box.rs",
    ],
    crate_root = "core.rs",
    deps = [
        "//frc/vision:camera_constants_rust_fbs",
        "//frc/vision:detector_calibration_rust_fbs",
        "//frc/vision:target_map_rust_fbs",
        "@aos_flatbuffers//rust:flatbuffers",
        "@com_github_foxglove_schemas//:schemas_rust_fbs",
        "@crate_index//:serde_json",
    ],
)

# Streams the cameras to the browser over WebRTC.  See lib.rs.  Running a real
# pipeline needs GStreamer's x264 (or vpx), webrtc and nice plugins.
rust_library(
    name = "camera_streamer_lib",
    srcs = [
        "lib.rs",
        "pipeline.rs",
        "server.rs",
        "streamer.rs",
    ],
    crate_name = "camera_streamer",
    target_compatible_with = ["@platforms//os:linux"],
    # The tests run a real pipeline on the sysroot's GStreamer, like the page's
    # end-to-end test.  This sets the library path.  The test sets the plugin
    # path itself, in streamer.rs.
    test_data = ["@amd64_debian_sysroot//:sysroot_files"],
    test_env = {
        "LD_LIBRARY_PATH": "../amd64_debian_sysroot+/usr/lib/x86_64-linux-gnu:../amd64_debian_sysroot+/lib/x86_64-linux-gnu",
    },
    deps = [
        ":camera_streamer_core",
        "//aos:configuration_rust_fbs",
        "//aos:flatbuffers_rs",
        "//aos/events:event_loop_c_rs",
        "//aos/events:event_loop_runtime",
        "//aos/events:tokio_event_loop_rs",
        "//frc/vision:vision_rust_fbs",
        "@aos_flatbuffers//rust:flatbuffers",
        "@crate_index//:anyhow",
        "@crate_index//:clap",
        "@crate_index//:env_logger",
        "@crate_index//:futures",
        "@crate_index//:gstreamer",
        "@crate_index//:gstreamer-app",
        "@crate_index//:gstreamer-sdp",
        "@crate_index//:gstreamer-video",
        "@crate_index//:gstreamer-webrtc",
        "@crate_index//:libc",
        "@crate_index//:log",
        "@crate_index//:tokio",
        "@crate_index//:tokio-tungstenite",
    ],
)

_BINARY_DEPS = [
    ":camera_streamer_lib",
    "//aos:configuration_rs",
    "//aos:configuration_rust_fbs",
    "//aos:flatbuffers_rs",
    "//aos:init_rs",
    "//aos/events:shm_event_loop_rs",
    "//aos/events:tokio_event_loop_rs",
    "//frc/vision:vision_rust_fbs",
    "@aos_flatbuffers//rust:flatbuffers",
    "@crate_index//:anyhow",
    "@crate_index//:clap",
    "@crate_index//:futures",
    "@crate_index//:gstreamer",
    "@crate_index//:log",
    "@crate_index//:tokio",
    "@crate_index//:tokio-tungstenite",
]

rust_binary(
    name = "camera_streamer",
    srcs = ["main.rs"],
    deps = _BINARY_DEPS,
)

# robot_downloader deploys a .stripped version of every binary. cc_binary makes
# one implicitly, but rust_binary doesn't.
rust_binary(
    name = "camera_streamer.stripped",
    srcs = ["main.rs"],
    crate_name = "camera_streamer_main",
    rustc_flags = ["-Cstrip=symbols"],
    deps = _BINARY_DEPS,
)
