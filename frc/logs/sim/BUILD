load("@rules_cc//cc:cc_binary.bzl", "cc_binary")

# A robot that logs, simulated, to try the log page and logs_server without one.
# See logs_robot_sim.cc.
cc_binary(
    name = "logs_robot_sim",
    testonly = True,
    srcs = ["logs_robot_sim.cc"],
    data = [
        "//aos/network/robot_server:testdata/ca.crt",
        "//aos/network/robot_server:testdata/server-a.key",
        "//aos/network/robot_server:testdata/server-a-chain.crt",
        "//frc/logs:log_manager",
        "//frc/logs:www",
        "//frc/vision:aos_config",
    ],
    target_compatible_with = ["//tools/platforms/rust:has_support"],
    deps = [
        "//aos:configuration",
        "//aos:flatbuffer_merge",
        "//aos:init",
        "//aos/events:simulated_event_loop",
        "//aos/events:tokio_simulation",
        "//aos/logging:log_message_fbs",
        "//aos/starter:starter_fbs",
        "//aos/util:filesystem_fbs",
        "//frc/input:joystick_state_fbs",
        "//frc/input:robot_state_fbs",
        "//frc/logs:log_manager_lib",
        "//frc/vision:vision_fbs",
        "//frc/vision/camera:image_logger_lib",
        "//frc/vision/server:vision_server_lib",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
        "@com_google_absl//absl/time",
    ],
)
