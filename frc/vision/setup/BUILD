load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//aos:config.bzl", "aos_config")
load("//aos/flatbuffers:generate.bzl", "static_flatbuffer")

package(default_visibility = ["//visibility:public"])

# These set up which robot this is, and the constants it runs with.  Those are
# from its entry in constants.json.  Until it has one, they are the settings for
# its cameras' model, without any calibrations.

static_flatbuffer(
    name = "robot_setup_fbs",
    srcs = ["robot_setup.fbs"],
    deps = ["//frc/vision:camera_status_fbs"],
)

static_flatbuffer(
    name = "robot_setup_status_fbs",
    srcs = ["robot_setup_status.fbs"],
    deps = ["//frc/vision:camera_status_fbs"],
)

cc_library(
    name = "robot_constants",
    srcs = ["robot_constants.cc"],
    hdrs = ["robot_constants.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_setup_fbs",
        ":robot_setup_status_fbs",
        "//aos:flatbuffer_merge",
        "//aos:flatbuffers",
        "//aos:json_to_flatbuffer",
        "//aos/util:file",
        "//frc/vision:camera_constants_fbs",
        "//frc/vision:camera_constants_list_fbs",
        "//frc/vision/camera:camera_status",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

# Lets a program wait for its calibrations, on a robot which may not have them
# yet.
cc_library(
    name = "wait_for_calibrations",
    srcs = ["wait_for_calibrations.cc"],
    hdrs = ["wait_for_calibrations.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_constants",
        "//aos:configuration",
        "//aos/events:shm_event_loop",
        "//frc/vision:camera_constants_fbs",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_test(
    name = "robot_constants_test",
    srcs = ["robot_constants_test.cc"],
    data = [
        "//frc/vision:aos_config",
        "//frc/vision:constants.json",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_constants",
        ":wait_for_calibrations",
        "//aos:configuration",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:tmpdir",
        "//aos/util:file",
    ],
)

cc_library(
    name = "robot_setup_lib",
    srcs = ["robot_setup_lib.cc"],
    hdrs = ["robot_setup_lib.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_constants",
        ":robot_setup_fbs",
        ":robot_setup_status_fbs",
        "//aos:configuration",
        "//aos:flatbuffer_merge",
        "//aos:flatbuffers",
        "//aos/events:event_loop",
        "//aos/starter:starter_fbs",
        "//aos/starter:starter_rpc_fbs",
        "//frc/vision:camera_constants_fbs",
        "//frc/vision:camera_constants_list_fbs",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_binary(
    name = "robot_setup",
    srcs = ["robot_setup.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_setup_lib",
        "//aos:configuration",
        "//aos:init",
        "//aos:json_to_flatbuffer",
        "//aos/events:shm_event_loop",
        "//aos/network:team_number",
        "//aos/util:file",
        "@com_google_absl//absl/flags:flag",
    ],
)

aos_config(
    name = "robot_setup_test_config",
    src = "robot_setup_test_config_source.json",
    flatbuffers = [
        ":robot_setup_fbs",
        ":robot_setup_status_fbs",
        "//aos/starter:starter_fbs",
        "//aos/starter:starter_rpc_fbs",
        "//frc/vision:camera_constants_fbs",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = ["//aos/events:aos_config"],
)

cc_test(
    name = "robot_setup_test",
    srcs = ["robot_setup_test.cc"],
    data = [":robot_setup_test_config"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_setup_lib",
        "//aos:json_to_flatbuffer",
        "//aos/events:simulated_event_loop",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:tmpdir",
        "//aos/util:file",
        "@com_google_absl//absl/strings",
    ],
)
