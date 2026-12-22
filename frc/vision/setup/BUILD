load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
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

cc_library(
    name = "robot_constants",
    srcs = ["robot_constants.cc"],
    hdrs = ["robot_constants.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":robot_setup_fbs",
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
