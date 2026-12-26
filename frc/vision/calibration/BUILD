load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//aos:config.bzl", "aos_config")

cc_binary(
    name = "modify_extrinsics",
    srcs = [
        "modify_extrinsics.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:configuration",
        "//aos:init",
        "//aos/events:event_loop",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:vision_util_lib",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings:str_format",
        "@eigen",
    ],
)

cc_library(
    name = "extrinsics_calibration",
    srcs = [
        "calibration_accumulator.cc",
        "calibration_accumulator.h",
        "extrinsics_calibration.cc",
        "extrinsics_calibration.h",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:init",
        "//aos/analysis:in_process_plotter",
        "//aos/events/logging:log_reader",
        "//frc/control_loops/drivetrain:improved_down_estimator",
        "//frc/vision/util:charuco_lib",
        "//frc/vision/util:foxglove_image_converter_lib",
        "//frc/vision/util:visualize_robot",
        "//frc/wpilib:imu_batch_fbs",
        "//frc/wpilib:imu_fbs",
        "//third_party:opencv",
        "@ceres-solver//:ceres",
        "@com_github_foxglove_schemas//:CompressedImage_schema",
        "@com_github_foxglove_schemas//:ImageAnnotations_schema",
        "@com_google_absl//absl/strings:str_format",
        "@eigen",
    ],
)

# Measures a camera's raw Bayer images, and solves for its settings, for the
# Exposure tab.  See tuning.h.
cc_library(
    name = "tuning",
    srcs = ["tuning.cc"],
    hdrs = ["tuning.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/vision/camera:kayeton_camera",
        "//third_party:opencv",
        "//third_party/apriltag",
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_test(
    name = "tuning_test",
    srcs = ["tuning_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":tuning",
        "//aos/testing:googletest",
        "//third_party:opencv",
    ],
)

cc_library(
    name = "letter_pdf",
    srcs = ["letter_pdf.cc"],
    hdrs = ["letter_pdf.h"],
    deps = [
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
    ],
)

cc_library(
    name = "apriltag_sheet",
    srcs = ["apriltag_sheet.cc"],
    hdrs = ["apriltag_sheet.h"],
    deps = [
        ":letter_pdf",
        "//third_party/apriltag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/strings:str_format",
    ],
)

cc_test(
    name = "apriltag_sheet_test",
    srcs = ["apriltag_sheet_test.cc"],
    deps = [
        ":apriltag_sheet",
        "//aos/testing:googletest",
        "//third_party/apriltag",
    ],
)

# Writes a sheet to print for every 36h11 tag, for the vision page.
cc_binary(
    name = "apriltag_sheets",
    srcs = ["apriltag_sheets_main.cc"],
    visibility = ["//frc/vision/streamer/page:__pkg__"],
    deps = [
        ":apriltag_sheet",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/strings",
    ],
)

cc_library(
    name = "focus_target",
    srcs = ["focus_target.cc"],
    hdrs = ["focus_target.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":board_pose",
        ":letter_pdf",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
        "@eigen",
    ],
)

cc_test(
    name = "focus_target_test",
    srcs = ["focus_target_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":focus_target",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
    ],
)

cc_library(
    name = "projection",
    hdrs = ["projection.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        "//frc/vision:calibration_fbs",
        "@ceres-solver//:ceres",
        "@eigen",
    ],
)

cc_library(
    name = "intrinsics_solver",
    srcs = ["intrinsics_solver.cc"],
    hdrs = ["intrinsics_solver.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":projection",
        "//aos/util:status",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:to_eigen",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@ceres-solver//:ceres",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@eigen",
    ],
)

cc_test(
    name = "intrinsics_solver_test",
    srcs = ["intrinsics_solver_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":intrinsics_solver",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "intrinsics_calibration_lib",
    srcs = [
        "intrinsics_calibration_lib.cc",
    ],
    hdrs = [
        "intrinsics_calibration_lib.h",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":calibration_validator",
        ":intrinsics_solver",
        "//aos/events:event_loop",
        "//aos/util:status",
        "//frc/control_loops/drivetrain:improved_down_estimator",
        "//frc/vision:vision_fbs",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:charuco_lib",
        "//frc/vision/util:vision_util_lib",
        "//frc/wpilib:imu_batch_fbs",
        "//frc/wpilib:imu_fbs",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/log:die_if_null",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
        "@eigen",
    ],
)

cc_binary(
    name = "intrinsics_calibration",
    srcs = [
        "intrinsics_calibration.cc",
    ],
    data = ["//frc/vision:aos_config"],
    visibility = ["//visibility:public"],
    deps = [
        ":intrinsics_calibration_lib",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//frc/control_loops/drivetrain:improved_down_estimator",
        "//frc/vision:vision_fbs",
        "//frc/vision/util:charuco_lib",
        "//frc/wpilib:imu_batch_fbs",
        "//frc/wpilib:imu_fbs",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings:str_format",
        "@eigen",
    ],
)

aos_config(
    name = "intrinsics_test_config",
    src = "intrinsics_test_config_source.json",
    flatbuffers = [
        "//aos/network:message_bridge_client_fbs",
        "//aos/network:message_bridge_server_fbs",
        "//aos/network:timestamp_fbs",
        "//aos/network:remote_message_fbs",
        "//frc/control_loops/drivetrain/localization:localizer_output_fbs",
        "//frc/orin:hardware_stats_fbs",
        "//frc/vision:calibration_fbs",
        "//frc/vision:target_map_fbs",
        "//frc/vision:vision_fbs",
        "//aos/util:filesystem_fbs",
        "@com_github_foxglove_schemas//:schemas",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/events:aos_config",
        "//frc/control_loops/drivetrain:aos_config",
        "//frc/input:aos_config",
    ],
)

cc_test(
    name = "intrinsics_calibration_test",
    timeout = "long",
    srcs = [
        "intrinsics_calibration_test.cc",
    ],
    data = [
        ":intrinsics_test_config",
        "//frc/vision:calibration_files",
        "//frc/vision/test_calib_files",
        "@intrinsic_calibration_test_images",
    ],
    shard_count = 4,
    deps = [
        ":intrinsics_calibration",
        ":intrinsics_calibration_lib",
        "//aos:init",
        "//aos:json_to_flatbuffer",
        "//aos/events:shm_event_loop",
        "//aos/events:simulated_event_loop",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:random_seed",
        "//aos/testing:tmpdir",
        "//aos/util:math",
        "//aos/util:status",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@bazel_tools//tools/cpp/runfiles",
    ],
)

cc_library(
    name = "calibrate_multi_cameras_lib",
    srcs = ["calibrate_multi_cameras_lib.cc"],
    hdrs = ["calibrate_multi_cameras_lib.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":extrinsics_calibration",
        "//aos:init",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_reader",
        "//aos/util:mcap_logger",
        "//frc/constants:constants_sender_lib",
        "//frc/control_loops:pose",
        "//frc/vision:calibration_fbs",
        "//frc/vision/detection:target_mapper",
        "//frc/vision/util:charuco_lib",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@eigen",
    ],
)

cc_binary(
    name = "camera_constants_formatter",
    srcs = ["camera_constants_formatter.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":calibration_validator",
        "//aos:init",
        "//aos:json_to_flatbuffer",
        "//aos/util:file",
        "//frc/vision:camera_constants_list_fbs",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_binary(
    name = "robot_transformation_calculator",
    srcs = [
        "robot_transformation_calculator.cc",
    ],
    deps = [
        "//aos:init",
        "@com_google_absl//absl/log:absl_log",
        "@eigen",
    ],
)

cc_binary(
    name = "calibrate_multi_cameras",
    srcs = [
        "calibrate_multi_cameras.cc",
        "vision_util.cc",
        "vision_util.h",
    ],
    data = [
        "//frc/vision:aos_config",
        "//frc/vision:constants.json",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":calibrate_multi_cameras_lib",
        ":extrinsics_calibration",
        "//aos:init",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_reader",
        "//aos/util:mcap_logger",
        "//frc/constants:constants_sender_lib",
        "//frc/control_loops:pose",
        "//frc/vision:calibration_fbs",
        "//frc/vision/detection:target_mapper",
        "//frc/vision/field_map:simulated_constants_sender_lib",
        "//frc/vision/util:charuco_lib",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@eigen",
    ],
)

cc_library(
    name = "calibration_validator",
    srcs = ["calibration_validator.cc"],
    hdrs = ["calibration_validator.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/util:status",
        "//frc/orin:distortion",
        "//frc/orin:lockless_pool",
        "//frc/vision:calibration_fbs",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
    ],
)

cc_test(
    name = "calibration_validator_test",
    srcs = ["calibration_validator_test.cc"],
    data = [
        "//frc/vision:calibration_files",
        "//frc/vision:constants.json",
    ],
    deps = [
        ":calibration_validator",
        "//aos:flatbuffers",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/util:status",
        "//frc/orin:distortion",
        "//frc/vision:calibration_fbs",
        "//frc/vision:camera_constants_list_fbs",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "charuco_detector",
    srcs = ["charuco_detector.cc"],
    hdrs = ["charuco_detector.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:corner_matching",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "split_check",
    srcs = ["split_check.cc"],
    hdrs = ["split_check.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":intrinsics_solver",
        "//aos/util:status",
        "//frc/orin:distortion",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
    ],
)

cc_test(
    name = "split_check_test",
    srcs = ["split_check_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":intrinsics_solver",
        ":split_check",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "board_exposure",
    srcs = ["board_exposure.cc"],
    hdrs = ["board_exposure.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":tuning",
        "//aos/time",
        "//third_party:opencv",
    ],
)

cc_test(
    name = "board_exposure_test",
    srcs = ["board_exposure_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":board_exposure",
        ":tuning",
        "//aos/testing:googletest",
        "//third_party:opencv",
    ],
)

cc_library(
    name = "charuco_rendering",
    testonly = True,
    srcs = ["charuco_rendering.cc"],
    hdrs = ["charuco_rendering.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//frc/vision/sim:__pkg__"],
    deps = [
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
    ],
)

cc_test(
    name = "charuco_detector_test",
    srcs = ["charuco_detector_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":charuco_detector",
        ":charuco_rendering",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "charuco_frames_test",
    srcs = ["charuco_frames_test.cc"],
    data = ["@charuco_test_frames"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":charuco_detector",
        ":intrinsics_solver",
        "//aos/testing:googletest",
        "//aos/util:status",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@bazel_tools//tools/cpp/runfiles",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "board_pose",
    srcs = ["board_pose.cc"],
    hdrs = ["board_pose.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:to_eigen",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@eigen",
    ],
)

cc_library(
    name = "simulated_views",
    testonly = True,
    hdrs = ["simulated_views.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":board_pose",
        ":intrinsics_solver",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:to_eigen",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@eigen",
    ],
)

cc_test(
    name = "board_pose_test",
    srcs = ["board_pose_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":board_pose",
        ":simulated_views",
        "//aos/testing:googletest",
        "//third_party:opencv",
    ],
)

cc_library(
    name = "focus_range",
    srcs = ["focus_range.cc"],
    hdrs = ["focus_range.h"],
    visibility = ["//visibility:public"],
)

cc_test(
    name = "focus_range_test",
    srcs = ["focus_range_test.cc"],
    deps = [
        ":focus_range",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "validation",
    srcs = ["validation.cc"],
    hdrs = ["validation.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":board_pose",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@eigen",
    ],
)

cc_test(
    name = "validation_test",
    srcs = ["validation_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":validation",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
    ],
)

# The template for the report that calibrate_images writes, as a C++ header.
# calibrate_images fills in the data.
genrule(
    name = "calibrate_images_report",
    srcs = ["calibration_report.html"],
    outs = ["calibrate_images_report.h"],
    cmd = " ".join([
        "(echo '#pragma once';",
        "echo '#include <string_view>';",
        "echo 'namespace frc::vision {';",
        "echo 'inline constexpr std::string_view kCalibrationReportHtml = R\"__html__(';",
        "cat $<;",
        "echo ')__html__\";';",
        "echo '}  // namespace frc::vision') > $@",
    ]),
)

cc_binary(
    name = "calibrate_images",
    srcs = [
        "calibrate_images.cc",
        ":calibrate_images_report",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":calibration_validator",
        ":charuco_detector",
        ":intrinsics_calibration_lib",
        ":intrinsics_solver",
        ":validation",
        "//aos:init",
        "//aos:json_to_flatbuffer",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_library(
    name = "lens_estimate",
    srcs = ["lens_estimate.cc"],
    hdrs = ["lens_estimate.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":board_pose",
        ":intrinsics_solver",
        ":projection",
        "//frc/orin:distortion",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:to_eigen",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@ceres-solver//:ceres",
        "@com_google_absl//absl/log:absl_check",
        "@eigen",
    ],
)

cc_test(
    name = "lens_estimate_test",
    srcs = ["lens_estimate_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":intrinsics_solver",
        ":lens_estimate",
        ":simulated_views",
        ":split_check",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:to_eigen",
        "//third_party:opencv",
    ],
)

cc_library(
    name = "next_target",
    srcs = ["next_target.cc"],
    hdrs = ["next_target.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":board_pose",
        ":lens_estimate",
        "//frc/orin:distortion",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
        "@eigen",
    ],
)

cc_test(
    name = "next_target_test",
    srcs = ["next_target_test.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":board_pose",
        ":intrinsics_solver",
        ":lens_estimate",
        ":next_target",
        ":simulated_views",
        ":split_check",
        "//aos/testing:googletest",
        "//frc/vision/util:charuco_board",
        "//frc/vision/util:to_eigen",
        "//third_party:opencv",
        "@com_google_absl//absl/log:absl_log",
    ],
)
