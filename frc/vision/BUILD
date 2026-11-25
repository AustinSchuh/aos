load("@aos//aos/flatbuffers:ts.bzl", "flatbuffer_ts_library")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//aos:config.bzl", "aos_config")
load("//aos/flatbuffers:build_defs.bzl", "DEFAULT_FLATC_ARGS")
load("//aos/flatbuffers:generate.bzl", "static_flatbuffer")
load("//frc:downloader.bzl", "robot_downloader")
load("//frc/downloader:downloader.bzl", "aos_downloader_dir")
load("//tools/build_rules:template.bzl", "jinja2_template")
load("//tools/rust:defs.bzl", "flatbuffer_rust_library")
load(":validator.bzl", "camera_constants_json")

static_flatbuffer(
    name = "vision_fbs",
    srcs = ["vision.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_rust_library(
    name = "vision_rust_fbs",
    srcs = ["vision.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_ts_library(
    name = "vision_ts_fbs",
    srcs = ["vision.fbs"],
    target_compatible_with = ["@platforms//os:linux"],
    ts_files = [
        "frc/vision.ts",
        "frc/vision/image-format.ts",
        "frc/vision/camera-image.ts",
    ],
    visibility = ["//visibility:public"],
)

static_flatbuffer(
    name = "calibration_fbs",
    srcs = ["calibration.fbs"],
    visibility = ["//visibility:public"],
)

static_flatbuffer(
    name = "stored_camera_info_fbs",
    srcs = ["stored_camera_info.fbs"],
    visibility = ["//visibility:public"],
    deps = [":calibration_fbs"],
)

static_flatbuffer(
    name = "detector_calibration_fbs",
    srcs = ["detector_calibration.fbs"],
    visibility = ["//visibility:public"],
    deps = [":calibration_fbs"],
)

static_flatbuffer(
    name = "store_camera_info_fbs",
    srcs = ["store_camera_info.fbs"],
    visibility = ["//visibility:public"],
    deps = [":stored_camera_info_fbs"],
)

flatbuffer_ts_library(
    name = "calibration_ts_fbs",
    srcs = ["calibration.fbs"],
    target_compatible_with = ["@platforms//os:linux"],
    ts_files = [
        "frc/vision/calibration.ts",
        "frc/vision/calibration/transformation-matrix.ts",
        "frc/vision/calibration/distortion-model.ts",
        "frc/vision/calibration/aruco-dictionary.ts",
        "frc/vision/calibration/board-spec.ts",
        "frc/vision/calibration/camera-calibration.ts",
        "frc/vision/calibration/calibration-data.ts",
    ],
    visibility = ["//visibility:public"],
)

flatbuffer_ts_library(
    name = "target_map_ts_fbs",
    srcs = ["target_map.fbs"],
    target_compatible_with = ["@platforms//os:linux"],
    ts_files = [
        "frc/vision.ts",
        "frc/vision/position.ts",
        "frc/vision/quaternion.ts",
        "frc/vision/target-pose-fbs.ts",
        "frc/vision/target-map.ts",
    ],
    visibility = ["//visibility:public"],
)

static_flatbuffer(
    name = "target_map_fbs",
    srcs = ["target_map.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_rust_library(
    name = "target_map_rust_fbs",
    srcs = ["target_map.fbs"],
    visibility = ["//visibility:public"],
)

aos_config(
    name = "aos_config",
    src = "single_node_camera_config.json",
    flatbuffers = [
        ":coral_detection_fbs",
        ":game_piece_locations_fbs",
        ":vision_fbs",
        ":target_map_fbs",
        ":camera_settings_fbs",
        ":camera_constants_fbs",
        ":turbojpeg_decoder_status_fbs",
        ":camera_status_fbs",
        ":store_camera_info_fbs",
        ":detector_calibration_fbs",
        "//frc/vision/setup:robot_setup_fbs",
        "//frc/vision/setup:robot_setup_status_fbs",
        "//aos/events:event_loop_fbs",
        "//aos/logging:log_message_fbs",
        "//aos/starter:starter_fbs",
        "//aos/util:filesystem_fbs",
        "//aos/starter:starter_rpc_fbs",
        "//aos/network:message_bridge_client_fbs",
        "//aos/network:message_bridge_server_fbs",
        "//aos/network:timestamp_fbs",
        "//frc/orin:hardware_stats_fbs",
        ":chassis_speeds_fbs",
        ":pose2d_fbs",
        "//frc/vision/field_map:visualization_fbs",
        "//frc/vision/field_map:status_fbs",
        "//frc/vision/field_map:udp_status_fbs",
        "//frc/control_loops/drivetrain/localization:localizer_output_fbs",
        "//frc/control_loops/drivetrain:localizer_fbs",
        "//frc/input:joystick_state_fbs",
        "//frc/input:robot_state_fbs",
        "@com_github_foxglove_schemas//:schemas",
        "//frc/vision/calibration:calibration_command_fbs",
        "//frc/vision/calibration:calibration_session_fbs",
        "//frc/vision/calibration:calibration_status_fbs",
    ],
    visibility = ["//visibility:public"],
)

aos_downloader_dir(
    name = "base_intrinsics_files",
    srcs = glob(["constants/calibration*.json"]),
    dir = "base_intrinsics",
    visibility = ["//visibility:public"],
)

robot_downloader(
    binaries = [
        "//frc/vision/detection:yolo",
        ":image_dump_cli",
        "//frc/vision/detection:apriltag_detector",
        ":field_side_exposure_adjuster",
        ":game_piece_mapper",
        "//frc/vision/camera:image_logger",
        "//frc/vision/calibration:calibration_server",
        "//frc/vision/calibration:intrinsics_calibration",
        "//frc/vision/camera:nvjpeg_decoder",
        "//frc/vision/camera:turbojpeg_decoder",
        "//frc/vision/networking:network_tables_publisher",
        "//frc/vision/networking:network_tables_client",
        "//frc/vision/networking:vision_constants_sender",
        "//aos/events:aos_timing_report_streamer",
        "//aos/network:web_proxy_main",
        "//frc/logs:log_manager",
        "//aos/starter:irq_affinity",
        "//aos/events/logging:log_cat",
        "//aos/util:filesystem_monitor",
        "//aos/util:foxglove_websocket",
        "//frc/orin:hardware_monitor",
        "//frc/orin:localizer_logger",
        "//frc/vision/field_map:field_map_constants_sender",
        "//frc/vision/field_map:localizer_main",
        "//frc/vision/networking:network_tables_swerve_client",
        "//frc/vision/camera:camera_reader",
        "//frc/vision/camera:log_camera_player",
        "//frc/vision/server:vision_server",
        "//frc/vision/setup:robot_setup",
        "//frc/vision/streamer:camera_streamer",
    ],
    data = [
        ":aos_config",
        ":constants.json",
        "//frc/orin:orin_irq_config.json",
        "@frc2026_field_map_welded//file:frc2026.fmap",
    ],
    # Deploy the raw intrinsics files so that it is easy to run intrinsics
    # without needing to manually scp around intrinsics JSON's.
    dirs = [
        ":base_intrinsics_files",
        "//frc/vision/field_map/www:www_files",
        "//frc/vision/streamer/page:www_files",
        "//frc/logs:www_files",
    ],
    target_compatible_with = [
        "@platforms//cpu:arm64",
        "@platforms//os:linux",
    ],
    target_type = "orin",
)

static_flatbuffer(
    name = "turbojpeg_decoder_status_fbs",
    srcs = ["turbojpeg_decoder_status.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_ts_library(
    name = "turbojpeg_decoder_status_ts_fbs",
    srcs = ["turbojpeg_decoder_status.fbs"],
    target_compatible_with = ["@platforms//os:linux"],
    ts_files = [
        "frc/vision.ts",
        "frc/vision/turbo-jpeg-decoder-status.ts",
    ],
    visibility = ["//visibility:public"],
)

static_flatbuffer(
    name = "camera_status_fbs",
    srcs = ["camera_status.fbs"],
    visibility = ["//visibility:public"],
    deps = [
        ":camera_settings_fbs",
        ":stored_camera_info_fbs",
    ],
)

static_flatbuffer(
    name = "camera_settings_fbs",
    srcs = ["camera_settings.fbs"],
    visibility = ["//visibility:public"],
    deps = [
        ":calibration_fbs",
    ],
)

static_flatbuffer(
    name = "camera_constants_fbs",
    srcs = ["camera_constants.fbs"],
    visibility = ["//visibility:public"],
    deps = [
        ":calibration_fbs",
        ":camera_settings_fbs",
    ],
)

flatbuffer_rust_library(
    name = "calibration_rust_fbs",
    srcs = ["calibration.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_rust_library(
    name = "camera_settings_rust_fbs",
    srcs = ["camera_settings.fbs"],
    visibility = ["//visibility:public"],
    deps = [":calibration_rust_fbs"],
)

flatbuffer_rust_library(
    name = "camera_constants_rust_fbs",
    srcs = ["camera_constants.fbs"],
    crate_name = "camera_constants_rust_fbs",
    visibility = ["//visibility:public"],
    deps = [
        ":calibration_rust_fbs",
        ":camera_settings_rust_fbs",
    ],
)

flatbuffer_rust_library(
    name = "detector_calibration_rust_fbs",
    srcs = ["detector_calibration.fbs"],
    crate_name = "detector_calibration_rust_fbs",
    visibility = ["//visibility:public"],
    deps = [":calibration_rust_fbs"],
)

# Checks that the config makes a program run realtime.
cc_library(
    name = "require_realtime",
    srcs = ["require_realtime.cc"],
    hdrs = ["require_realtime.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:realtime",
        "//aos/events:event_loop",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:check",
    ],
)

# Merges each camera's stream settings with the robot's.
cc_library(
    name = "stream_settings",
    srcs = ["stream_settings.cc"],
    hdrs = ["stream_settings.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":camera_constants_fbs",
        ":camera_settings_fbs",
        "//aos:flatbuffer_merge",
        "//aos:flatbuffers",
        "//aos:json_to_flatbuffer",
        "@com_google_absl//absl/strings",
    ],
)

cc_test(
    name = "stream_settings_test",
    srcs = ["stream_settings_test.cc"],
    deps = [
        ":stream_settings",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
    ],
)

static_flatbuffer(
    name = "camera_constants_list_fbs",
    srcs = ["camera_constants_list.fbs"],
    visibility = ["//visibility:public"],
    deps = [
        ":calibration_fbs",
        ":camera_constants_fbs",
        ":camera_settings_fbs",
        ":camera_status_fbs",
    ],
)

jinja2_template(
    name = "constants_unvalidated.json",
    src = "templates/constants.jinja2.json",
    includes = glob([
        "constants/*.json",
    ]),
)

# The calibration files, for tests elsewhere that check each one.
filegroup(
    name = "calibration_files",
    srcs = glob(["constants/*.json"]),
    visibility = ["//visibility:public"],
)

camera_constants_json(
    name = "camera_constants_json",
    src = ":constants_unvalidated.json",
    out = "constants.json",
)

static_flatbuffer(
    name = "field_map_fbs",
    srcs = ["field_map.fbs"],
    # field_map.fbs mirrors the Limelight .fmap JSON format, so its pngBase64
    # field can't be renamed to snake_case to quiet flatc's warning.
    flatc_args = DEFAULT_FLATC_ARGS + ["--no-warnings"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "field_side_exposure_adjuster_lib",
    srcs = ["field_side_exposure_adjuster_lib.cc"],
    hdrs = ["field_side_exposure_adjuster_lib.h"],
    visibility = ["//frc/vision/sim:__pkg__"],
    deps = [
        ":camera_constants_fbs",
        ":camera_settings_fbs",
        ":stream_settings",
        "//aos:configuration",
        "//aos:flatbuffer_merge",
        "//aos:json_to_flatbuffer",
        "//aos/events:event_loop",
        "//frc/input:joystick_state_fbs",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "field_side_exposure_adjuster",
    srcs = ["field_side_exposure_adjuster.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":field_side_exposure_adjuster_lib",
        "//aos:configuration",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "@com_google_absl//absl/flags:flag",
    ],
)

aos_config(
    name = "field_side_exposure_adjuster_test_config",
    src = "field_side_exposure_adjuster_test_config_source.json",
    flatbuffers = [
        ":camera_constants_fbs",
        ":camera_settings_fbs",
        "//frc/input:joystick_state_fbs",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = ["//aos/events:aos_config"],
)

cc_test(
    name = "field_side_exposure_adjuster_test",
    srcs = ["field_side_exposure_adjuster_test.cc"],
    data = [":field_side_exposure_adjuster_test_config"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":field_side_exposure_adjuster_lib",
        "//aos:json_to_flatbuffer",
        "//aos/events:simulated_event_loop",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:tmpdir",
    ],
)

static_flatbuffer(
    name = "coral_detection_fbs",
    srcs = ["coral_detection.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_ts_library(
    name = "game_piece_locations_ts_fbs",
    srcs = ["game_piece_locations.fbs"],
    target_compatible_with = ["@platforms//os:linux"],
    ts_files = [
        "frc/vision.ts",
        "frc/vision/game-piece-locations.ts",
        "frc/vision/game-piece-location.ts",
    ],
    visibility = ["//visibility:public"],
)

static_flatbuffer(
    name = "game_piece_locations_fbs",
    srcs = ["game_piece_locations.fbs"],
    visibility = ["//visibility:public"],
)

cc_binary(
    name = "game_piece_mapper",
    srcs = [
        "game_piece_mapper.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":camera_constants_fbs",
        ":coral_detection_fbs",
        ":game_piece_locations_fbs",
        ":require_realtime",
        "//aos:configuration",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//frc/constants:constants_sender_lib",
        "//frc/control_loops/drivetrain/localization:localizer_output_fbs",
        "//frc/vision/setup:wait_for_calibrations",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@eigen",
    ],
)

cc_binary(
    name = "image_dump",
    srcs = [
        "image_dump.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":vision_fbs",
        "//aos:init",
        "//aos:sha256",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_reader",
        "//aos/util:file",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "image_dump_cli",
    srcs = [
        "image_dump_cli.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":vision_fbs",
        "//aos:init",
        "//aos:sha256",
        "//aos/events:shm_event_loop",
        "//aos/util:file",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

static_flatbuffer(
    name = "chassis_speeds_fbs",
    srcs = [
        "chassis_speeds.fbs",
    ],
    visibility = ["//visibility:public"],
)

static_flatbuffer(
    name = "pose2d_fbs",
    srcs = [
        "pose2d.fbs",
    ],
    visibility = ["//visibility:public"],
)
