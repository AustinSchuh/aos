load("@aspect_rules_ts//ts:defs.bzl", "ts_config")
load("@bazel_lib//lib:copy_to_directory.bzl", "copy_to_directory")
load("//frc/downloader:downloader.bzl", "aos_downloader_dir")
load("//tools/build_rules:js.bzl", "ng_application")
load("//tools/build_rules:stamp.bzl", "stamp_json")

package(default_visibility = ["//visibility:public"])

# The vision page: the cameras' feeds from camera_streamer, with what the robot
# says about them, and their calibrations.  Served by robot_server at
# https://<robot>/vision/.  Its logic is in lib/, tested on Node; app/ is thin
# Angular components over it.

# The repo's tsconfig, made strict.
ts_config(
    name = "tsconfig",
    src = "tsconfig.json",
    deps = ["//:tsconfig"],
)

ng_application(
    name = "app",
    assets = [],
    html_assets = ["styles.css"],
    tsconfig = ":tsconfig",
    deps = [
        "//:node_modules/@angular/forms",
        "//aos/network/www:proxy",
        "//frc/vision:turbojpeg_decoder_status_ts_fbs",
        "//frc/vision/streamer/page/lib",
        "@aos_flatbuffers//ts:flatbuffers_ts",
    ],
)

# What the page was built from, which it shows.  The page and the robot's
# programs are deployed together, so it's theirs too.
stamp_json(
    name = "stamp",
)

# Every 36h11 AprilTag, one to a US letter sheet, to print from the Tune tab.
genrule(
    name = "apriltag_sheets",
    outs = ["tags/apriltag_36h11_%d.pdf" % id for id in range(587)],
    cmd = "$(location //frc/vision/calibration:apriltag_sheets) $(RULEDIR)/tags",
    tools = ["//frc/vision/calibration:apriltag_sheets"],
)

# The page, as a directory named vision.
copy_to_directory(
    name = "vision",
    srcs = [
        ":app",
        ":apriltag_sheets",
        ":stamp",
    ],
    root_paths = [
        "frc/vision/streamer/page/prod",
        "frc/vision/streamer/page",
    ],
)

aos_downloader_dir(
    name = "www_files",
    srcs = [":vision"],
    dir = "www",
    target_compatible_with = ["@platforms//os:linux"],
)
