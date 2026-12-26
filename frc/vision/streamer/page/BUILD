load("@aspect_rules_ts//ts:defs.bzl", "ts_config")
load("@bazel_lib//lib:copy_to_directory.bzl", "copy_to_directory")
load("//frc/downloader:downloader.bzl", "aos_downloader_dir")
load("//tools/build_rules:js.bzl", "ng_application")
load("//tools/build_rules:stamp.bzl", "stamp_json")

package(default_visibility = ["//visibility:public"])

# The vision page.  It shows the cameras' video from camera_streamer, what the
# robot reports about each camera, and their calibrations.  robot_server serves
# it at https://<robot>/vision/.
#
# lib/ has the logic, which is tested on Node.  app/ has the Angular
# components, which are kept thin.

# The repo's tsconfig with strict checking turned on.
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

# The branch and commit the page was built from, which the page shows.  The
# page is deployed together with the robot's programs, so this describes them
# too.
stamp_json(
    name = "stamp",
)

# Every 36h11 AprilTag, one per US letter sheet.  The Exposure tab links to
# them for printing.
genrule(
    name = "apriltag_sheets",
    outs = ["tags/apriltag_36h11_%d.pdf" % id for id in range(587)],
    cmd = "$(location //frc/vision/calibration:apriltag_sheets) $(RULEDIR)/tags",
    tools = ["//frc/vision/calibration:apriltag_sheets"],
)

# Collects the page into a directory named vision.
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
