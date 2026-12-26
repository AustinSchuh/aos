load("@aspect_rules_ts//ts:defs.bzl", "ts_config")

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
