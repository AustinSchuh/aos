load("@aspect_rules_js//js:defs.bzl", "js_library", "js_test")
load("//tools/build_rules:js.bzl", "ts_project")

package(default_visibility = ["//frc/vision/streamer/page:__subpackages__"])

# The camera page's logic, in strict TypeScript.  It's separate from the Angular
# components so that it can be tested on Node.

LIB_SRCS = [
    "calibration.ts",
    "flash.ts",
    "focus.ts",
    "format.ts",
    "distortion.ts",
    "intrinsics.ts",
    "optics.ts",
    "page_state.ts",
    "rates.ts",
    "setup.ts",
    "signalling.ts",
    "stamp.ts",
    "tuning.ts",
]

ts_project(
    name = "lib",
    srcs = LIB_SRCS,
    tsconfig = "//frc/vision/streamer/page:tsconfig",
    deps = [":package_json"],
)

ts_project(
    name = "test_lib",
    testonly = True,
    srcs = [src[:-len(".ts")] + ".test.ts" for src in LIB_SRCS],
    tsconfig = "//frc/vision/streamer/page:tsconfig",
    deps = [
        ":lib",
        ":package_json",
        "//:node_modules/@types/node",
    ],
)

[js_test(
    name = src[:-len(".ts")] + "_test",
    data = [
        ":package_json",
        ":test_lib",
    ],
    entry_point = src[:-len(".ts")] + ".test.js",
) for src in LIB_SRCS]

# This has "type": "module", so that Node runs the compiled files as ES modules.
js_library(
    name = "package_json",
    srcs = ["package.json"],
)
