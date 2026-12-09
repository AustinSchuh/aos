load("//tools/rust:defs.bzl", "flatbuffer_rust_library")

# This is in another package than point.fbs, and has two schemas.
flatbuffer_rust_library(
    name = "label_rust_fbs",
    srcs = [
        "arrow.fbs",
        "label.fbs",
    ],
    visibility = ["//aos/flatbuffers/rust_tests:__pkg__"],
    deps = ["//aos/flatbuffers/rust_tests:point_rust_fbs"],
)
