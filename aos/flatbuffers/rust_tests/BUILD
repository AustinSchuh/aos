load("//tools/rust:defs.bzl", "flatbuffer_rust_library", "rust_test")

# These are in their own package because loading the Rust rules needs rules_rust,
# which something that only uses C++ may not have.

flatbuffer_rust_library(
    name = "point_rust_fbs",
    srcs = ["point.fbs"],
    visibility = ["//aos/flatbuffers/rust_tests:__subpackages__"],
)

flatbuffer_rust_library(
    name = "shape_rust_fbs",
    srcs = ["shape.fbs"],
    deps = [":point_rust_fbs"],
)

# A generated schema is in a different directory than the ones it includes.
genrule(
    name = "gen_drawing",
    outs = ["drawing.fbs"],
    cmd = """cat > $@ <<'EOF'
include "aos/flatbuffers/rust_tests/shape.fbs";

namespace aos.testing.art;

table Drawing {
  shapes:[aos.testing.Shape] (id: 0);
}

root_type Drawing;
EOF""",
)

flatbuffer_rust_library(
    name = "drawing_rust_fbs",
    srcs = ["drawing.fbs"],
    deps = [":shape_rust_fbs"],
)

# This includes reflection.fbs, which is in another module.
flatbuffer_rust_library(
    name = "include_reflection_rust_fbs",
    srcs = ["//aos/flatbuffers/test_dir:include_reflection.fbs"],
)

rust_test(
    name = "rust_library_test",
    srcs = ["rust_library_test.rs"],
    deps = [
        ":drawing_rust_fbs",
        ":include_reflection_rust_fbs",
        ":point_rust_fbs",
        ":shape_rust_fbs",
        "//aos/flatbuffers/reflection:reflection_rust_fbs",
        "//aos/flatbuffers/rust_tests/label:label_rust_fbs",
        "@aos_flatbuffers//rust:flatbuffers",
    ],
)
