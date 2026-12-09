load("//tools/rust:defs.bzl", "flatbuffer_rust_library", "rust_test")

# Schemas can be source files or generated, and in this module or another one.
# This tests every combination of one of those including another.  The external
# ones are in //aos/flatbuffers/test_dir/mock_external_fbs_repo/rust.

# Generated schemas are in a different directory than source ones.
[genrule(
    name = "gen_" + generated,
    srcs = [source + ".fbs"],
    outs = [generated + ".fbs"],
    cmd = "sed 's/table LocalSource/table LocalGenerated/; s/root_type LocalSource/root_type LocalGenerated/' $< > $@",
) for source, generated in [
    ("local_source", "local_generated"),
    ("local_source_includer", "local_generated_includer"),
]]

[flatbuffer_rust_library(
    name = name + "_rust_fbs",
    srcs = [name + ".fbs"],
    visibility = ["//visibility:public"],
) for name in [
    "local_generated",
    "local_source",
]]

[flatbuffer_rust_library(
    name = name + "_rust_fbs",
    srcs = [name + ".fbs"],
    visibility = ["//visibility:public"],
    deps = [
        ":local_generated_rust_fbs",
        ":local_source_rust_fbs",
        "@mock_external_fbs_repo//rust:external_generated_rust_fbs",
        "@mock_external_fbs_repo//rust:external_source_rust_fbs",
    ],
) for name in [
    "local_generated_includer",
    "local_source_includer",
]]

rust_test(
    name = "boundary_test",
    srcs = ["boundary_test.rs"],
    deps = [
        ":local_generated_includer_rust_fbs",
        ":local_generated_rust_fbs",
        ":local_source_includer_rust_fbs",
        ":local_source_rust_fbs",
        "@aos_flatbuffers//rust:flatbuffers",
        "@mock_external_fbs_repo//rust:external_generated_includer_rust_fbs",
        "@mock_external_fbs_repo//rust:external_generated_rust_fbs",
        "@mock_external_fbs_repo//rust:external_source_includer_rust_fbs",
        "@mock_external_fbs_repo//rust:external_source_rust_fbs",
    ],
)
