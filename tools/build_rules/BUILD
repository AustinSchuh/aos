load("@rules_shell//shell:sh_binary.bzl", "sh_binary")
load("//tools/python:defs.bzl", "py_binary", "py_test")

sh_binary(
    name = "quiet_success",
    srcs = ["quiet_success.sh"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
)

py_binary(
    name = "jinja2_generator",
    srcs = ["jinja2_generator.py"],
    visibility = ["//visibility:public"],
    deps = ["@pip_deps//jinja2"],
)

py_binary(
    name = "apache_runner",
    srcs = ["apache_runner.py"],
    data = [
        "apache_template.conf",
        "@amd64_debian_sysroot//:sysroot_files",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = ["@pip_deps//jinja2"],
)

py_binary(
    name = "stamp",
    srcs = ["stamp.py"],
    visibility = ["//visibility:public"],
)

py_test(
    name = "stamp_test",
    srcs = ["stamp_test.py"],
    deps = [":stamp"],
)
