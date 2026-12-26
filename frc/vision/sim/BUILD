load("@rules_cc//cc:cc_binary.bzl", "cc_binary")

package(default_visibility = ["//visibility:public"])

# Lists every symbol that the sysroot's OpenSSL and curl define, as a linker
# version script that makes them local to the simulation's binary.
#
# The simulation links in its own BoringSSL and curl, which web_proxy uses
# through rawrtc. camera_streamer loads GStreamer plugins, like dtls, which use
# the sysroot's OpenSSL.  If the binary exported BoringSSL's symbols, glibc
# would use them for the plugins too, because an unversioned definition in the
# executable satisfies a versioned reference from a library.  That crashes.  On
# the robot, these are separate processes, so there is no conflict.
genrule(
    name = "private_symbols",
    srcs = [
        "@amd64_debian_sysroot//:libcurl4-filegroup",
        "@amd64_debian_sysroot//:libssl3-filegroup",
    ],
    outs = ["private_symbols.lds"],
    cmd = """
      libraries=$$(for f in $(SRCS); do
        case "$$f" in
          */libcrypto.so.3 | */libssl.so.3 | */libcurl.so.4.*) echo "$$f" ;;
        esac
      done)
      (
        echo '{ local:'
        $(NM) -D --defined-only $$libraries |
          awk 'NF == 3 { sub(/@.*/, "", $$3); print "  " $$3 ";" }' | sort -u
        echo '};'
      ) > $@
    """,
    target_compatible_with = ["@platforms//cpu:x86_64"],
    toolchains = ["@rules_cc//cc:current_cc_toolchain"],
    tools = ["@rules_cc//cc:current_cc_toolchain"],
)

# Runs the vision robot's applications in a simulation, with fake cameras and a
# fake starter.  Use it to try the pages on a laptop.  The pages' end-to-end
# tests run against it too.  See vision_robot_sim.cc.
cc_binary(
    name = "vision_robot_sim",
    testonly = True,
    srcs = ["vision_robot_sim.cc"],
    additional_linker_inputs = select({
        "@platforms//cpu:x86_64": [":private_symbols.lds"],
        "//conditions:default": [],
    }),
    data = [
        "//frc/vision:aos_config.json",
        "//frc/vision/testdata:constants.json",
    ],
    linkopts = select({
        "@platforms//cpu:x86_64": [
            "-Wl,--version-script=$(location :private_symbols.lds)",
            # BoringSSL doesn't define most of the listed symbols.  This lets
            # the linker accept that.
            "-Wl,--undefined-version",
        ],
        "//conditions:default": [],
    }),
    target_compatible_with = [
        "//tools/platforms/rust:has_support",
        "@platforms//os:linux",
    ],
    deps = [
        "//aos:configuration",
        "//aos:flatbuffer_merge",
        "//aos:init",
        "//aos:json_to_flatbuffer",
        "//aos/events:simulated_event_loop",
        "//aos/events:tokio_simulation",
        "//aos/network:web_proxy",
        "//aos/starter:starter_fbs",
        "//aos/starter:starter_rpc_fbs",
        "//frc/vision:camera_constants_fbs",
        "//frc/vision:camera_constants_list_fbs",
        "//frc/vision:camera_settings_fbs",
        "//frc/vision:field_side_exposure_adjuster_lib",
        "//frc/vision:vision_fbs",
        "//frc/vision/calibration:calibration_server_lib",
        "//frc/vision/calibration:calibration_status_fbs",
        "//frc/vision/calibration:charuco_rendering",
        "//frc/vision/calibration:focus_target",
        "//frc/vision/server:vision_server_lib",
        "//frc/vision/setup:robot_constants",
        "//frc/vision/setup:robot_setup_lib",
        "//frc/vision/streamer:camera_streamer_lib",
        "//frc/vision/util:charuco_board",
        "//third_party:opencv",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)
