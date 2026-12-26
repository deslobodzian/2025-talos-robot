load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# The intake's control law without devices, so the physics test and a training
# harness run the same one the node does.
cc_library(
    name = "intake_controller",
    srcs = ["intake_controller.cc"],
    hdrs = ["intake_controller.h"],
    include_prefix = "end_effector",
    strip_include_prefix = ".",
    visibility = ["//main_processor:__subpackages__"],
    deps = ["//main_processor/end_effector:messages"],
)

cc_test(
    name = "intake_controller_test",
    size = "small",
    srcs = ["intake_controller_test.cc"],
    deps = [
        ":intake_controller",
        "@googletest//:gtest_main",
    ],
)
