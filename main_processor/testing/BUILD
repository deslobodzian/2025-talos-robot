load("@rules_cc//cc:cc_library.bzl", "cc_library")

cc_library(
    name = "node_binary_test_support",
    testonly = True,
    hdrs = ["node_binary_test_support.h"],
    visibility = ["//main_processor:__subpackages__"],
    deps = [
        "@talos//talOS/process:runfile_test_support",
    ],
)
