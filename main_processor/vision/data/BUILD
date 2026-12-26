load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_python//python:defs.bzl", "py_library", "py_test")

package(default_visibility = ["//visibility:public"])

exports_files([
    "2025-reefscape-welded.json",
    "2025-reefscape-welded-centre.json",
])

genrule(
    name = "embed_field_layout",
    srcs = ["2025-reefscape-welded-centre.json"],
    outs = ["field_layout_2025.h"],
    cmd = """{ printf '#pragma once\\n#include <string_view>\\nnamespace vision { inline constexpr std::string_view kFieldLayoutJson = R"talos_json('; cat $(location 2025-reefscape-welded-centre.json); printf ')talos_json"; }\\n'; } > $@""",
)

cc_library(
    name = "field_layout_2025",
    hdrs = [":embed_field_layout"],
    include_prefix = "vision/data",
    strip_include_prefix = ".",
)

py_library(
    name = "centre_field_layout",
    srcs = ["centre_field_layout.py"],
)

# Fails when a converted layout is not what centre_field_layout.py makes of
# WPILib's; its docstring has the command.
py_test(
    name = "centre_field_layout_test",
    size = "small",
    srcs = ["centre_field_layout_test.py"],
    data = [
        "2025-reefscape-welded.json",
        "2025-reefscape-welded-centre.json",
        "//main_processor/configuration/mujoco:2025-reefscape-welded-centre.json",
    ],
    deps = [":centre_field_layout"],
)
