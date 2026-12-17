load("@rules_cc//cc:cc_library.bzl", "cc_library")

package(default_visibility = ["//visibility:public"])

exports_files(["2025-reefscape-welded.json"])

genrule(
    name = "embed_field_layout",
    srcs = ["2025-reefscape-welded.json"],
    outs = ["field_layout_2025.h"],
    cmd = """{ printf '#pragma once\\n#include <string_view>\\nnamespace vision { inline constexpr std::string_view kFieldLayoutJson = R"talos_json('; cat $(location 2025-reefscape-welded.json); printf ')talos_json"; }\\n'; } > $@""",
)

cc_library(
    name = "field_layout_2025",
    hdrs = [":embed_field_layout"],
    include_prefix = "vision/data",
    strip_include_prefix = ".",
)
