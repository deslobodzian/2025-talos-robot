"""Prebuilt Theia talOS node binaries downloaded from GitHub Releases.

Eliminates compiling ~208 C++/Objective-C++/Metal/AprilTag targets (`@vision`,
`@gpu_apriltags`, `@talos_vision`) on student laptops during `robot sim` and
`bazel test`.

Binaries are built at -O3 / -O2 release optimization by
`deslobodzian/theia/.github/workflows/publish-theia.yml` and verified
fail-closed by SHA-256 on download.
"""

load("@talos//talOS/build:contract.bzl", "TalosNodeInfo")

_URL_TEMPLATE = (
    "https://github.com/deslobodzian/theia/releases/download/theia-talos-{commit}/" +
    "theia-talos-{commit}-{plat}.tar.gz"
)

def _host_platform(rctx):
    os_name = rctx.os.name.lower()
    arch = rctx.os.arch.lower()
    if "mac" in os_name or "darwin" in os_name:
        if arch in ("aarch64", "arm64"):
            return "darwin-arm64", "", rctx.attr.sha256_darwin_arm64
        fail("theia_prebuilt: unsupported macOS arch %r (expected arm64)" % arch)
    if "linux" in os_name:
        if arch in ("amd64", "x86_64"):
            return "linux-x86_64", "", rctx.attr.sha256_linux_x86_64
        fail("theia_prebuilt: unsupported Linux arch %r (expected x86_64)" % arch)
    if "windows" in os_name:
        if arch in ("amd64", "x86_64"):
            return "windows-x86_64", ".exe", rctx.attr.sha256_windows_x86_64
        fail("theia_prebuilt: unsupported Windows arch %r (expected x86_64)" % arch)
    fail("theia_prebuilt: unsupported host OS %r / arch %r" % (os_name, arch))

def _theia_prebuilt_impl(rctx):
    plat, exe_ext, sha256 = _host_platform(rctx)
    url = _URL_TEMPLATE.format(commit = rctx.attr.commit, plat = plat)
    rctx.download_and_extract(
        url = url,
        sha256 = sha256,
    )
    rctx.file(
        "BUILD.bazel",
        content = "\n".join([
            'package(default_visibility = ["//visibility:public"])',
            "",
            "exports_files([",
            '    "bin/theia%s",' % exe_ext,
            '    "bin/vision%s",' % exe_ext,
            '    "THEIA_BUILD_INFO.json",',
            "])",
            "",
            "alias(",
            '    name = "theia_bin",',
            '    actual = "bin/theia%s",' % exe_ext,
            ")",
            "",
            "alias(",
            '    name = "vision_bin",',
            '    actual = "bin/vision%s",' % exe_ext,
            ")",
            "",
        ]),
    )

theia_prebuilt = repository_rule(
    implementation = _theia_prebuilt_impl,
    attrs = {
        "commit": attr.string(
            mandatory = True,
            doc = "12-char commit prefix of the published deslobodzian/theia release.",
        ),
        "sha256_darwin_arm64": attr.string(mandatory = True),
        "sha256_linux_x86_64": attr.string(mandatory = True),
        "sha256_windows_x86_64": attr.string(mandatory = True),
    },
)

def _theia_prebuilt_node_impl(ctx):
    src_bin = ctx.file.binary
    ext = ".exe" if src_bin.extension == "exe" else ""
    out_exec = ctx.actions.declare_file(ctx.label.name + ext)
    ctx.actions.symlink(
        output = out_exec,
        target_file = src_bin,
        is_executable = True,
    )
    data_files = [f for d in ctx.attr.data for f in d[DefaultInfo].files.to_list()]
    runfiles = ctx.runfiles(files = data_files)
    for d in ctx.attr.data:
        runfiles = runfiles.merge(d[DefaultInfo].default_runfiles)

    node_target = ctx.attr.node_target
    if not node_target:
        node_target = (
            "//%s:%s" % (ctx.label.package, ctx.label.name) if ctx.label.package else "//:%s" % ctx.label.name
        )

    return [
        DefaultInfo(
            executable = out_exec,
            runfiles = runfiles,
        ),
        TalosNodeInfo(
            node_name = ctx.attr.node_name,
            node_target = node_target,
            executable = out_exec,
            runfiles = runfiles,
            language = "cpp",
        ),
    ]

theia_prebuilt_node = rule(
    implementation = _theia_prebuilt_node_impl,
    executable = True,
    attrs = {
        "binary": attr.label(
            allow_single_file = True,
            mandatory = True,
            doc = "Prebuilt executable label (e.g. @theia_prebuilt//:vision_bin).",
        ),
        "data": attr.label_list(
            allow_files = True,
            default = [],
            doc = "Runtime data files bundled in the node's runfiles.",
        ),
        "node_name": attr.string(
            mandatory = True,
            doc = "Logical talOS subsystem name (e.g. 'theia' or 'vision').",
        ),
        "node_target": attr.string(
            default = "",
            doc = "Optional explicit node_target label (defaults to this rule's label).",
        ),
    },
    doc = "Wraps a prebuilt Theia native binary in TalosNodeInfo for talos_sim and talos_bundle.",
)

def _bool_flag_impl(ctx):
    return []

theia_bool_flag = rule(
    implementation = _bool_flag_impl,
    build_setting = config.bool(flag = True),
    doc = "Boolean command-line flag selecting prebuilt vs. source-built Theia.",
)
