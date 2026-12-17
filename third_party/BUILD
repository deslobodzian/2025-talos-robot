# Root-only patches applied to @mujoco via MODULE.bazel single_version_override
# (copies of talos/third_party/mujoco_*.patch; Bzlmod overrides apply only in
# the root module, and talos/third_party/BUILD does not export them).
exports_files([
    "mujoco_flex_interpolated_init.patch",
    "mujoco_mesh_transformed_init.patch",
    "mujoco_stack_bytes_available_atomic.patch",
    "mujoco_vector_copy_empty.patch",
])
