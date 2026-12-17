"""2025-robot pose-estimator accuracy configuration on @talos//frc/simulation:accuracy."""

import math

from frc.simulation.accuracy import (
    AccuracyConfig,
    assert_accuracy_gate,
    main,
    run_scenario,
)

CAMERAS = (
    "front_left",
    "front_right",
    "rear_left",
    "rear_right",
)

# Deterministic, camera-specific true-minus-believed NWU mounting errors.
MOUNT_ERROR_PRESET = {
    name: {
        "sim_mount_error_x_m": 0.01 * signs[0],
        "sim_mount_error_y_m": 0.01 * signs[1],
        "sim_mount_error_z_m": 0.01 * signs[2],
        "sim_mount_error_pitch_rad": math.radians(0.5) * signs[3],
        "sim_mount_error_yaw_rad": math.radians(1.0) * signs[4],
    }
    for name, signs in zip(
        CAMERAS,
        (
            (+1, -1, +1, +1, +1),
            (-1, +1, +1, -1, +1),
            (+1, +1, -1, +1, -1),
            (-1, -1, -1, -1, -1),
        ),
    )
}

CONFIG = AccuracyConfig(
    config_rel="main_processor/configuration/robot_physics_sim.toml",
    cameras=CAMERAS,
    mount_error_preset=MOUNT_ERROR_PRESET,
    vision_node="vision",
)

__all__ = [
    "CAMERAS",
    "CONFIG",
    "MOUNT_ERROR_PRESET",
    "assert_accuracy_gate",
    "main",
    "run_scenario",
]
