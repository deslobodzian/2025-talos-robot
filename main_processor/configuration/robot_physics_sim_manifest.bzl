"""Generated from robot_physics_sim.toml by @talos//tools:sync_manifest. Do not edit.

Regenerate after changing the config:

    bazel run @talos//tools:sync_manifest -- main_processor/configuration/robot_physics_sim.toml
"""

# Every node label robot_physics_sim.toml launches.
NODES = [
    "//main_processor/autonomous:node",
    "//main_processor/driver:node",
    "//main_processor/drivetrain:node",
    "//main_processor/ego_pose3d:node",
    "//main_processor/end_effector:node",
    "//main_processor/extension:node",
    "//main_processor/pose_estimator:node",
    "//main_processor/shoulder:node",
    "//main_processor/superstructure:node",
    "//main_processor/vision:vision",
    "//main_processor/world:node",
    "//main_processor/wrist:node",
    "@talos//talOS/telemetry:node",
    "@talos//talOS/teleop:node",
]

# Every file robot_physics_sim.toml reads besides itself.
CONFIG_FILES = [
    "//main_processor/configuration/mujoco:2025-reefscape-welded-centre.json",
    "//main_processor/configuration/mujoco:robot.xml",
    "//main_processor/configuration/mujoco:robot_cad.glb",
    "//main_processor/configuration:dashboard.toml",
    "//main_processor/configuration:fields/reefscape_2025_keepouts.toml",
    "//main_processor/configuration:robot.toml",
    "//main_processor/configuration:subsystems/autonomous.toml",
    "//main_processor/configuration:subsystems/driver.toml",
    "//main_processor/configuration:subsystems/drivetrain.toml",
    "//main_processor/configuration:subsystems/ego_pose3d.toml",
    "//main_processor/configuration:subsystems/end_effector.toml",
    "//main_processor/configuration:subsystems/extension.toml",
    "//main_processor/configuration:subsystems/pose_estimator.toml",
    "//main_processor/configuration:subsystems/shoulder.toml",
    "//main_processor/configuration:subsystems/superstructure.toml",
    "//main_processor/configuration:subsystems/telemetry.toml",
    "//main_processor/configuration:subsystems/teleop.toml",
    "//main_processor/configuration:subsystems/vision.toml",
    "//main_processor/configuration:subsystems/world.toml",
    "//main_processor/configuration:subsystems/wrist.toml",
    "//main_processor/configuration:trajectories/algae_to_processor.path.json",
    "//main_processor/configuration:trajectories/mark_1_to_reef_kl.path.json",
    "//main_processor/configuration:trajectories/reef_a_to_algae_f3.path.json",
    "//main_processor/configuration:trajectories/reef_a_to_mark_1.path.json",
    "//main_processor/configuration:trajectories/reef_a_to_station.path.json",
    "//main_processor/configuration:trajectories/start_to_reef_a.path.json",
    "//main_processor/configuration:trajectories/station_to_reef_b.path.json",
    "//main_processor/simulation/reefscape_2025:reefscape_2025.glb",
]
