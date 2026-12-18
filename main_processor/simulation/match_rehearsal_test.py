"""A recorded driver/match rehearsal, including process death and restart.

Delegates to @talos//frc/simulation:match_rehearsal with the 2025 REEFSCAPE
robot config, actuator owners, mechanism verification, and schedule.
"""

import unittest

from frc.simulation.match_rehearsal import (
    DEFAULT_EXPECTED_PHASE_FLAGS,
    DEFAULT_JOYSTICK_SCHEDULE,
    DEFAULT_MODE_SCHEDULE,
    MatchRehearsalConfig,
    run_match_rehearsal,
)

REHEARSAL_CONFIG = MatchRehearsalConfig(
    config_rel="main_processor/configuration/robot_physics_sim.toml",
    base_config_rel="main_processor/configuration/robot.toml",
    killed_node="drivetrain",
    paused_producer="driver",
    target_topic="/drivetrain/target/teleop",
    actuator_owners=(
        "drivetrain",
        "shoulder",
        "extension",
        "wrist",
        "end_effector",
    ),
    ds_observer_node="superstructure",
    dump_nodes=("autonomous", "teleop"),
    verify_mechanism_owners=("shoulder", "extension", "wrist", "end_effector"),
    mode_schedule=DEFAULT_MODE_SCHEDULE,
    expected_phase_flags=DEFAULT_EXPECTED_PHASE_FLAGS,
    joystick_schedule=DEFAULT_JOYSTICK_SCHEDULE,
)


class MatchRehearsal(unittest.TestCase):
    # REQ-SAFE-31, REQ-SAFE-33
    def test_match_restarts_only_killed_node_and_rejects_stale_targets(self):
        run_match_rehearsal(self, REHEARSAL_CONFIG)


if __name__ == "__main__":
    unittest.main()
