"""REQ-DEV-05: the 2025 dashboard's pre-match Battery check threshold in
dashboard.toml is satisfied by the simulator's resting supply voltage.
"""

from pathlib import Path
import tomllib
import unittest

from python.runfiles import runfiles

# Matches talOS/hardware/feedback.h:kSimRestingSupplyV.
SIM_RESTING_SUPPLY_V = 12.8
_DASHBOARD_RLOCATION = "_main/main_processor/configuration/dashboard.toml"


def _battery_threshold() -> float:
    path = runfiles.Create().Rlocation(_DASHBOARD_RLOCATION)
    if not path:
        raise RuntimeError(f"dashboard.toml runfile not found: {_DASHBOARD_RLOCATION}")
    dashboard = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    for widget in dashboard.get("widgets", []):
        for item in widget.get("items", []):
            if item.get("channel") == "hw/status/battery_v":
                return float(item["at_least"])
    raise AssertionError("dashboard.toml has no hw/status/battery_v check")


class RestingSupplyTest(unittest.TestCase):
    # REQ-DEV-05
    def test_healthy_simulated_robot_passes_the_battery_check(self):
        threshold = _battery_threshold()
        self.assertGreater(threshold, 0.0)
        self.assertLessEqual(threshold, SIM_RESTING_SUPPLY_V)


if __name__ == "__main__":
    unittest.main()
