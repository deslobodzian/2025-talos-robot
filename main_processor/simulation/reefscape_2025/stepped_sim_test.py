"""The stepped simulator plays each autonomous routine to its full score."""

import math
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles

RUN_TIMEOUT_S = 60
# What each routine scores in the launcher's simulator (sim_tester's autos).
ROUTINE_POINTS = {
    "preload_l4": 7,
    "reef_coral_cycle": 14,
    "coral_and_algae_cycle": 13,
    "ground_coral_cycle": 14,
}
# Blue start pose (1.6241, 0, 0) rotated 180 deg around field centre for Red.
RED_START_POSE = f"-1.6241,0,{math.pi:.8f}"
# Every routine runs cleanly across all three fixed seeds on both alliances.
SEEDS = (1, 2, 3)


def rlocation(variable):
    return runfiles.Create().Rlocation(os.environ[variable], source_repo="")


def run(routine, seed, alliance="blue", trace=None):
    """(alliance points, opponent points, finished, summary line)."""
    command = [rlocation("STEPPED_SIM"), "--config", rlocation("CONFIG"),
               "--auto", routine, "--seed", str(seed)]
    if alliance == "red":
        command += ["--alliance", "red", "--start-pose", RED_START_POSE]
    if trace is not None:
        command += ["--trace-out", str(trace)]
    done = subprocess.run(command, capture_output=True, text=True,
                          timeout=RUN_TIMEOUT_S, check=False)
    summary = re.search(
        r"blue_points=(\d+) red_points=(\d+) finished_s=(\S+)", done.stdout)
    if done.returncode != 0 or summary is None:
        raise AssertionError(f"{command} exited {done.returncode}:\n"
                             f"{done.stdout}{done.stderr}")
    points = int(summary.group(1 if alliance == "blue" else 2))
    other_points = int(summary.group(2 if alliance == "blue" else 1))
    return points, other_points, summary.group(3) != "never", done.stdout


class SteppedSimTest(unittest.TestCase):

    # REQ-R2, REQ-R3, REQ-R4, REQ-DEV-63
    def test_every_routine_scores_in_full(self):
        for alliance in ("blue", "red"):
            for routine, points in ROUTINE_POINTS.items():
                with self.subTest(alliance=alliance, routine=routine):
                    runs = [run(routine, seed, alliance=alliance)
                            for seed in SEEDS]
                    for scored, other, finished, line in runs:
                        self.assertEqual(scored, points, line)
                        self.assertEqual(other, 0, line)
                        self.assertTrue(finished, line)

    # REQ-DEV-63
    def test_a_seed_repeats_exactly_and_another_differs(self):
        with tempfile.TemporaryDirectory() as directory:
            traces = []
            for index, seed in enumerate((1, 1, 2)):
                trace = Path(directory) / f"{index}.csv"
                run("preload_l4", seed, trace=trace)
                traces.append(trace.read_bytes())
        self.assertGreater(traces[0].count(b"\n"), 1)
        self.assertEqual(traces[0], traces[1])
        self.assertNotEqual(traces[0], traces[2])


if __name__ == "__main__":
    unittest.main()
