"""The stepped simulator plays each autonomous routine to its full score."""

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
# A Coral released a millimetre off snags the claw as it backs away about once
# in 20 runs, and any change to the robot draws those runs anew. One of three
# may snag; a routine that is broken fails them all.
SEEDS = (1, 2, 3)
MIN_FULL_SCORES = 2


def rlocation(variable):
    return runfiles.Create().Rlocation(os.environ[variable], source_repo="")


def run(routine, seed, trace=None):
    """(blue points, whether the routine finished, the summary line)."""
    command = [rlocation("STEPPED_SIM"), "--config", rlocation("CONFIG"),
               "--auto", routine, "--seed", str(seed)]
    if trace is not None:
        command += ["--trace-out", str(trace)]
    done = subprocess.run(command, capture_output=True, text=True,
                          timeout=RUN_TIMEOUT_S, check=False)
    summary = re.search(r"blue_points=(\d+) .*finished_s=(\S+)", done.stdout)
    if done.returncode != 0 or summary is None:
        raise AssertionError(f"{command} exited {done.returncode}:\n"
                             f"{done.stdout}{done.stderr}")
    return int(summary.group(1)), summary.group(2) != "never", done.stdout


class SteppedSimTest(unittest.TestCase):

    # REQ-R2, REQ-R3, REQ-R4, REQ-DEV-63
    def test_every_routine_scores_in_full(self):
        for routine, points in ROUTINE_POINTS.items():
            with self.subTest(routine=routine):
                runs = [run(routine, seed) for seed in SEEDS]
                full = sum(scored == points and finished
                           for scored, finished, _ in runs)
                self.assertGreaterEqual(
                    full, MIN_FULL_SCORES, [line for _, _, line in runs])

    # REQ-DEV-63
    def test_a_seed_repeats_exactly_and_another_differs(self):
        with tempfile.TemporaryDirectory() as directory:
            traces = []
            for index, seed in enumerate((1, 1, 2)):
                trace = Path(directory) / f"{index}.csv"
                run("preload_l4", seed, trace)
                traces.append(trace.read_bytes())
        self.assertGreater(traces[0].count(b"\n"), 1)
        self.assertEqual(traces[0], traces[1])
        self.assertNotEqual(traces[0], traces[2])


if __name__ == "__main__":
    unittest.main()
