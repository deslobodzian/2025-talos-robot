"""End-to-end live Sim Tester acceptance gate for the 2025 REEFSCAPE robot stack.

Runs C1-C5 across both `PerturbationTier.T0` (nominal) and `PerturbationTier.T1`
(domain randomized), delegating full-graph session orchestration and Virtual DS
driving to `sim_tester`.
"""

from __future__ import annotations

import unittest

from frc.simulation import gauntlet

import sim_tester
from sim_tester_grading import format_scorecard


class SimAcceptanceTest(unittest.TestCase):
    """Full-stack live REEFSCAPE acceptance verification across T0 and T1."""

    def _assert_tier_passes(self, tier: gauntlet.PerturbationTier, seed: int) -> None:
        report = sim_tester.run_acceptance_suite(tier=tier, seed=seed)
        scorecard = format_scorecard(report)
        print(scorecard, flush=True)
        for check in report.checks:
            with self.subTest(tier=tier.value, check=check.check_id):
                failed = [
                    f"{m.name}: measured={m.measured} (threshold={m.threshold})"
                    for m in check.metrics
                    if not m.passed
                ]
                self.assertTrue(
                    check.passed,
                    f"[{tier.value}] {check.check_id} ({check.title}) failed:\n"
                    + "\n".join(failed)
                    + "\n\n"
                    + scorecard,
                )
        self.assertTrue(report.passed, scorecard)

    # REQ-R2, REQ-R3, REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-38, REQ-DEV-43,
    # REQ-DEV-57, REQ-SAFE-33, REQ-SAFE-49
    def test_t0_and_t1_acceptance_suites_pass_c1_through_c5(self):
        for tier in (gauntlet.PerturbationTier.T0, gauntlet.PerturbationTier.T1):
            with self.subTest(tier=tier.value):
                self._assert_tier_passes(tier, seed=1)


if __name__ == "__main__":
    unittest.main()
