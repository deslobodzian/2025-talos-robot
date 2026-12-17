"""Paired virtual-clock fusion accuracy gate for the 2025 robot stack."""

import unittest

from accuracy import CONFIG, assert_accuracy_gate


class AccuracyScenarioTest(unittest.TestCase):
    # REQ-DEV-05
    def test_fusion_accuracy_and_healthy_same_input_improvement(self):
        assert_accuracy_gate(self, CONFIG)


if __name__ == "__main__":
    unittest.main()
