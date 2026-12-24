"""Fast classification regressions; no simulation or reserved-angle campaign."""
import importlib
from types import SimpleNamespace
import unittest

search = importlib.import_module("sim07-search")
validate = importlib.import_module("sim07-validate")


def screen(stop, duration, rms, exit_code=0):
    summary = f"{stop};{duration};10;20;2;0.1;{rms};100;0;10;0.1;0.1;0;0;-1;0;0;0"
    return search.trajectory(SimpleNamespace(returncode=exit_code, stdout=summary))


class Screening(unittest.TestCase):
    def test_explicit_early_failure(self):
        for stop in ("Contact", "Slip", "InfeasibleTorque", "Control(Production(GyroOnlyNotAllowed))"):
            self.assertEqual(screen(stop, 300_000_000, "NaN"), "TRAJECTORY_FAIL")

    def test_horizon_and_incomplete(self):
        self.assertEqual(screen("Horizon", 60_000_000_000, 0.1), "TRAJECTORY_PASS")
        self.assertEqual(screen("Horizon", 60_000_000_000, 0.6), "TRAJECTORY_FAIL")
        self.assertEqual(screen("Horizon", 3_000_000_000, 0.1), "INCOMPLETE")
        self.assertEqual(screen("Horizon", 60_000_000_000, "NaN"), "INCOMPLETE")
        self.assertEqual(screen("Horizon", 60_000_000_000, 0.1, 1), "ERROR")

    def test_campaign_exit_policy(self):
        for phase in ("primary", "diagnostic"):
            for status in ("ERROR", "INVALID_SUMMARY", "INCOMPLETE"):
                self.assertTrue(validate.failed_evidence(phase, status, "hash"))
            self.assertTrue(validate.failed_evidence(phase, "TRAJECTORY_PASS", ""))
            self.assertFalse(validate.failed_evidence(phase, "TRAJECTORY_PASS", "hash"))
        self.assertTrue(validate.failed_evidence("primary", "TRAJECTORY_FAIL", "hash"))
        self.assertFalse(validate.failed_evidence("diagnostic", "TRAJECTORY_FAIL", "hash"))


if __name__ == "__main__":
    unittest.main()
