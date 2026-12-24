"""Short dependency-free gate regressions; no identification campaign in CI."""
import math
import unittest
from sim09_checks import (BETA, WRONG, TRAIN, HELD, SEEDS, scale_parameters, i1_gate,
                          i2_gate, prediction_gate, angle_consistency)


class Gates(unittest.TestCase):
    def test_frozen_wrong_reference(self):
        self.assertAlmostEqual(BETA, 39.2266, places=12)
        self.assertAlmostEqual(WRONG, 47.07192, places=12)
        self.assertAlmostEqual(WRONG / BETA, 1.2, places=12)

    def test_scale_and_profile(self):
        p = (2., .5, .001, .03, .15, .04)
        self.assertEqual(scale_parameters(p, 2), (4., 1., .002, .06, .15, .08))
        cases = dict.fromkeys(("F3-2", "F3-3", "F3-1.7", "CE1", "CE2"), 0.)
        rank = {"scale_profile_max_si": [0.]*4, "scale_profile_whitened": [0.]*4,
                "lumped_profile_max_si": [0.]*3, "lumped_profile_whitened": [0.]*3}
        self.assertTrue(i1_gate(cases, 0., rank))
        self.assertFalse(i1_gate(cases, 0., dict(rank, scale_profile_whitened=[0.,313.,0.,0.])))
        self.assertFalse(i1_gate(cases, 0., dict(rank, lumped_profile_max_si=[0.,1.01e-8,0.])))
        self.assertFalse(i1_gate(cases, 0., dict(rank, scale_profile_max_si=[])))
        self.assertFalse(i1_gate(cases, float("nan"), rank))

    def test_frozen_partitions_and_gates(self):
        self.assertEqual(TRAIN, (-.15,-.05,.05,.15))
        self.assertEqual(HELD, (-.2,-.1,.1,.2))
        self.assertEqual(len(set(SEEDS)), 20)
        counts = dict.fromkeys(map(str, TRAIN), 18)
        clean = [{"status":"ESTIMATE","relative_error":.01}]*4
        self.assertTrue(i2_gate(clean, counts))
        self.assertFalse(i2_gate(clean, dict(counts, **{"0.05":17})))
        self.assertFalse(i2_gate([dict(clean[0], relative_error=.01001)]*4, counts))
        wrong = [.1,.2,1.]
        self.assertTrue(prediction_gate([.01,.05,.2], wrong))
        for i, x in enumerate([.010001,.050001,.200001]):
            a = [0.,0.,0.]
            a[i] = x
            self.assertFalse(prediction_gate(a, wrong))
        self.assertFalse(prediction_gate([.006,0.,0.], [.01,.2,1.]))
        self.assertFalse(prediction_gate(wrong, wrong))
        self.assertTrue(prediction_gate([1e-8,0.,0.], [0.,.2,1.]))
        self.assertFalse(prediction_gate([1.01e-8,0.,0.], [0.,.2,1.]))

    def test_i3_relative_boundary_each_component(self):
        wrong = [.01, .05, .2]
        half = [.005, .025, .1]
        self.assertTrue(prediction_gate(half, wrong))
        for i in range(3):
            with self.subTest(component=i):
                # The next representable float above 50%, still below the
                # absolute limit, must fail independently on every channel.
                above = [0., 0., 0.]
                above[i] = math.nextafter(half[i], math.inf)
                self.assertFalse(prediction_gate(above, wrong))
                zero_wrong = wrong.copy()
                zero_wrong[i] = 0.
                at_zero = [0., 0., 0.]
                at_zero[i] = 1e-8
                self.assertTrue(prediction_gate(at_zero, zero_wrong))
                at_zero[i] = math.nextafter(1e-8, math.inf)
                self.assertFalse(prediction_gate(at_zero, zero_wrong))

    def test_angle_consistency(self):
        rows = [dict(angle=a,status="ESTIMATE",beta=39.2,sensitivity=30.) for a in TRAIN]
        self.assertEqual(angle_consistency(rows)["status"], "CONSISTENT")
        rows[1]["beta"] = 37.
        self.assertEqual(angle_consistency(rows)["status"], "INCONSISTENT")
        rows[1]["status"] = "REJECTED"
        self.assertEqual(angle_consistency(rows)["status"], "INDIVIDUAL_REJECTION")
        self.assertEqual(angle_consistency(rows[:-1])["status"], "INCOMPLETE")


if __name__ == "__main__":
    unittest.main()
