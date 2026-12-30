"""Offline regression tests for the video-specific experiment."""
import math
import unittest

try:
    import mujoco
    import numpy as np
except ImportError:
    raise unittest.SkipTest("需要 MuJoCo 和 NumPy")

from tools.omni_gait_controller import ImuState, OmniVelocityCmd
from tools.tile_replay import SEQUENCE, controller


class ReplayTests(unittest.TestCase):
    def test_unchanged_directions_after_full_stop(self):
        current, candidate = controller("current"), controller("candidate")
        for name, start, release, end, cmd in SEQUENCE:
            for i in range(round((end - start) * 100)):
                v = cmd if i < round((release - start) * 100) else OmniVelocityCmd()
                imu = ImuState(.015 * math.cos(i / 10), .012, .03, .02, .01)
                reference = current.step(.01, v, imu)
                result = candidate.step(.01, v, imu)
                if name in ("forward", "right"):
                    self.assertEqual(reference, result)
            self.assertFalse(candidate.trotting)

    def test_reset_and_nominal_pose(self):
        ctrl = controller("candidate")
        self.assertEqual(ctrl.nominal_stance_angles_deg(),
                         controller("current").nominal_stance_angles_deg())
        for _ in range(100):
            ctrl.step(.01, SEQUENCE[1][-1], ImuState(.1))
        self.assertTrue(ctrl.trotting)
        self.assertNotEqual(ctrl.cfg.duty_factor, ctrl.default_duty)
        ctrl.reset()
        self.assertEqual(ctrl.mean_roll, 0.)
        self.assertIsNone(ctrl.filtered)
        self.assertEqual(ctrl.cfg.duty_factor, ctrl.default_duty)

    def test_imu_disabled(self):
        a, b = controller("current"), controller("candidate")
        a.cfg.imu_enabled = b.cfg.imu_enabled = False
        for _ in range(150):
            cmd = SEQUENCE[2][-1]
            self.assertEqual(a.step(.01, cmd, ImuState(.1)), b.step(.01, cmd, ImuState(.1)))
