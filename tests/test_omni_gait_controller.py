#!/usr/bin/env python3
"""Unit tests for the four-leg omnidirectional gait and IMU attitude controller."""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.leg_kinematics import MOTOR_POSITION_LIMITS_DEG
from tools.omni_gait_controller import (
    _swing_lift,
    _low_friction_swing,
    LEG_ORDER,
    ImuState,
    OmniGaitConfig,
    OmniGaitController,
    OmniVelocityCmd,
    fk_leg_base,
    ik_leg_base,
)


class OmniGaitControllerTest(unittest.TestCase):
    def test_default_stand_walk_and_stop_share_nominal_height(self):
        for vx in (0.16, -0.16):
            ctrl = OmniGaitController(OmniGaitConfig(trot_vx_trim_m_s=0.0))
            original = ctrl.nominal_stance_angles_deg()
            for leg in LEG_ORDER:
                self.assertAlmostEqual(original[leg][0], 13.90 if leg.startswith("F") else 9.30, places=2)
                self.assertAlmostEqual(fk_leg_base(leg, *original[leg])[2], -0.240 if leg.startswith("F") else -0.250)
            for i in range(550):
                cmd = OmniVelocityCmd(vx if i < 320 else 0.0)
                out = ctrl.step(0.01, cmd, ImuState())
                self.assertEqual(out.height_shift_m, 0.0)
                for leg in LEG_ORDER:
                    if out.in_stance[leg]:
                        self.assertAlmostEqual(out.foot_pos_base[leg][2], -0.240 if leg.startswith("F") else -0.250)
                        lo, hi = (11.0, 14.5) if leg.startswith("F") else (6.9, 9.8)
                        self.assertTrue(lo <= out.joint_deg[leg][0] <= hi)
            self.assertFalse(out.is_trotting)
            self.assertAlmostEqual(out.height_shift_m, 0)
            for leg in LEG_ORDER:
                for a, b in zip(out.joint_deg[leg], original[leg]):
                    self.assertAlmostEqual(a, b)

    def test_knee_reserve_with_imu_and_interrupted_settling(self):
        ctrl = OmniGaitController(OmniGaitConfig(stand_height_m=0.240, walk_height_m=0.285, rear_height_offset_m=0.0))
        imu = ImuState(roll_rad=0.12, pitch_rad=-0.14)
        previous = 0.0
        minimum = 90.0
        for i in range(640):
            cmd = OmniVelocityCmd(0.14, 0.105, -0.4) if i < 240 or i > 350 else OmniVelocityCmd()
            out = ctrl.step(0.01, cmd, imu)
            self.assertLess(abs(out.height_shift_m - previous), 0.00082)
            previous = out.height_shift_m
            for leg in LEG_ORDER:
                minimum = min(minimum, out.joint_deg[leg][0])
                xyz = fk_leg_base(leg, *out.joint_deg[leg])
                for a, b in zip(xyz, out.foot_pos_base[leg]):
                    self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(minimum, -19.0)
        ctrl.reset()
        self.assertEqual(ctrl.step(0.01, OmniVelocityCmd(), ImuState()).height_shift_m, 0)

    def test_heading_locks_on_each_departure_after_repositioning(self):
        ctrl = OmniGaitController(OmniGaitConfig(trot_vx_trim_m_s=0.0))
        ctrl.reset(initial_yaw_rad=0.0)
        for degrees, cmd, trot in [
            (72.6, OmniVelocityCmd(vx_m_s=0.18), False),
            (-38.0, OmniVelocityCmd(vx_m_s=-0.16), False),
            (110.0, OmniVelocityCmd(vy_m_s=0.12), False),
            (20.0, OmniVelocityCmd(), True),
        ]:
            imu = ImuState(yaw_rad=math.radians(degrees))
            ctrl.step(0.01, OmniVelocityCmd(), ImuState(yaw_rad=imu.yaw_rad - 0.2))
            for _ in range(100):
                out = ctrl.step(0.01, cmd, imu, always_trot=trot)
                self.assertAlmostEqual(out.yaw_target_rad, imu.yaw_rad)
                self.assertAlmostEqual(out.yaw_correction_rad_s, 0.0)
            self.assertTrue(out.is_trotting)
            for _ in range(120):
                out = ctrl.step(0.01, OmniVelocityCmd(), imu)
            self.assertFalse(out.is_trotting)

    def test_heading_held_across_wrap_and_through_deceleration(self):
        cfg = OmniGaitConfig(yaw_kp=0.5, yaw_kd=0.08)
        ctrl = OmniGaitController(cfg)
        forward = OmniVelocityCmd(vx_m_s=0.18)
        for _ in range(100):
            ctrl.step(0.01, forward, ImuState(yaw_rad=math.radians(179)))
        imu = ImuState(yaw_rad=math.radians(-179), gyro_z_rad_s=0.1)
        for cmd in (forward, OmniVelocityCmd()):
            out = ctrl.step(0.01, cmd, imu)
            self.assertTrue(out.is_trotting)
            self.assertAlmostEqual(out.yaw_target_rad, math.radians(179))
            self.assertAlmostEqual(out.yaw_correction_rad_s, -math.radians(1) - 0.008)
        out = ctrl.step(0.01, forward, ImuState(yaw_rad=0))
        self.assertAlmostEqual(out.yaw_correction_rad_s, 0.45)
        cfg.imu_enabled = False
        self.assertEqual(ctrl.step(0.01, forward, ImuState()).yaw_correction_rad_s, 0.0)

    def test_turn_while_walking_updates_heading_without_stopping(self):
        ctrl = OmniGaitController()
        forward = OmniVelocityCmd(vx_m_s=0.18)
        for _ in range(50):
            ctrl.step(0.01, forward, ImuState())
        for i in range(100):
            out = ctrl.step(0.01, OmniVelocityCmd(0.18, 0, 0.45), ImuState(yaw_rad=i * 0.004))
            if i > 2:
                self.assertAlmostEqual(out.yaw_correction_rad_s, 0)
                self.assertAlmostEqual(out.yaw_target_rad, i * 0.004)
        for _ in range(60):
            out = ctrl.step(0.01, forward, ImuState(yaw_rad=0.4))
        self.assertAlmostEqual(out.yaw_target_rad, 0.4)
        self.assertAlmostEqual(out.yaw_correction_rad_s, 0)
        out = ctrl.step(0.01, forward, ImuState(yaw_rad=0.35))
        self.assertGreater(out.yaw_correction_rad_s, 0)

    def test_horizontal_velocity_matches_stance_at_both_transitions(self):
        for vx, vy in ((.16, 0), (-.16, 0), (0, .12), (0, -.12)):
            cfg = OmniGaitConfig(trot_vx_trim_m_s=0.0)
            ctrl = OmniGaitController(cfg)
            cmd = OmniVelocityCmd(vx, vy)
            for _ in range(180):
                ctrl.step(.01, cmd, ImuState())
            dt = 1e-5
            for boundary in (0, cfg.duty_factor):
                ctrl.phase = (boundary - 2 * dt / cfg.trot_period_s) % 1
                pts = [ctrl.step(dt, cmd, ImuState()).foot_pos_base["FL"] for _ in range(3)]
                for start, end in zip(pts, pts[1:]):
                    for axis, v in enumerate((vx, vy)):
                        self.assertAlmostEqual((end[axis] - start[axis]) / dt, -v, delta=.0001)

    def test_directional_compensation_only_for_forward_and_left(self):
        for vx, vy in [(0.145, 0), (0, 0.12), (-0.16, 0), (0, -0.12)]:
            cmd = OmniVelocityCmd(vx, vy)
            controllers = [
                OmniGaitController(OmniGaitConfig.usb_defaults(
                    low_friction=True, directional_compensation=enabled, step_height_m=0.026))
                for enabled in (False, True)
            ]
            for _ in range(140):
                old, new = [ctrl.step(0.01, cmd, ImuState()) for ctrl in controllers]
            if vx > 0 or vy > 0:
                self.assertNotEqual(old.foot_pos_base, new.foot_pos_base)
            else:
                self.assertEqual(old.foot_pos_base, new.foot_pos_base)
            old, new = [ctrl.step(0.01, cmd, ImuState(yaw_rad=-0.05)) for ctrl in controllers]
            expected = 0.04 if vx > 0 or vy > 0 else 0.025
            self.assertAlmostEqual(old.yaw_correction_rad_s, 0.025)
            self.assertAlmostEqual(new.yaw_correction_rad_s, expected)

    def test_support_adjustment_and_reversal(self):
        for vx, vy, offset_x, offset_y, duty in [
            (0.145, 0.0, -0.003, 0.0, 0.545),
            (0.0, 0.12, 0.0, -0.012, 0.56),
        ]:
            ctrl = OmniGaitController(OmniGaitConfig.usb_defaults(low_friction=True, step_height_m=0.026))
            cmd = OmniVelocityCmd(vx, vy)
            for _ in range(140):
                ctrl.step(0.01, cmd, ImuState())
            ctrl.phase = duty / 2 - 0.01 / ctrl.cfg.trot_period_s
            out = ctrl.step(0.01, cmd, ImuState())
            x, y, _ = out.foot_pos_base["FL"]
            self.assertAlmostEqual(x, ctrl.nominal_foot["FL"][0] + offset_x)
            self.assertAlmostEqual(y, ctrl.nominal_foot["FL"][1] + offset_y)
            for _ in range(100):
                out = ctrl.step(0.01, OmniVelocityCmd(-vx, -vy), ImuState())
            ctrl.phase = ctrl.cfg.duty_factor / 2 - 0.01 / ctrl.cfg.trot_period_s
            out = ctrl.step(0.01, OmniVelocityCmd(-vx, -vy), ImuState())
            self.assertAlmostEqual(out.foot_pos_base["FL"][0], ctrl.nominal_foot["FL"][0])
            self.assertAlmostEqual(out.foot_pos_base["FL"][1], ctrl.nominal_foot["FL"][1])

    def test_slick_forward_stance_sweep(self):
        cfg = OmniGaitConfig.usb_defaults(low_friction=True, step_height_m=0.026, slick_floor=True)
        ctrl = OmniGaitController(cfg)
        cmd = OmniVelocityCmd(0.145)
        for _ in range(140):
            ctrl.step(0.01, cmd, ImuState())
        duty = 0.56
        half_stride = cmd.vx_m_s * cfg.trot_period_s * duty / 2
        center = ctrl.nominal_foot["FL"][0] - 0.007
        dt = 1e-5
        for phase, expected in [(0, center + half_stride), (duty / 2, center - 0.08 * half_stride),
                                (duty, center - half_stride)]:
            ctrl.phase = (phase - 2 * dt / cfg.trot_period_s) % 1
            points = [ctrl.step(dt, cmd, ImuState()).foot_pos_base["FL"][0] for _ in range(3)]
            self.assertAlmostEqual(points[1], expected)
            if phase in (0, duty):
                for a, b in zip(points, points[1:]):
                    self.assertAlmostEqual((b - a) / dt, -cmd.vx_m_s, delta=0.0004)

    def test_slick_floor_preserves_reverse_and_right_trajectories(self):
        for cmd in (OmniVelocityCmd(-0.16), OmniVelocityCmd(0, -0.12), OmniVelocityCmd(0, 0, 0.45)):
            profiles = [OmniGaitController(OmniGaitConfig.usb_defaults(
                low_friction=True, step_height_m=0.026, slick_floor=enabled)) for enabled in (False, True)]
            for _ in range(160):
                normal, slick = [ctrl.step(0.01, cmd, ImuState()) for ctrl in profiles]
                self.assertEqual(slick.joint_deg, normal.joint_deg)

    def test_startup_compensation_only_on_departure(self):
        for vx, vy, fast in [(0.145, 0, True), (0, 0.12, True), (-0.16, 0, False), (0, -0.12, False)]:
            ctrl = OmniGaitController(OmniGaitConfig.usb_defaults(low_friction=True, step_height_m=0.026))
            for _ in range(60):
                ctrl.step(0.01, OmniVelocityCmd(vx, vy), ImuState())
            self.assertEqual(ctrl._lift_scale == 1.0, fast)
            for _ in range(150):
                out = ctrl.step(0.01, OmniVelocityCmd(), ImuState())
            self.assertFalse(out.is_trotting)
            self.assertEqual(out.gait_phase, 0.0)
            self.assertEqual(ctrl._lift_scale, 0.0)
            self.assertEqual(out.foot_pos_base, ctrl.nominal_foot)

    def test_low_friction_swing_matches_stance_velocity(self):
        duty = 0.52
        dt = 1e-6
        for weight in (0.0, 0.5, 1.0):
            for end, sign in [(0.0, 1), (1.0, -1)]:
                x, z = _low_friction_swing(end, duty, weight)
                next_x, _ = _low_friction_swing(end + sign * dt, duty, weight)
                self.assertAlmostEqual(x, 2 * end - 1)
                self.assertAlmostEqual(z, 0)
                self.assertAlmostEqual((next_x - x) / (sign * dt), -2 * (1 - duty) / duty, delta=0.0001)
        heights = [_low_friction_swing(i / 1000, duty)[1] for i in range(1001)]
        self.assertAlmostEqual(max(heights), 1.0, places=4)

    def test_swing_lift(self):
        heights = [_swing_lift(i / 1000) for i in range(1001)]
        self.assertEqual(heights[0], 0.0)
        self.assertEqual(heights[500], 1.0)
        self.assertEqual(heights[:501], sorted(heights[:501]))
        for a, b in zip(heights, reversed(heights)):
            self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(heights[250], math.sin(math.pi / 4) ** 1.35)
        self.assertLess(heights[1], 0.001)
        self.assertLess(1.0 - heights[499], 0.0001)

    def test_four_leg_fk_ik_roundtrip(self) -> None:
        poses = [
            (10.0, -42.0, 0.0),
            (25.0, -55.0, 12.0),
            (-5.0, -30.0, -15.0),
            (40.0, -70.0, 8.0),
        ]
        for leg in LEG_ORDER:
            for knee, pitch, roll in poses:
                xyz = fk_leg_base(leg, knee, pitch, roll)
                k2, p2, r2 = ik_leg_base(leg, *xyz)
                self.assertAlmostEqual(knee, k2, places=4, msg=f"{leg} knee mismatch")
                self.assertAlmostEqual(pitch, p2, places=4, msg=f"{leg} pitch mismatch")
                self.assertAlmostEqual(roll, r2, places=4, msg=f"{leg} roll mismatch")

    def test_left_right_abduction_symmetry(self) -> None:
        # Positive hip_roll abducts outward: FL/RL move toward +Y, FR/RR move toward -Y.
        fl0 = fk_leg_base("FL", 10.0, -42.0, 0.0)
        fl_ab = fk_leg_base("FL", 10.0, -42.0, 15.0)
        fr0 = fk_leg_base("FR", 10.0, -42.0, 0.0)
        fr_ab = fk_leg_base("FR", 10.0, -42.0, 15.0)
        self.assertGreater(fl_ab[1], fl0[1] + 0.04)
        self.assertLess(fr_ab[1], fr0[1] - 0.04)
        self.assertAlmostEqual(fl_ab[2], fr_ab[2], places=5)

    def test_imu_roll_and_pitch_compensation_signs(self) -> None:
        ctrl = OmniGaitController(OmniGaitConfig(imu_lpf_hz=1000.0))
        # Positive roll -> right side dips -> right feet must push further down (more negative z).
        out_roll = ctrl.step(0.05, OmniVelocityCmd(0.0, 0.0, 0.0), ImuState(roll_rad=0.10))
        self.assertLess(out_roll.foot_pos_base["FR"][2], out_roll.foot_pos_base["FL"][2])
        self.assertLess(out_roll.foot_pos_base["RR"][2], out_roll.foot_pos_base["RL"][2])

        # Positive pitch -> nose dips -> front feet must push further down (more negative z).
        ctrl.reset()
        out_pitch = ctrl.step(0.05, OmniVelocityCmd(0.0, 0.0, 0.0), ImuState(pitch_rad=0.10))
        self.assertLess(out_pitch.foot_pos_base["FL"][2], out_pitch.foot_pos_base["RL"][2])
        self.assertLess(out_pitch.foot_pos_base["FR"][2], out_pitch.foot_pos_base["RR"][2])

    def test_omni_trot_respects_hardware_limits_and_settles_on_stop(self) -> None:
        ctrl = OmniGaitController()
        cmds = [
            OmniVelocityCmd(0.35, 0.0, 0.0),
            OmniVelocityCmd(0.0, 0.22, 0.0),
            OmniVelocityCmd(0.0, 0.0, 0.75),
            OmniVelocityCmd(0.25, -0.15, 0.40),
        ]
        for cmd in cmds:
            for _ in range(150):
                out = ctrl.step(0.005, cmd, ImuState(roll_rad=0.03, pitch_rad=-0.02))
                for leg in LEG_ORDER:
                    for slot, val in enumerate(out.joint_deg[leg]):
                        lo, hi = MOTOR_POSITION_LIMITS_DEG[slot]
                        self.assertGreaterEqual(val, lo - 1e-6)
                        self.assertLessEqual(val, hi + 1e-6)
        self.assertTrue(out.is_trotting)

        # Command zero velocity and confirm it settles cleanly to 4-foot stance.
        for _ in range(400):
            out = ctrl.step(0.005, OmniVelocityCmd(0.0, 0.0, 0.0), ImuState())
        self.assertFalse(out.is_trotting)
        self.assertTrue(all(out.in_stance.values()))

    def test_usb_mit_frame_format(self) -> None:
        ctrl = OmniGaitController()
        frame = ctrl.format_usb_mit_frame(ctrl.nominal_stance_angles_deg())
        self.assertTrue(frame.startswith("AL"))
        self.assertTrue(frame.endswith("Z"))
        for axis in ("A", "B", "C", "D", "E", "F", "a", "b", "c", "d", "e", "f"):
            self.assertIn(f"{axis}L", frame)


if __name__ == "__main__":
    unittest.main()
