"""Verify right-rear leg kinematics, gait safety limits, and USB CDC streaming on a Linux PTY."""
import os
from pathlib import Path
import pty
import re
import select
import subprocess
import sys
import time
import tty
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from leg_kinematics import (
    GaitParams,
    MOTOR_POSITION_LIMITS_DEG,
    MOTOR_SPEED_LIMITS_RAD_S,
    RightRearLegGeometry,
    build_gait_plan,
    fk_right_rear,
    format_six_axis_command,
    ik_right_rear,
    sample_cycloid_foot,
)
from usb_motor import validate


POS_CMD_RE = re.compile(
    r"AL([+-]?\d+(?:\.\d+)?)V([+-]?\d+(?:\.\d+)?)"
    r"BL([+-]?\d+(?:\.\d+)?)V([+-]?\d+(?:\.\d+)?)"
    r"CL([+-]?\d+(?:\.\d+)?)V([+-]?\d+(?:\.\d+)?)"
    r"DL([+-]?\d+(?:\.\d+)?)V([+-]?\d+(?:\.\d+)?)"
    r"EL([+-]?\d+(?:\.\d+)?)V([+-]?\d+(?:\.\d+)?)"
    r"FL([+-]?\d+(?:\.\d+)?)V([+-]?\d+(?:\.\d+)?)Z"
)


class LegKinematicsTest(unittest.TestCase):
    def test_urdf_zero_and_reference_poses(self):
        geom = RightRearLegGeometry()
        # knee=60, hip_pitch=0, hip_roll=0 corresponds to URDF (q1=0, q2=0, q3=0).
        x, y, z = fk_right_rear(60.0, 0.0, 0.0, geom)
        self.assertAlmostEqual(x, 0.16635, places=4)
        self.assertAlmostEqual(y, -0.05951, places=5)
        self.assertAlmostEqual(z, -0.21375, places=4)

        # knee=60, hip_pitch=30, hip_roll=0 corresponds to URDF (q1=0, q2=-30 deg, q3=0).
        x2, y2, z2 = fk_right_rear(60.0, 30.0, 0.0, geom)
        self.assertAlmostEqual(x2, 0.0372, places=3)
        self.assertAlmostEqual(y2, -0.05951, places=5)
        self.assertAlmostEqual(z2, -0.2683, places=3)

    def test_fk_ik_roundtrip_3d(self):
        for roll_sign in (1.0, -1.0):
            for knee_zero in (55.0, 60.0):
                geom = RightRearLegGeometry(knee_zero_urdf_deg=knee_zero, roll_sign=roll_sign)
                for knee, hip_p, hip_r in (
                    (45.0, 40.0, 0.0),
                    (30.0, 50.0, 15.0),
                    (75.0, 25.0, -20.0),
                    (52.0, 42.0, 0.0),
                    (20.0, 60.0, 10.0),
                ):
                    xyz = fk_right_rear(knee, hip_p, hip_r, geom)
                    k2, p2, r2 = ik_right_rear(*xyz, geom=geom)
                    self.assertAlmostEqual(k2, knee, places=7)
                    self.assertAlmostEqual(p2, hip_p, places=7)
                    self.assertAlmostEqual(r2, hip_r, places=7)

    def test_default_gait_plan_valid_and_within_dogh7_limits(self):
        for stance_profile in ("linear", "smooth"):
            params = GaitParams(stance_profile=stance_profile)
            plan = build_gait_plan(params)
            self.assertEqual(len(plan.waypoints), 150)

            # Starts at neutral standing pose (stand_x, nominal_y, stand_z).
            w0 = plan.waypoints[0]
            self.assertAlmostEqual(w0.x_m, params.stand_x_m, places=6)
            self.assertAlmostEqual(w0.z_m, params.stand_z_m, places=6)
            self.assertAlmostEqual(w0.hip_roll_deg, 0.0, places=6)

            for w in plan.waypoints:
                for val, (low, high) in zip(
                    (w.knee_deg, w.hip_pitch_deg, w.hip_roll_deg), MOTOR_POSITION_LIMITS_DEG
                ):
                    self.assertGreaterEqual(val, low + 2.0)
                    self.assertLessEqual(val, high - 2.0)
                for vel, limit in zip(
                    (w.knee_vel_rad_s, w.hip_pitch_vel_rad_s, w.hip_roll_vel_rad_s),
                    MOTOR_SPEED_LIMITS_RAD_S,
                ):
                    self.assertGreater(vel, 0.0)
                    self.assertLessEqual(vel, limit)
                cmd = format_six_axis_command(
                    (w.knee_deg, w.hip_pitch_deg, w.hip_roll_deg, 10.0, 20.0, -5.0),
                    (w.knee_vel_rad_s, w.hip_pitch_vel_rad_s, w.hip_roll_vel_rad_s, 0.25, 0.25, 0.25),
                )
                self.assertEqual(validate(cmd), cmd)

    def test_rejects_overspeed_and_unreachable_gait(self):
        with self.assertRaises(ValueError):
            build_gait_plan(GaitParams(stride_x_m=0.10, step_height_m=0.05, period_s=0.8))
        with self.assertRaises(ValueError):
            build_gait_plan(GaitParams(stand_z_m=-0.38))
        with self.assertRaises(ValueError):
            build_gait_plan(GaitParams(stand_x_m=0.18, stand_z_m=-0.22))

    def test_cycloid_continuity_and_swing_peak(self):
        params = GaitParams(stride_x_m=0.08, step_height_m=0.04, stand_z_m=-0.25, swing_ratio=0.5)
        x_apex, _, z_apex = sample_cycloid_foot(0.50, params)
        self.assertAlmostEqual(x_apex, 0.0, places=6)
        self.assertAlmostEqual(z_apex, -0.21, places=6)
        x_lo, _, z_lo = sample_cycloid_foot(0.25, params)
        self.assertAlmostEqual(x_lo, -0.04, places=6)
        self.assertAlmostEqual(z_lo, -0.25, places=6)


class UsbLegGaitToolTest(unittest.TestCase):
    def _format_fb_block(self, angles, faults=("NONE",) * 6, mcu_ms=1000):
        lines = []
        for idx, (axis, angle, fault) in enumerate(zip("ABCDEF", angles, faults), start=1):
            lines.append(
                f"[{mcu_ms} ms] {axis}(id={idx}) angle={angle:+0.2f} deg | speed=+0.000 rad/s | "
                f"torque_motor=+0.100 Nm | temp=26 C | enabled=ON | status=0x0001 | faults={fault} | age=0 ms\r\n"
            )
        return "".join(lines).encode("ascii")

    def test_dry_run_cli(self):
        for group in ("abc", "def"):
            result = subprocess.run(
                [sys.executable, "-B", str(ROOT / "tools/usb_leg_gait.py"), "--dry-run", "--motor-group", group],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("DogH7 右后腿单腿步态规划摘要", result.stdout)
            self.assertIn("Dry-Run 示例 USB 指令", result.stdout)

    def _run_pty_cycle(self, motor_group):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        cmd = [
            sys.executable, "-B", str(ROOT / "tools/usb_leg_gait.py"),
            "--device", port,
            "--motor-group", motor_group,
            "--stride-mm", "30",
            "--height-mm", "15",
            "--period", "1.0",
            "--rate", "20",
            "--cycles", "1",
            "--init-speed", "0.5",
            "--telemetry-interval", "0.2",
        ]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        captured = bytearray()
        rx_buf = ""
        current_angles = [40.0, 35.0, 0.0, 12.5, 25.0, -5.0]
        parsed_pos_cmds = []
        deadline = time.monotonic() + 8.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    chunk = os.read(master, 4096)
                    captured.extend(chunk)
                    rx_buf += chunk.decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame + "Z"
                        if full in ("QZ", "SZ"):
                            os.write(master, self._format_fb_block(current_angles))
                        else:
                            m = POS_CMD_RE.fullmatch(full)
                            self.assertIsNotNone(m, f"Unexpected frame: {full}")
                            vals = [float(m.group(k)) for k in range(1, 13, 2)]
                            parsed_pos_cmds.append(vals)
                            current_angles = vals
                            os.write(master, self._format_fb_block(current_angles))
                if process.poll() is not None:
                    while select.select([master], [], [], 0.02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertEqual(process.returncode, 0, stderr.decode() + stdout.decode())
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

        raw = captured.decode("ascii")
        self.assertTrue(raw.startswith("QZ"))
        self.assertTrue(raw.endswith("SZ"))
        self.assertGreaterEqual(len(parsed_pos_cmds), 21)
        return parsed_pos_cmds

    def test_pty_end_to_end_single_cycle_abc_holds_def(self):
        cmds = self._run_pty_cycle("abc")
        for vals in cmds:
            self.assertAlmostEqual(vals[3], 12.5, places=2)
            self.assertAlmostEqual(vals[4], 25.0, places=2)
            self.assertAlmostEqual(vals[5], -5.0, places=2)
        a_vals = [v[0] for v in cmds[1:]]
        b_vals = [v[1] for v in cmds[1:]]
        self.assertGreater(max(a_vals) - min(a_vals), 5.0)
        self.assertGreater(max(b_vals) - min(b_vals), 5.0)

    def test_pty_end_to_end_single_cycle_def_holds_abc(self):
        cmds = self._run_pty_cycle("def")
        for vals in cmds:
            self.assertAlmostEqual(vals[0], 40.0, places=2)
            self.assertAlmostEqual(vals[1], 35.0, places=2)
            self.assertAlmostEqual(vals[2], 0.0, places=2)
        d_vals = [v[3] for v in cmds[1:]]
        e_vals = [v[4] for v in cmds[1:]]
        self.assertGreater(max(d_vals) - min(d_vals), 5.0)
        self.assertGreater(max(e_vals) - min(e_vals), 5.0)

    def test_pty_drains_stale_err_format_before_qz(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        process = subprocess.Popen(
            [
                sys.executable, "-B", str(ROOT / "tools/usb_leg_gait.py"),
                "--device", port, "--stand-only", "--stand-hold-s", "0.05", "--init-speed", "0.5",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        captured = bytearray()
        rx_buf = ""
        angles = [49.74, 42.75, 0.0, 0.0, 0.0, 0.0]
        stale_injected = False
        deadline = time.monotonic() + 5.0
        try:
            # Inject stale MCU TX ring bytes immediately after port opens (before QZ).
            time.sleep(0.05)
            os.write(master, b"ERR FORMAT\r\n")
            stale_injected = True
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    chunk = os.read(master, 4096)
                    captured.extend(chunk)
                    rx_buf += chunk.decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame + "Z"
                        os.write(master, self._format_fb_block(angles))
                if process.poll() is not None:
                    while select.select([master], [], [], 0.02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertTrue(stale_injected)
            self.assertEqual(process.returncode, 0, stderr.decode() + stdout.decode())
            self.assertTrue(captured.startswith(b"QZ"))
            self.assertTrue(captured.endswith(b"SZ"))
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def test_pty_refuses_motor1_calibration_firmware(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        process = subprocess.Popen(
            [sys.executable, "-B", str(ROOT / "tools/usb_leg_gait.py"), "--device", port, "--cycles", "1"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        captured = bytearray()
        deadline = time.monotonic() + 5.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    data = os.read(master, 4096)
                    captured.extend(data)
                    if b"QZ" in captured:
                        os.write(master, b"MODE MOTOR1_CALIBRATION\r\n")
                if process.poll() is not None:
                    break
            _, stderr = process.communicate(timeout=2)
            self.assertNotEqual(process.returncode, 0)
            self.assertIn("Motor1Calibration", stderr.decode())
            self.assertEqual(bytes(captured), b"QZ")
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def test_pty_aborts_and_sends_sz_on_fault(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        process = subprocess.Popen(
            [
                sys.executable, "-B", str(ROOT / "tools/usb_leg_gait.py"),
                "--device", port, "--stand-only", "--stand-hold-s", "2.0", "--init-speed", "0.5",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        captured = bytearray()
        rx_buf = ""
        angles = [45.0, 40.0, 0.0, 0.0, 0.0, 0.0]
        deadline = time.monotonic() + 5.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    chunk = os.read(master, 4096)
                    captured.extend(chunk)
                    rx_buf += chunk.decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame + "Z"
                        if full == "QZ":
                            os.write(master, self._format_fb_block(angles))
                        elif full != "SZ":
                            os.write(
                                master,
                                self._format_fb_block(
                                    angles, faults=("STALL", "NONE", "NONE", "NONE", "NONE", "NONE")
                                ),
                            )
                if process.poll() is not None:
                    while select.select([master], [], [], 0.02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            _, stderr = process.communicate(timeout=2)
            self.assertNotEqual(process.returncode, 0)
            self.assertIn("STALL", stderr.decode())
            self.assertTrue(captured.endswith(b"SZ"))
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)


if __name__ == "__main__":
    unittest.main()
