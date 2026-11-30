"""Verify right-rear leg kinematics, gait safety limits, and USB CDC streaming on a Linux PTY."""
import csv
import math
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import sys
import tempfile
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
        cases = (
            (GaitParams(gait_mode="ellipse", period_s=2.0), 100),
            (GaitParams(gait_mode="cycloid", stance_profile="linear", period_s=3.0), 150),
            (GaitParams(gait_mode="cycloid", stance_profile="smooth", period_s=3.0), 150),
        )
        for params, expected_steps in cases:
            plan = build_gait_plan(params)
            self.assertEqual(len(plan.waypoints), expected_steps)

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
                for val, (low, high) in zip(
                    (w.cmd_knee_deg, w.cmd_hip_pitch_deg, w.cmd_hip_roll_deg), MOTOR_POSITION_LIMITS_DEG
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
                    (w.cmd_knee_deg, w.cmd_hip_pitch_deg, w.cmd_hip_roll_deg, 10.0, 20.0, -5.0),
                    (w.knee_vel_rad_s, w.hip_pitch_vel_rad_s, w.hip_roll_vel_rad_s, 0.25, 0.25, 0.25),
                )
                self.assertEqual(validate(cmd), cmd)

    def test_ellipse_gait_never_pauses_and_zero_mcu_drops(self):
        plan = build_gait_plan(GaitParams(gait_mode="ellipse", period_s=2.0))
        wps = plan.waypoints
        n = len(wps)
        # Foot speed stays strictly positive everywhere around the ellipse (no pauses).
        for i in range(n):
            nxt = wps[(i + 1) % n]
            v_foot = math.hypot(nxt.x_m - wps[i].x_m, nxt.z_m - wps[i].z_m) / plan.dt_s
            self.assertGreater(v_foot, 0.05)

        dt_mcu = 0.005
        ticks_per_cmd = int(round(plan.dt_s / dt_mcu))
        total_ticks = int(round(plan.params.period_s * 3.0 / dt_mcu))
        for field_cur, field_tgt, field_vel in (
            ("knee_deg", "cmd_knee_deg", "knee_vel_rad_s"),
            ("hip_pitch_deg", "cmd_hip_pitch_deg", "hip_pitch_vel_rad_s"),
        ):
            q_ref = math.radians(getattr(wps[0], field_cur))
            tgt = math.radians(getattr(wps[0], field_tgt))
            spd = getattr(wps[0], field_vel)
            zero_drops = 0
            for tick in range(total_ticks):
                if tick % ticks_per_cmd == 0:
                    w = wps[(tick // ticks_per_cmd) % n]
                    tgt = math.radians(getattr(w, field_tgt))
                    spd = getattr(w, field_vel)
                err = tgt - q_ref
                max_step = spd * dt_mcu
                if err > max_step:
                    q_ref += max_step
                elif err < -max_step:
                    q_ref -= max_step
                else:
                    q_ref = tgt
                    if spd > 0.06:
                        zero_drops += 1
            self.assertEqual(zero_drops, 0)

    def test_rejects_overspeed_and_unreachable_gait(self):
        with self.assertRaises(ValueError):
            build_gait_plan(GaitParams(stride_x_m=0.10, step_height_m=0.05, period_s=0.8))
        with self.assertRaises(ValueError):
            build_gait_plan(GaitParams(stand_z_m=-0.38))
        with self.assertRaises(ValueError):
            build_gait_plan(GaitParams(stand_x_m=0.18, stand_z_m=-0.22))

    def test_cycloid_continuity_and_swing_peak(self):
        params = GaitParams(gait_mode="cycloid", stride_x_m=0.08, step_height_m=0.04, stand_z_m=-0.25, swing_ratio=0.5)
        x_apex, _, z_apex = sample_cycloid_foot(0.50, params)
        self.assertAlmostEqual(x_apex, 0.0, places=6)
        self.assertAlmostEqual(z_apex, -0.21, places=6)
        x_lo, _, z_lo = sample_cycloid_foot(0.25, params)
        self.assertAlmostEqual(x_lo, -0.04, places=6)
        self.assertAlmostEqual(z_lo, -0.25, places=6)

        # Ellipse mode starts at neutral mid-stance (0, z0), sweeps rear at 0.25, apex at 0.50, front at 0.75.
        e_params = GaitParams(gait_mode="ellipse", stride_x_m=0.08, step_height_m=0.04, stand_z_m=-0.25)
        self.assertAlmostEqual(sample_cycloid_foot(0.0, e_params)[0], 0.0, places=6)
        self.assertAlmostEqual(sample_cycloid_foot(0.0, e_params)[2], -0.25, places=6)
        self.assertAlmostEqual(sample_cycloid_foot(0.25, e_params)[0], -0.04, places=6)
        self.assertAlmostEqual(sample_cycloid_foot(0.25, e_params)[2], -0.23, places=6)
        self.assertAlmostEqual(sample_cycloid_foot(0.50, e_params)[0], 0.0, places=6)
        self.assertAlmostEqual(sample_cycloid_foot(0.50, e_params)[2], -0.21, places=6)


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

    def _run_pty_cycle(self, motor_group, extra_args=()):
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
            *extra_args,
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
                        full = frame.lstrip("\r\n") + "Z"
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

    def test_pty_log_csv_records_cmd_and_fb_rows(self):
        with tempfile.TemporaryDirectory(prefix="dogh7_csv_test_") as tmpdir:
            csv_path = os.path.join(tmpdir, "gait_diag.csv")
            self._run_pty_cycle("abc", extra_args=("--log-csv", csv_path))
            self.assertTrue(os.path.isfile(csv_path))
            with open(csv_path, encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            cmds = [r for r in rows if r["event"] == "CMD" and r["stage"] == "gait"]
            fbs = [r for r in rows if r["event"] == "FB" and r["stage"] == "gait"]
            self.assertGreaterEqual(len(cmds), 20)
            self.assertGreaterEqual(len(fbs), 15)
            self.assertTrue(any(r["tx_dt_ms"] != "" for r in cmds))
            self.assertTrue(all(r["act_k_deg"] != "" and r["tq_k_nm"] != "" for r in fbs))

    def test_pty_continuous_stops_cleanly_on_sigint(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        process = subprocess.Popen(
            [
                sys.executable, "-B", str(ROOT / "tools/usb_leg_gait.py"),
                "--device", port,
                "--stride-mm", "30",
                "--height-mm", "15",
                "--period", "1.0",
                "--rate", "20",
                "--init-speed", "0.5",
                "--telemetry-interval", "0.5",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        captured = bytearray()
        rx_buf = ""
        current_angles = [49.74, 42.75, 0.0, 0.0, 0.0, 0.0]
        pos_cmd_count = 0
        sigint_sent = False
        deadline = time.monotonic() + 8.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    chunk = os.read(master, 4096)
                    captured.extend(chunk)
                    rx_buf += chunk.decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame.lstrip("\r\n") + "Z"
                        if full in ("QZ", "SZ"):
                            os.write(master, self._format_fb_block(current_angles))
                        else:
                            m = POS_CMD_RE.fullmatch(full)
                            self.assertIsNotNone(m, f"Unexpected frame: {full}")
                            current_angles = [float(m.group(k)) for k in range(1, 13, 2)]
                            pos_cmd_count += 1
                            os.write(master, self._format_fb_block(current_angles))
                            if pos_cmd_count >= 10 and not sigint_sent:
                                process.send_signal(signal.SIGINT)
                                sigint_sent = True
                if process.poll() is not None:
                    while select.select([master], [], [], 0.02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertTrue(sigint_sent)
            self.assertEqual(process.returncode, 130, stderr.decode() + stdout.decode())
            self.assertTrue(captured.endswith(b"\nSZ"))
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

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
