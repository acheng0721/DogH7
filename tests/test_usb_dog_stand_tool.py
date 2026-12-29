"""Verify 12-motor four-leg MIT PD standing controller on unit tests and Linux PTY."""
import csv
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

from leg_kinematics import format_twelve_axis_position_command
from usb_dog_stand import (
    build_arg_parser,
    compute_four_leg_angles,
    cosine_smoothstep,
    parse_direct_leg_triplet,
)
from usb_motor import AXES, validate


POS_CMD_RE = re.compile(
    "".join(rf"{ax}L([+-]?\d+(?:\.\d+)?)" for ax in AXES) + "Z"
)


class DogStandKinematicsTest(unittest.TestCase):
    def test_boot_feedback_must_recover_before_first_motion(self):
        from unittest.mock import Mock, patch
        import usb_dog_stand as stand

        link, reader = Mock(), Mock()
        reader.latest = {}
        def sample(knee):
            for i, ax in enumerate(AXES):
                reader.latest[ax] = stand.AxisFeedback(ax, i + 1, 5000, True,
                                                       (knee, -34.0, 1.0)[i % 3])

        with patch.object(stand, "drain_stale_usb_input"), patch.object(stand, "write_all") as send:
            reader.poll.side_effect = lambda timeout: sample(121.17)
            with self.assertRaisesRegex(RuntimeError, "上电反馈越界.*A=.*d="):
                stand.query_initial_state(link, reader, timeout_s=0.02)
            send.assert_called_once_with(link.fd, b"QZ")
            readings = iter([121.17, -15.50])
            reader.poll.side_effect = lambda timeout: sample(next(readings))
            state = stand.query_initial_state(link, reader)
            self.assertEqual(state["A"].angle_deg, -15.5)

    def test_default_four_leg_stand_angles_and_command_format(self):
        args = build_arg_parser().parse_args([])
        self.assertEqual(args.stand_z_mm, -285.0)
        angles = compute_four_leg_angles(stand_z_m=args.stand_z_mm / 1000)
        self.assertEqual(len(angles), 12)
        for leg_offset in (0, 3, 6, 9):
            self.assertAlmostEqual(angles[leg_offset], -7.65, places=2)
            self.assertAlmostEqual(angles[leg_offset + 1], -34.24, places=2)
            self.assertAlmostEqual(angles[leg_offset + 2], 0.0, places=4)
        cmd = format_twelve_axis_position_command(angles)
        self.assertEqual(validate(cmd, single_axis=False), cmd)
        self.assertNotIn("V", cmd)
        self.assertIsNotNone(POS_CMD_RE.fullmatch(cmd))

    def test_front_rear_x_offset_and_roll(self):
        angles = compute_four_leg_angles(
            stand_z_m=-0.240,
            front_x_m=0.020,
            rear_x_m=-0.020,
            roll_deg=5.0,
        )
        # FL == FR, RL == RR, front != rear
        self.assertEqual(angles[0:3], angles[3:6])
        self.assertEqual(angles[6:9], angles[9:12])
        self.assertNotAlmostEqual(angles[1], angles[7], places=2)
        for roll_idx in (2, 5, 8, 11):
            self.assertAlmostEqual(angles[roll_idx], 5.0, places=4)

    def test_parse_direct_leg_triplet_and_rejects_invalid(self):
        angles = parse_direct_leg_triplet("15.0, -40.5, -3.0")
        self.assertEqual(angles, (15.0, -40.5, -3.0) * 4)

        for bad in ("15,-40", "15,-40,0,1", "65,-40,0", "-24,-40,0", "15,5,0", "15,-40,89", "nan,-40,0"):
            with self.assertRaises(ValueError):
                parse_direct_leg_triplet(bad)

        with self.assertRaises(ValueError):
            compute_four_leg_angles(stand_z_m=-0.380)

    def test_cosine_smoothstep_boundaries(self):
        self.assertAlmostEqual(cosine_smoothstep(-0.5), 0.0, places=9)
        self.assertAlmostEqual(cosine_smoothstep(0.0), 0.0, places=9)
        self.assertAlmostEqual(cosine_smoothstep(0.5), 0.5, places=9)
        self.assertAlmostEqual(cosine_smoothstep(1.0), 1.0, places=9)
        self.assertAlmostEqual(cosine_smoothstep(1.5), 1.0, places=9)


class UsbDogStandToolTest(unittest.TestCase):
    def _format_fb_block(
        self,
        angles,
        faults=("NONE",) * 12,
        torques=(0.25,) * 12,
        mcu_ms=1000,
    ):
        lines = []
        for idx, (axis, angle, fault, torque) in enumerate(
            zip(AXES, angles, faults, torques), start=1
        ):
            lines.append(
                f"[{mcu_ms} ms] {axis}(id={idx}) angle={angle:+0.2f} deg | speed=+0.000 rad/s | "
                f"torque_motor={torque:+0.3f} Nm | temp=27 C | enabled=ON | status=0x0001 | "
                f"faults={fault} | age=1 ms\r\n"
            )
        return "".join(lines).encode("ascii")

    def test_dry_run_cli(self):
        for extra in (
            [],
            ["--angles", "15,-40,0"],
            ["--squat-cycles", "2", "--crouch-z-mm", "-200"],
        ):
            result = subprocess.run(
                [sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"), "--dry-run", *extra],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("DogH7 四条腿（12 电机）MIT 纯 PD 站立控制", result.stdout)
            self.assertIn("12 轴 MIT PD 指令预览", result.stdout)

    def test_pty_stand_up_hold_and_sigint_with_csv(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        with tempfile.TemporaryDirectory(prefix="dog-stand-csv-") as tmpdir:
            csv_path = Path(tmpdir) / "stand.csv"
            cmd = [
                sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"),
                "--device", port,
                "--stand-time", "0.3",
                "--max-speed", "1.0",
                "--rate", "50",
                "--hold-s", "0",
                "--telemetry-interval", "0.1",
                "--log-csv", str(csv_path),
            ]
            process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            captured = bytearray()
            rx_buf = ""
            current_angles = [45.0, -60.0, 2.0, 42.0, -58.0, -1.5, 48.0, -62.0, 1.0, 44.0, -59.0, -2.0]
            parsed_cmds = []
            frames_seen = []
            mcu_ms = 1000
            sent_sigint = False
            reached_time = None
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
                            frames_seen.append(full)
                            mcu_ms += 20
                            if full in ("QZ", "SZ"):
                                os.write(master, self._format_fb_block(current_angles, mcu_ms=mcu_ms))
                            else:
                                match = POS_CMD_RE.fullmatch(full)
                                self.assertIsNotNone(match, f"Unexpected frame: {full}")
                                vals = [float(match.group(k)) for k in range(1, 13)]
                                parsed_cmds.append(vals)
                                current_angles = vals
                                os.write(master, self._format_fb_block(current_angles, mcu_ms=mcu_ms))
                                if reached_time is None and abs(vals[0] + 7.65) < 0.05:
                                    reached_time = time.monotonic()
                    if reached_time is not None and not sent_sigint and (time.monotonic() - reached_time) > 0.12:
                        process.send_signal(signal.SIGINT)
                        sent_sigint = True
                    if process.poll() is not None:
                        while select.select([master], [], [], 0.02)[0]:
                            captured.extend(os.read(master, 4096))
                        break
                stdout, stderr = process.communicate(timeout=2)
                self.assertTrue(sent_sigint, "Did not reach standing pose in time to send SIGINT")
                self.assertEqual(process.returncode, 130, stderr.decode() + stdout.decode())
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()
                os.close(slave)
                os.close(master)

            self.assertEqual(frames_seen[0], "QZ")
            self.assertTrue(captured.endswith(b"\nSZ"), f"Expected trailing \\nSZ, got: {captured[-32:]!r}")
            self.assertGreaterEqual(len(parsed_cmds), 15)

            # Verify smooth S-curve increments (no sudden jump on step 1 or any step)
            prev = [45.0, -60.0, 2.0, 42.0, -58.0, -1.5, 48.0, -62.0, 1.0, 44.0, -59.0, -2.0]
            for vals in parsed_cmds:
                max_step_deg = max(abs(a - b) for a, b in zip(vals, prev))
                self.assertLess(max_step_deg, 2.5, f"Step jump too large: {max_step_deg:.2f} deg")
                prev = vals

            # Final command reaches target standing angles across all 4 legs
            for leg_offset in (0, 3, 6, 9):
                self.assertAlmostEqual(parsed_cmds[-1][leg_offset], -7.65, places=1)
                self.assertAlmostEqual(parsed_cmds[-1][leg_offset + 1], -34.24, places=1)
                self.assertAlmostEqual(parsed_cmds[-1][leg_offset + 2], 0.0, places=1)

            # Verify CSV log contains both CMD and FB rows for 12 axes
            self.assertTrue(csv_path.exists())
            with csv_path.open("r", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            cmd_rows = [r for r in rows if r["event"] == "CMD"]
            fb_rows = [r for r in rows if r["event"] == "FB"]
            self.assertGreaterEqual(len(cmd_rows), 15)
            self.assertGreaterEqual(len(fb_rows), 10)
            self.assertEqual(cmd_rows[0]["stage"], "stand_up")
            for ax in AXES:
                self.assertNotEqual(fb_rows[-1][f"act_{ax}_deg"], "")
                self.assertNotEqual(fb_rows[-1][f"tq_{ax}_nm"], "")

    def test_pty_squat_cycles_and_finite_hold(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        cmd = [
            sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"),
            "--device", port,
            "--stand-time", "0.2",
            "--max-speed", "1.0",
            "--rate", "50",
            "--squat-cycles", "1",
            "--crouch-z-mm", "-200",
            "--squat-period", "1.0",
            "--hold-s", "0.1",
            "--telemetry-interval", "0.2",
        ]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        captured = bytearray()
        rx_buf = ""
        current_angles = [10.26, -42.75, 0.0] * 4
        parsed_cmds = []
        mcu_ms = 2000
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
                        mcu_ms += 20
                        if full in ("QZ", "SZ"):
                            os.write(master, self._format_fb_block(current_angles, mcu_ms=mcu_ms))
                        else:
                            match = POS_CMD_RE.fullmatch(full)
                            self.assertIsNotNone(match, f"Unexpected frame: {full}")
                            vals = [float(match.group(k)) for k in range(1, 13)]
                            parsed_cmds.append(vals)
                            current_angles = vals
                            os.write(master, self._format_fb_block(current_angles, mcu_ms=mcu_ms))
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

        max_knee = max(vals[0] for vals in parsed_cmds)
        self.assertGreater(max_knee, 28.0)
        self.assertAlmostEqual(parsed_cmds[-1][0], -7.65, places=1)
        self.assertTrue(captured.endswith(b"\nSZ"))

    def test_pty_drains_stale_err_format_before_qz(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        os.write(master, b"ERR FORMAT\r\n")
        cmd = [
            sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"),
            "--device", port,
            "--stand-time", "0.15",
            "--max-speed", "1.0",
            "--rate", "40",
            "--hold-s", "0.05",
        ]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        rx_buf = ""
        current_angles = [10.26, -42.75, 0.0] * 4
        deadline = time.monotonic() + 6.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    rx_buf += os.read(master, 4096).decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame.lstrip("\r\n") + "Z"
                        if full not in ("QZ", "SZ"):
                            match = POS_CMD_RE.fullmatch(full)
                            self.assertIsNotNone(match)
                            current_angles = [float(match.group(k)) for k in range(1, 13)]
                        os.write(master, self._format_fb_block(current_angles))
                if process.poll() is not None:
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertEqual(process.returncode, 0, stderr.decode() + stdout.decode())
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
        cmd = [
            sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"),
            "--device", port,
            "--stand-time", "0.2",
            "--hold-s", "0.1",
        ]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        deadline = time.monotonic() + 5.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    data = os.read(master, 4096)
                    if b"QZ" in data:
                        os.write(master, b"MODE MOTOR1_CALIBRATION\r\n")
                if process.poll() is not None:
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertNotEqual(process.returncode, 0)
            self.assertIn("Motor1Calibration", stderr.decode())
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def _run_pty_safety_abort(self, faults, torques, expected_msg, extra_args=()):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        cmd = [
            sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"),
            "--device", port,
            "--stand-time", "0.5",
            "--max-speed", "1.0",
            "--rate", "50",
            "--hold-s", "0.2",
            *extra_args,
        ]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        captured = bytearray()
        rx_buf = ""
        current_angles = [30.0, -50.0, 0.0] * 4
        pos_count = 0
        deadline = time.monotonic() + 6.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    chunk = os.read(master, 4096)
                    captured.extend(chunk)
                    rx_buf += chunk.decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame.lstrip("\r\n") + "Z"
                        if full == "QZ":
                            os.write(master, self._format_fb_block(current_angles))
                        elif full == "SZ":
                            os.write(master, self._format_fb_block(current_angles))
                        else:
                            pos_count += 1
                            if pos_count >= 3:
                                os.write(
                                    master,
                                    self._format_fb_block(current_angles, faults=faults, torques=torques),
                                )
                            else:
                                os.write(master, self._format_fb_block(current_angles))
                if process.poll() is not None:
                    while select.select([master], [], [], 0.02)[0]:
                        captured.extend(os.read(master, 4096))
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertNotEqual(process.returncode, 0)
            self.assertIn(expected_msg, stderr.decode())
            self.assertIn(b"\nSZ", captured)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

    def test_pty_aborts_and_sends_sz_on_fault(self):
        faults = ["NONE"] * 12
        faults[9] = "STALL"  # d (RR knee, id=10)
        self._run_pty_safety_abort(faults=tuple(faults), torques=(0.2,) * 12, expected_msg="STALL")

    def test_pty_aborts_on_front_left_knee_over_torque(self):
        torques = [0.2] * 12
        torques[0] = 11.6
        self._run_pty_safety_abort(faults=("NONE",) * 12, torques=tuple(torques), expected_msg="±11.5 Nm")

    def test_pty_aborts_on_default_knee_over_torque_11_5nm(self):
        torques = [0.2] * 12
        torques[9] = 11.6  # d (RR knee, limit 11.5 Nm)
        self._run_pty_safety_abort(faults=("NONE",) * 12, torques=tuple(torques), expected_msg="±11.5 Nm")

    def test_pty_aborts_on_default_thigh_over_torque_28nm(self):
        torques = [0.2] * 12
        torques[7] = -28.1  # b (RL hip_pitch thigh, limit 28.0 Nm)
        self._run_pty_safety_abort(faults=("NONE",) * 12, torques=tuple(torques), expected_msg="±28.0 Nm")

    def test_pty_aborts_on_default_hip_over_torque_18nm(self):
        torques = [0.2] * 12
        torques[8] = -18.1  # c (RL hip_roll, limit 18.0 Nm)
        self._run_pty_safety_abort(faults=("NONE",) * 12, torques=tuple(torques), expected_msg="±18.0 Nm")

    def test_pty_legs_right_holds_left_legs_stationary(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)
        cmd = [
            sys.executable, "-B", str(ROOT / "tools/usb_dog_stand.py"),
            "--device", port,
            "--legs", "right",
            "--stand-time", "0.2",
            "--max-speed", "1.0",
            "--rate", "50",
            "--hold-s", "0.05",
        ]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        rx_buf = ""
        init_angles = [59.5, -0.2, -0.1, 45.0, -20.0, 1.0, 59.3, -0.4, 0.2, 42.0, -22.0, -0.5]
        current_angles = list(init_angles)
        parsed_cmds = []
        deadline = time.monotonic() + 6.0
        try:
            while time.monotonic() < deadline:
                if select.select([master], [], [], 0.02)[0]:
                    rx_buf += os.read(master, 4096).decode("ascii", errors="replace")
                    while "Z" in rx_buf:
                        frame, _, rx_buf = rx_buf.partition("Z")
                        full = frame.lstrip("\r\n") + "Z"
                        if full not in ("QZ", "SZ"):
                            match = POS_CMD_RE.fullmatch(full)
                            self.assertIsNotNone(match, f"Unexpected frame: {full}")
                            vals = [float(match.group(k)) for k in range(1, 13)]
                            parsed_cmds.append(vals)
                            current_angles = vals
                        os.write(master, self._format_fb_block(current_angles))
                if process.poll() is not None:
                    break
            stdout, stderr = process.communicate(timeout=2)
            self.assertEqual(process.returncode, 0, stderr.decode() + stdout.decode())
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(slave)
            os.close(master)

        self.assertGreaterEqual(len(parsed_cmds), 5)
        for vals in parsed_cmds:
            # Left legs FL(0..2) and RL(6..8) must stay fixed at their initial angles
            for idx in (0, 1, 2, 6, 7, 8):
                self.assertAlmostEqual(vals[idx], init_angles[idx], places=1)
        # Right legs FR(3..5) and RR(9..11) must reach standing angles
        for leg_offset in (3, 9):
            self.assertAlmostEqual(parsed_cmds[-1][leg_offset], -7.65, places=1)
            self.assertAlmostEqual(parsed_cmds[-1][leg_offset + 1], -34.24, places=1)
            self.assertAlmostEqual(parsed_cmds[-1][leg_offset + 2], 0.0, places=1)


if __name__ == "__main__":
    unittest.main()
