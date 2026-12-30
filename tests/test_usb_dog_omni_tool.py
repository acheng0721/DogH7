#!/usr/bin/env python3
"""Tests for the host omnidirectional gait tool with real-time IMU fusion (tools/usb_dog_omni.py)."""
import csv
import math
import os
from pathlib import Path
import pty
import re
import select
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import usb_dog_omni
from omni_gait_controller import FlatLevelingController, TileController
from usb_motor import AXES


MIT_ANGLE_RE = re.compile(r"([A-Fa-f])L([+-]?\d+(?:\.\d+)?)")


def _parse_mit_frame(frame: str) -> dict:
    return {m.group(1): float(m.group(2)) for m in MIT_ANGLE_RE.finditer(frame)}


class UsbDogOmniToolTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log = Path(tmp.name) / "session.csv"

    def read_log(self):
        with self.log.open(encoding="utf-8", newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertTrue(all(None not in row and None not in row.values() for row in rows))
        self.assertEqual(rows[0]["event"], "CONFIG")
        self.assertEqual(rows[-1]["event"], "END")
        self.assertIn("dropped=0", rows[-1]["detail"])
        return rows

    def test_rear_height_during_stand_and_trot(self) -> None:
        for options, front_height, rear_height in [
            ([], 0.245, 0.245),
            (["--slick-floor"], 0.245, 0.245),
            (["--stand-height", "0.285", "--rear-height-offset-mm", "8", "--walk-height", "0.293"], 0.285, 0.293),
            (["--stand-height", "0.240", "--rear-height-offset-mm", "15"], 0.240, 0.255),
        ]:
            args = usb_dog_omni.build_arg_parser().parse_args(options)
            ctrl = usb_dog_omni.OmniGaitController(usb_dog_omni.build_omni_config(args))
            for leg, height in [("FL", front_height), ("FR", front_height), ("RL", rear_height), ("RR", rear_height)]:
                self.assertAlmostEqual(ctrl.nominal_foot[leg][2], -height)
            for _ in range(200):
                out = ctrl.step(0.01, usb_dog_omni.OmniVelocityCmd(usb_dog_omni.WALK_X_M_S),
                                usb_dog_omni.ImuState())
                # Diagonal legs share the same swing phase and lift.
                for front, rear in [("FL", "RR"), ("FR", "RL")]:
                    self.assertAlmostEqual(out.foot_pos_base[front][2] - out.foot_pos_base[rear][2],
                                           rear_height - front_height)

    def test_flat_leveling_direction_and_transition(self):
        args = usb_dog_omni.build_arg_parser().parse_args(["--slick-floor"])
        cfg = usb_dog_omni.build_omni_config(args)
        imu = usb_dog_omni.ImuState()
        for vx, vy, adjusted in [(0.145, 0, False), (0, -0.12, False),
                                 (-0.16, 0, True), (0, 0.12, True)]:
            cmd = usb_dog_omni.OmniVelocityCmd(vx, vy)
            base = usb_dog_omni.OmniGaitController(cfg)
            ctrl = usb_dog_omni.build_controller(cfg)
            self.assertIsInstance(ctrl, TileController)
            for _ in range(160):
                normal = base.step(0.01, cmd, imu)
                trial = ctrl.step(0.01, cmd, imu)
                if not adjusted:
                    self.assertEqual(trial, normal)
            if adjusted:
                self.assertNotEqual(trial.foot_pos_base, normal.foot_pos_base)

        # A direct left-to-forward switch must not discard the full swing
        # correction in a single 10 ms tick, regardless of the swing phase.
        from copy import deepcopy
        for _ in range(80):
            ctrl.step(0.01, cmd, imu)
            switched = deepcopy(ctrl).step(0.01, usb_dog_omni.OmniVelocityCmd(0.145), imu)
            for velocity in switched.joint_vel_rad_s.values():
                self.assertLess(abs(velocity[0]) * 3, 10.0)

    def test_tile_host_matches_previous_forward_and_right(self):
        parser = usb_dog_omni.build_arg_parser()
        cfg = usb_dog_omni.build_omni_config(parser.parse_args(["--slick-floor"]))
        ctrl = usb_dog_omni.build_controller(cfg)
        previous = FlatLevelingController(cfg)
        for vx, vy in [(0.145, 0), (0, -0.12)]:
            for i in range(400):
                cmd = usb_dog_omni.OmniVelocityCmd(vx, vy) if i < 300 else usb_dog_omni.OmniVelocityCmd()
                imu = usb_dog_omni.ImuState(.02 * math.sin(i * .08), -.01, .02, .1, -.06, .03)
                self.assertEqual(ctrl.step(.01, cmd, imu), previous.step(.01, cmd, imu))
        for options in ([], ["--low-friction"]):
            cfg = usb_dog_omni.build_omni_config(parser.parse_args(options))
            self.assertIs(type(usb_dog_omni.build_controller(cfg)), usb_dog_omni.OmniGaitController)

    def test_tile_host_blends_direct_key_changes_and_holds_last_swing(self):
        args = usb_dog_omni.build_arg_parser().parse_args(["--interactive", "--slick-floor"])
        cfg = usb_dog_omni.build_omni_config(args)
        ctrl = usb_dog_omni.build_controller(cfg)
        imu = usb_dog_omni.ImuState(.01, -.008)
        for vx, vy, duty in [(-.16, 0, .575), (0, .12, .49), (.145, 0, .52),
                             (0, .12, .49), (-.16, 0, .575), (.145, 0, .52)]:
            for _ in range(160):
                out = ctrl.step(.01, usb_dog_omni.OmniVelocityCmd(vx, vy), imu)
                for vel in out.joint_vel_rad_s.values():
                    self.assertLess(abs(vel[0]) * 3, 9.)
            self.assertAlmostEqual(ctrl.cfg.duty_factor, duty)
            self.assertEqual(cfg.duty_factor, .52)
            if vx > 0:
                self.assertEqual((ctrl.back_weight, ctrl.left_weight), (0., 0.))
        for _ in range(160):
            ctrl.step(.01, usb_dog_omni.OmniVelocityCmd(-.16), imu)
        for _ in range(100):
            ctrl.step(.01, usb_dog_omni.OmniVelocityCmd(), imu)
            if ctrl.trotting:
                self.assertEqual(ctrl.cfg.duty_factor, .575)
        self.assertFalse(ctrl.trotting)
        self.assertEqual(ctrl.cfg.duty_factor, .52)

    def test_tile_turn_exit_only_eases_backward_and_left(self):
        args = usb_dog_omni.build_arg_parser().parse_args(["--slick-floor"])
        cfg = usb_dog_omni.build_omni_config(args)
        imu = usb_dog_omni.ImuState()
        turn = usb_dog_omni.OmniVelocityCmd(0, 0, .45)
        for vx, vy in ((-.16, 0), (0, .12), (.145, 0)):
            ctrl = usb_dog_omni.build_controller(cfg)
            previous = FlatLevelingController(cfg)
            for _ in range(100):
                self.assertEqual(ctrl.step(.01, turn, imu), previous.step(.01, turn, imu))
            cmd = usb_dog_omni.OmniVelocityCmd(vx, vy)
            for i in range(100):
                out = ctrl.step(.01, cmd, imu)
                if vx > 0:
                    self.assertEqual(out, previous.step(.01, cmd, imu))
                elif i == 0:
                    self.assertEqual((out.cmd_smoothed.vx_m_s, out.cmd_smoothed.vy_m_s), (0., 0.))
            self.assertEqual(out.cmd_smoothed, cmd)

    def test_straight_trot_left_right_symmetry(self):
        args = usb_dog_omni.build_arg_parser().parse_args([])
        cfg = usb_dog_omni.build_omni_config(args)
        half = round(args.rate * cfg.trot_period_s / 2)
        for vx in (usb_dog_omni.WALK_X_M_S, usb_dog_omni.BACKWARD_M_S):
            ctrl = usb_dog_omni.OmniGaitController(cfg)
            cmd = usb_dog_omni.OmniVelocityCmd(vx)
            frames = [ctrl.step(1 / args.rate, cmd, usb_dog_omni.ImuState()) for _ in range(8 * half)]
            for i in range(4 * half, 7 * half):  # Compare after deadband and lift ramp.
                for left, right, offset in [("FL", "RR", 0), ("RL", "FR", 0),
                                            ("FL", "FR", half), ("RL", "RR", half)]:
                    a, b = frames[i], frames[i + offset]
                    self.assertEqual(a.in_stance[left], b.in_stance[right])
                    if offset == 0:
                        # Diagonal partners share phase and lift, with different nominal heights.
                        for leg in (left, right):
                            self.assertAlmostEqual(a.foot_pos_base[leg][2] - ctrl.nominal_foot[leg][2],
                                                   b.foot_pos_base[right][2] - ctrl.nominal_foot[right][2])
                        continue
                    for x, y in zip(a.joint_deg[left], b.joint_deg[right]):
                        self.assertAlmostEqual(x, y)

    def test_default_fore_aft_stance_travel(self) -> None:
        cfg = usb_dog_omni.build_omni_config(usb_dog_omni.build_arg_parser().parse_args([]))
        self.assertAlmostEqual(cfg.stand_x_offset_m, -0.020)
        self.assertAlmostEqual(cfg.trot_period_s, 0.80)
        self.assertAlmostEqual(cfg.duty_factor, 0.52)
        self.assertAlmostEqual(cfg.step_height_m, 0.028)
        self.assertAlmostEqual(usb_dog_omni.WALK_X_M_S, 0.145)
        self.assertAlmostEqual(usb_dog_omni.BACKWARD_M_S, -0.16)
        for speed, travel in [(usb_dog_omni.WALK_X_M_S, 0.06032),
                              (usb_dog_omni.BACKWARD_M_S, -0.06656)]:
            ctrl = usb_dog_omni.OmniGaitController(cfg)
            cmd = usb_dog_omni.OmniVelocityCmd(speed)
            imu = usb_dog_omni.ImuState()
            for _ in range(100):
                ctrl.step(0.01, cmd, imu)
            ctrl.phase = 0.0
            # Sample 0.40 s within the 0.416 s stance, then extrapolate the linear sweep.
            start = ctrl.step(0.01, cmd, imu).foot_pos_base["FL"][0]
            for _ in range(40):
                out = ctrl.step(0.01, cmd, imu)
            self.assertTrue(out.in_stance["FL"])
            sweep = (start - out.foot_pos_base["FL"][0]) * cfg.trot_period_s * cfg.duty_factor / 0.40
            self.assertAlmostEqual(sweep, travel)

    def test_gait_does_not_override_protection(self) -> None:
        args = usb_dog_omni.build_arg_parser().parse_args([])
        limits = usb_dog_omni.build_axis_torque_limits(
            args.knee_max_torque_nm, args.other_max_torque_nm, args.thigh_max_torque_nm)
        self.assertEqual([limits[axis] for axis in AXES], [11.5, 28.0, 18.0] * 4)
        self.assertEqual(args.torque_debounce_ms, 80.0)

    def test_stand_respects_knee_reserve_before_walking(self) -> None:
        for option, value, axis in [("--stand-height", "0.305", "A"),
                                    ("--rear-height-offset-mm", "60", "a")]:
            with self.subTest(option=option):
                proc = subprocess.run(
                    [sys.executable, "-B", str(ROOT / "tools/usb_dog_omni.py"),
                     "--dry-run", "--rear-height-offset-mm", "0", option, value], capture_output=True, text=True,
                )
                self.assertEqual(proc.returncode, 2, msg=proc.stderr)
                self.assertIn(f"静站膝关节 {axis} ", proc.stderr)
                self.assertIn("规划下限 -19°", proc.stderr)

    def test_dry_run_demo_passes_all_limits(self) -> None:
        proc = subprocess.run(
            [sys.executable, "-B", str(ROOT / "tools/usb_dog_omni.py"), "--demo", "--dry-run"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
        self.assertIn("前/后站高=245/245mm", proc.stdout)
        self.assertIn("行走标称高度 245 mm", proc.stdout)
        self.assertNotIn("全向日志", proc.stdout)
        self.assertIn("离线限位校验通过", proc.stdout)
        self.assertIn("膝(A/D/a/d) ≤ 11.5 Nm", proc.stdout)
        self.assertIn("大腿(B/E/b/e) ≤ 28.0 Nm", proc.stdout)
        self.assertIn("髋(C/F/c/f) ≤ 18.0 Nm", proc.stdout)
        self.assertIn("IMU 闭环: 开启", proc.stdout)

    def test_automatic_log_segments_and_flush(self):
        from unittest.mock import patch
        import omni_log
        from usb_dog_stand import AxisFeedback
        args = usb_dog_omni.build_arg_parser().parse_args([])
        ctrl = usb_dog_omni.OmniGaitController(usb_dog_omni.build_omni_config(args))
        imu = usb_dog_omni.ImuState()
        with patch.object(omni_log, "LOG_DIR", self.log.parent):
            logger = omni_log.OmniLogger(args)
        self.log = logger.path
        self.assertTrue(self.log.name.startswith("omni_"))
        try:
            for vx in (0.18, 0.0, -0.16, 0.0, 0.18):
                cmd = usb_dog_omni.OmniVelocityCmd(vx)
                out = ctrl.step(0.01, cmd, imu)
                logger.set_motion(cmd, False, out, imu, None, False)
                logger.log_cmd(time.monotonic(), usb_dog_omni.joint_dict_to_twelve_tuple(out.joint_deg))
                logger.log_fb_block(time.monotonic(), {
                    ax: AxisFeedback(ax, i, 10, True, torque_nm=-0.5) for i, ax in enumerate(AXES, 1)
                })
            deadline = time.monotonic() + 2
            while "backward" not in self.log.read_text() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertIn("backward", self.log.read_text())
        finally:
            logger.close("用户停止")
        rows = [r for r in self.read_log() if r["event"] == "FB"]
        self.assertEqual([r["stage"] for r in rows], ["forward", "stand", "backward", "stand", "forward"])
        self.assertNotEqual(rows[0]["segment"], rows[-1]["segment"])
        report = subprocess.check_output(
            [sys.executable, "-B", str(ROOT / "tools/omni_log.py"), str(self.log)], text=True)
        self.assertEqual(report.count("前进"), 2)
        self.assertEqual(report.count("后退"), 1)
        for leg in ("FL", "RR", "FR", "RL"):
            self.assertIn(f"{leg}  支撑", report)

    def test_motor_speed_warning_thresholds(self):
        from usb_dog_stand import AxisFeedback, TwelveAxisReader
        warnings = []
        reader = TwelveAxisReader(-1, on_speed_warning=lambda now, text: warnings.append(text))
        limit = 3.0  # All three joint-side thresholds coincide.
        for i, axis in enumerate(AXES):
            fb = AxisFeedback(axis, i + 1, 100, True, enabled=True, faults="NONE")
            warnings.clear()
            for speed in (limit, -limit, limit + 0.01, limit + 0.02, 0, -limit - 0.01):
                fb.speed_rad_s = speed
                reader._check_speed(fb)
            self.assertEqual(len(warnings), 2)
            self.assertIn(f"WARN SPEED {axis} ", warnings[0])
            if i % 3 == 0:
                self.assertIn("motor_abs=9.030 rad/s limit=9.000", warnings[1])
            else:
                self.assertIn("motor_abs=3.010 rad/s limit=3.000", warnings[1])

    def test_pty_open_loop_no_imu_streams_and_sends_sz(self) -> None:
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)

        received_frames = []
        stop_evt = threading.Event()
        current_angles = [19.0, -52.0, 1.0] * 4

        def fake_mcu() -> None:
            buf = bytearray()
            mcu_ms = 100
            while not stop_evt.is_set():
                if select.select([master], [], [], 0.01)[0]:
                    try:
                        chunk = os.read(master, 4096)
                    except OSError:
                        break
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while b"Z" in buf:
                        idx = buf.index(b"Z")
                        frame = bytes(buf[: idx + 1]).decode("ascii", errors="ignore").strip()
                        del buf[: idx + 1]
                        if frame:
                            received_frames.append(frame)
                        if frame == "QZ" or frame.startswith("AL"):
                            mcu_ms += 10
                            lines = [
                                f"[{mcu_ms} ms] {ax}(id={i+1}) angle={current_angles[i]:+.2f} deg | "
                                f"speed=+0.000 rad/s | torque_motor=+0.150 Nm | temp=28 C | "
                                f"enabled=ON | status=0x0001 | faults=NONE | age=2 ms\r\n"
                                for i, ax in enumerate(AXES)
                            ]
                            # One persistent event from the MCU, one from the host fallback.
                            lines[0] = lines[0].replace("speed=+0.000", "speed=-3.100")
                            lines[-1] = lines[-1].replace("speed=+0.000", "speed=+3.100")
                            if mcu_ms == 110:
                                lines.insert(0, "WARN SPEED A motor_abs=+9.300 rad/s limit=+9.000 rad/s tick=108\r\n")
                            os.write(master, "".join(lines).encode("ascii"))

        t = threading.Thread(target=fake_mcu, daemon=True)
        t.start()
        try:
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "tools/usb_dog_omni.py"),
                    "--device", port, "--log-csv", str(self.log),
                    "--no-imu",
                    "--vx", "0.18",
                    "--duration", "0.35",
                    "--stand-time", "0.15",
                    "--stand-hold", "0.15",
                    "--max-stand-speed", "2.0",
                    "--rate", "50",
                ],
                capture_output=True,
                text=True,
                timeout=10,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
            self.assertIn("[stand_hold]", proc.stdout)
            self.assertEqual(received_frames[-1], "SZ")
            rows = self.read_log()
            alerts = [r["detail"] for r in rows if r["event"] == "SPEED_WARN"]
            self.assertEqual(len(alerts), 2)
            self.assertIn("source=stm32", alerts[0])
            self.assertIn("WARN SPEED f", alerts[1])
            self.assertIn("source=host", alerts[1])
            self.assertEqual(proc.stderr.count("电机超速报警"), 2)
            fb = next(r for r in rows if r["stage"] == "forward" and r["event"] == "FB")
            self.assertEqual(fb["pitch_deg"], "")
            self.assertEqual(float(fb["vx_m_s"]), 0.18)
            self.assertEqual(float(fb["tq_f_nm"]), 0.15)
            self.assertEqual(float(fb["act_A_deg"]), 19)
            self.assertNotEqual(fb["cmd_A_deg"], "")
        finally:
            stop_evt.set()
            t.join(timeout=1.0)
            os.close(master)
            os.close(slave)

    def test_pty_imu_fusion_tares_bias_and_levels_pitch(self) -> None:
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)

        mit_frames = []
        stop_evt = threading.Event()
        current_angles = [19.0, -52.0, 1.0] * 4

        def fake_mcu() -> None:
            buf = bytearray()
            mcu_ms = 100
            pitch_deg = 1.72
            while not stop_evt.is_set():
                if select.select([master], [], [], 0.01)[0]:
                    try:
                        chunk = os.read(master, 4096)
                    except OSError:
                        break
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while b"Z" in buf:
                        idx = buf.index(b"Z")
                        frame = bytes(buf[: idx + 1]).decode("ascii", errors="ignore").strip()
                        del buf[: idx + 1]
                        if frame.startswith("AL"):
                            # Inject the tilt only when motion resumes after the stationary
                            # tare. Stand-up duration depends on the initial knee angles.
                            if (len(mit_frames) >= 5 and len(set(mit_frames[-5:])) == 1
                                    and frame != mit_frames[-1]):
                                pitch_deg = 11.72
                            mit_frames.append(frame)
                        if frame == "QZ" or frame.startswith("AL"):
                            mcu_ms += 10
                            lines = [
                                f"[{mcu_ms} ms] {ax}(id={i+1}) angle={current_angles[i]:+.2f} deg | "
                                f"speed=+0.000 rad/s | torque_motor=+0.150 Nm | temp=28 C | "
                                f"enabled=ON | status=0x0001 | faults=NONE | age=2 ms\r\n"
                                for i, ax in enumerate(AXES)
                            ]
                            lines.append(
                                f"[{mcu_ms} ms] IMU roll=-2.25 deg | pitch={pitch_deg:+.2f} deg | "
                                f"yaw=+0.60 deg | gyro_x=+0.000 rad/s | gyro_y=+0.000 rad/s | "
                                f"gyro_z=+0.000 rad/s | age=4 ms | accel_x=-0.048 g | accel_y=+0.020 g | accel_z=+1.019 g\r\n"
                            )
                            os.write(master, "".join(lines).encode("ascii"))

        t = threading.Thread(target=fake_mcu, daemon=True)
        t.start()
        try:
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "tools/usb_dog_omni.py"),
                    "--device", port, "--log-csv", str(self.log),
                    "--imu",
                    "--always-trot",
                    "--vx", "0.0",
                    "--duration", "0.45",
                    "--stand-time", "0.15",
                    "--stand-hold", "0.20",
                    "--max-stand-speed", "2.0",
                    "--rate", "50",
                    "--roll-kp", "0.5",
                    "--pitch-kp", "0.5",
                ],
                capture_output=True,
                text=True,
                timeout=10,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
            self.assertIn("IMU 零偏标定完成", proc.stdout)
            self.assertIn("roll=-2.25°", proc.stdout)
            fb = next(r for r in reversed(self.read_log()) if r["event"] == "FB" and r["stage"] == "trot")
            self.assertAlmostEqual(float(fb["pitch_deg"]), 10)
            self.assertAlmostEqual(float(fb["raw_pitch_deg"]), 11.72)
            self.assertAlmostEqual(float(fb["yaw_target_deg"]), 0.0)
            self.assertAlmostEqual(float(fb["yaw_correction_rad_s"]), 0.0)
            self.assertLess(float(fb["FL_z_mm"]), float(fb["RR_z_mm"]))
            # In final frames (nose tilted down +10 deg), front leg FL (A) should extend straighter (smaller knee deg)
            # than rear leg RR (d) which shares the exact same trot phase!
            last = _parse_mit_frame(mit_frames[-1])
            self.assertLess(last["A"], last["d"] - 2.0, msg=f"Expected FL knee to extend vs RR on nose-down pitch: {last}")
        finally:
            stop_evt.set()
            t.join(timeout=1.0)
            os.close(master)
            os.close(slave)

    def test_pty_board_err_torque_does_not_interrupt_soft_damp_with_sz(self) -> None:
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = os.ttyname(slave)

        received_frames = []
        stop_evt = threading.Event()

        def fake_mcu() -> None:
            buf = bytearray()
            mcu_ms = 100
            mit_count = 0
            while not stop_evt.is_set():
                if select.select([master], [], [], 0.01)[0]:
                    try:
                        chunk = os.read(master, 4096)
                    except OSError:
                        break
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while b"Z" in buf:
                        idx = buf.index(b"Z")
                        frame = bytes(buf[: idx + 1]).decode("ascii", errors="ignore").strip()
                        del buf[: idx + 1]
                        if frame:
                            received_frames.append(frame)
                        if frame == "QZ" or frame.startswith("AL"):
                            if frame.startswith("AL"):
                                mit_count += 1
                            mcu_ms += 10
                            if mit_count >= 5:
                                os.write(master, b"ERR TORQUE A\r\n")
                                continue
                            lines = [
                                f"[{mcu_ms} ms] {ax}(id={i+1}) angle={-20.0 if i%3==1 else 15.0:+.2f} deg | "
                                f"speed=+0.000 rad/s | torque_motor=+0.100 Nm | temp=28 C | "
                                f"enabled=ON | status=0x0001 | faults=NONE | age=2 ms\r\n"
                                for i, ax in enumerate(AXES)
                            ]
                            os.write(master, "".join(lines).encode("ascii"))

        t = threading.Thread(target=fake_mcu, daemon=True)
        t.start()
        try:
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(ROOT / "tools/usb_dog_omni.py"),
                    "--device", port, "--log-csv", str(self.log),
                    "--no-imu",
                    "--vx", "0.18",
                    "--duration", "1.0",
                    "--stand-time", "0.2",
                    "--stand-hold", "0.1",
                    "--max-stand-speed", "2.0",
                    "--rate", "50",
                ],
                capture_output=True,
                text=True,
                timeout=10,
                check=False,
            )
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("阻尼缓降", proc.stderr)
            self.assertNotIn("SZ", received_frames)
            self.assertIn("ERR TORQUE A", self.read_log()[-1]["detail"])
        finally:
            stop_evt.set()
            t.join(timeout=1.0)
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
