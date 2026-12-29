#!/usr/bin/env python3
"""Stream single-leg (right-rear, A/B/C or D/E/F) cycloid gait commands to DogH7 over USB CDC.

Python standard library only for all kinematics, planning, and USB control.
Optional --plot uses matplotlib if installed.

Safety design:
  1. Pre-computes and validates the entire gait cycle against DogH7 software angle limits,
     velocity limits, and URDF knee limits before sending any motor command.
  2. Queries QZ at startup, checks that 6-motor firmware is running and all six motors
     report fresh, enabled, fault-free feedback.
  3. Holds the non-stepping leg (D/E/F when --motor-group abc, or A/B/C when --motor-group def)
     at its initial measured angles (or --hold-other).
  4. Moves gently at --init-speed to the neutral standing pose (phase=0) and waits for
     arrival before beginning cyclic stepping.
  5. Continuously monitors USB feedback for ERR lines, faults, or stale data, and always
     sends SZ on exit, error, or Ctrl+C.
"""
import argparse
import csv
from dataclasses import dataclass
import glob
import math
import os
import re
import select
import signal
import sys
import time
from typing import Callable, Dict, List, Optional, Tuple

from leg_kinematics import (
    GaitParams,
    GaitPlan,
    RightRearLegGeometry,
    build_gait_plan,
    format_twelve_axis_position_command,
)
from usb_cdc import UsbCdcPort
from usb_motor import AXES, POSITION_LIMITS, startup_position_errors, validate, write_all


FEEDBACK_OK_RE = re.compile(
    r"^\[(?P<ms>\d+)\s+ms\]\s+(?P<axis>[A-Fa-f])\(id=(?P<id>1[0-2]|[1-9])\)\s+"
    r"angle=(?P<angle>[+-]?\d+(?:\.\d+)?)\s+deg\s+\|\s+"
    r"speed=(?P<speed>[+-]?\d+(?:\.\d+)?)\s+rad/s\s+\|\s+"
    r"torque_motor=(?P<torque>[+-]?\d+(?:\.\d+)?)\s+Nm\s+\|\s+"
    r"temp=(?P<temp>[+-]?\d+)\s+C\s+\|\s+"
    r"enabled=(?P<enabled>ON|OFF)\s+\|\s+"
    r"status=(?P<status>0x[0-9A-Fa-f]+)\s+\|\s+"
    r"faults=(?P<faults>\S+)\s+\|\s+"
    r"age=(?P<age>\d+)\s+ms$"
)
FEEDBACK_BAD_RE = re.compile(
    r"^\[(?P<ms>\d+)\s+ms\]\s+(?P<axis>[A-Fa-f])\(id=(?P<id>1[0-2]|[1-9])\)\s+(?P<state>NO_DATA|STALE.*)$"
)


@dataclass
class AxisFeedback:
    axis: str
    mcu_ms: int
    ok: bool
    angle_deg: float = 0.0
    speed_rad_s: float = 0.0
    torque_nm: float = 0.0
    temp_c: int = 0
    enabled: bool = False
    faults: str = "UNKNOWN"
    age_ms: int = 0
    raw_state: str = ""
    host_time: float = 0.0


def parse_feedback_line(line: str, now: float) -> Optional[AxisFeedback]:
    match = FEEDBACK_OK_RE.match(line)
    if match:
        return AxisFeedback(
            axis=match.group("axis"),
            mcu_ms=int(match.group("ms")),
            ok=True,
            angle_deg=float(match.group("angle")),
            speed_rad_s=float(match.group("speed")),
            torque_nm=float(match.group("torque")),
            temp_c=int(match.group("temp")),
            enabled=(match.group("enabled") == "ON"),
            faults=match.group("faults"),
            age_ms=int(match.group("age")),
            host_time=now,
        )
    bad = FEEDBACK_BAD_RE.match(line)
    if bad:
        return AxisFeedback(
            axis=bad.group("axis"),
            mcu_ms=int(bad.group("ms")),
            ok=False,
            raw_state=bad.group("state"),
            host_time=now,
        )
    return None


def parse_hold_triplet(text: str, other_axes: Tuple[str, str, str]) -> Tuple[float, float, float]:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 3:
        raise ValueError(f"保持角度需要三个逗号分隔的数值（对应 {''.join(other_axes)}），例如 0,0,0")
    values = tuple(float(p) for p in parts)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("保持角度必须为有限数值")
    for axis, val, (low, high) in zip(other_axes, values, POSITION_LIMITS[:3]):
        if not (low <= val <= high):
            raise ValueError(f"保持角度中 {axis}={val:.2f}° 超出固件限位 [{low}, {high}]°")
    return values  # type: ignore[return-value]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def assemble_twelve_axes(
    motor_group: str,
    active_vals: Tuple[float, float, float],
    other_vals: Tuple[float, float, float],
    rear_vals: Tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
) -> Tuple[float, ...]:
    front = (*active_vals, *other_vals) if motor_group == "abc" else (*other_vals, *active_vals)
    return (*front, *rear_vals)


class GaitDiagnosticsLogger:
    """In-memory high-resolution logger for PC CMD timing and MCU FB telemetry (flushed on exit)."""

    COLUMNS = (
        "event", "stage", "host_t_ms", "mcu_ms", "mcu_dt_ms", "tx_dt_ms", "tx_write_us",
        "step_idx", "phase",
        "cmd_k_deg", "cmd_p_deg", "cmd_r_deg", "cmd_vk_rad_s", "cmd_vp_rad_s", "cmd_vr_rad_s",
        "act_k_deg", "act_p_deg", "act_r_deg", "act_vk_rad_s", "act_vp_rad_s", "act_vr_rad_s",
        "tq_k_nm", "tq_p_nm", "tq_r_nm", "age_k_ms", "age_p_ms", "age_r_ms",
        "err_k_deg", "err_p_deg", "err_r_deg", "hold0_deg", "hold1_deg", "hold2_deg",
    )

    def __init__(self, active_axes: Tuple[str, str, str], other_axes: Tuple[str, str, str]):
        self.active_axes = active_axes
        self.other_axes = other_axes
        self.t_origin = time.monotonic()
        self.stage = "init"
        self.rows: List[Tuple] = []
        self._last_cmd_t: Optional[float] = None
        self._last_mcu_ms: Optional[int] = None
        self._last_step_idx: int = -1
        self._last_phase: float = 0.0
        self._last_cmd_angles: Optional[Tuple[float, float, float]] = None
        self._last_cmd_speeds: Optional[Tuple[float, float, float]] = None

    def reset_origin(self, stage: str) -> None:
        self.t_origin = time.monotonic()
        self.stage = stage
        self._last_cmd_t = None

    def set_stage(self, stage: str) -> None:
        self.stage = stage

    def log_cmd(
        self,
        now: float,
        write_us: float,
        step_idx: int,
        phase: float,
        cmd_angles: Tuple[float, float, float],
        cmd_speeds: Tuple[float, float, float],
    ) -> None:
        tx_dt_ms = "" if self._last_cmd_t is None else f"{(now - self._last_cmd_t) * 1000.0:.3f}"
        self._last_cmd_t = now
        self._last_step_idx = step_idx
        self._last_phase = phase
        self._last_cmd_angles = cmd_angles
        self._last_cmd_speeds = cmd_speeds
        self.rows.append((
            "CMD", self.stage, f"{(now - self.t_origin) * 1000.0:.3f}",
            "", "", tx_dt_ms, f"{write_us:.1f}",
            step_idx, f"{phase:.5f}",
            f"{cmd_angles[0]:.3f}", f"{cmd_angles[1]:.3f}", f"{cmd_angles[2]:.3f}",
            f"{cmd_speeds[0]:.4f}", f"{cmd_speeds[1]:.4f}", f"{cmd_speeds[2]:.4f}",
            "", "", "", "", "", "",
            "", "", "", "", "", "",
            "", "", "", "", "", "",
        ))

    def log_fb_block(self, now: float, snapshot: Dict[str, AxisFeedback]) -> None:
        a0, a1, a2 = self.active_axes
        h0, h1, h2 = self.other_axes
        if not all(ax in snapshot and snapshot[ax].ok for ax in (a0, a1, a2, h0, h1, h2)):
            return
        fb0, fb1, fb2 = snapshot[a0], snapshot[a1], snapshot[a2]
        fh0, fh1, fh2 = snapshot[h0], snapshot[h1], snapshot[h2]
        mcu_ms = fb0.mcu_ms
        mcu_dt = "" if self._last_mcu_ms is None else str(mcu_ms - self._last_mcu_ms)
        self._last_mcu_ms = mcu_ms

        if self._last_cmd_angles is not None and self._last_cmd_speeds is not None:
            ck, cp, cr = self._last_cmd_angles
            vk, vp, vr = self._last_cmd_speeds
            cmd_cols = (
                f"{ck:.3f}", f"{cp:.3f}", f"{cr:.3f}",
                f"{vk:.4f}", f"{vp:.4f}", f"{vr:.4f}",
            )
            err_cols = (
                f"{ck - fb0.angle_deg:.3f}",
                f"{cp - fb1.angle_deg:.3f}",
                f"{cr - fb2.angle_deg:.3f}",
            )
        else:
            cmd_cols = ("", "", "", "", "", "")
            err_cols = ("", "", "")

        self.rows.append((
            "FB", self.stage, f"{(now - self.t_origin) * 1000.0:.3f}",
            mcu_ms, mcu_dt, "", "",
            self._last_step_idx, f"{self._last_phase:.5f}",
            *cmd_cols,
            f"{fb0.angle_deg:.3f}", f"{fb1.angle_deg:.3f}", f"{fb2.angle_deg:.3f}",
            f"{fb0.speed_rad_s:.4f}", f"{fb1.speed_rad_s:.4f}", f"{fb2.speed_rad_s:.4f}",
            f"{fb0.torque_nm:.4f}", f"{fb1.torque_nm:.4f}", f"{fb2.torque_nm:.4f}",
            fb0.age_ms, fb1.age_ms, fb2.age_ms,
            *err_cols,
            f"{fh0.angle_deg:.3f}", f"{fh1.angle_deg:.3f}", f"{fh2.angle_deg:.3f}",
        ))

    def save_and_print_summary(self, path: str) -> None:
        parent = os.path.dirname(os.path.abspath(path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(self.COLUMNS)
            writer.writerows(self.rows)

        gait_cmds = [r for r in self.rows if r[0] == "CMD" and r[1] == "gait"]
        gait_fbs = [r for r in self.rows if r[0] == "FB" and r[1] == "gait"]
        tx_dts = sorted(float(r[5]) for r in gait_cmds if r[5] != "")
        mcu_dts = sorted(float(r[4]) for r in gait_fbs if r[4] != "")
        ages = [max(int(r[24]), int(r[25]), int(r[26])) for r in gait_fbs]
        err_k = [abs(float(r[27])) for r in gait_fbs if r[27] != ""]
        err_p = [abs(float(r[28])) for r in gait_fbs if r[28] != ""]
        act_vk = [float(r[18]) for r in gait_fbs]
        act_vp = [float(r[19]) for r in gait_fbs]
        tq_k = [float(r[21]) for r in gait_fbs]
        tq_p = [float(r[22]) for r in gait_fbs]

        def pct(vals: List[float], p: float) -> float:
            if not vals:
                return 0.0
            return vals[min(len(vals) - 1, int(round((len(vals) - 1) * p)))]

        a0, a1, _ = self.active_axes
        print(f"\n=== 诊断日志已保存: {path} (共 {len(self.rows)} 行) ===", flush=True)
        if tx_dts:
            print(
                f"  [上位机发包间隔 tx_dt_ms] n={len(gait_cmds)} | "
                f"min={tx_dts[0]:.2f} p50={pct(tx_dts, 0.5):.2f} p95={pct(tx_dts, 0.95):.2f} max={tx_dts[-1]:.2f} ms",
                flush=True,
            )
        if mcu_dts:
            print(
                f"  [下位机反馈间隔 mcu_dt_ms] n={len(gait_fbs)} | "
                f"min={mcu_dts[0]:.1f} p50={pct(mcu_dts, 0.5):.1f} p95={pct(mcu_dts, 0.95):.1f} max={mcu_dts[-1]:.1f} ms | "
                f"max CAN age={max(ages)} ms",
                flush=True,
            )
        if err_k and err_p:
            rms_k = math.sqrt(sum(e * e for e in err_k) / len(err_k))
            rms_p = math.sqrt(sum(e * e for e in err_p) / len(err_p))
            print(
                f"  [跟踪误差] {a0}(膝) max={max(err_k):.2f}° rms={rms_k:.2f}° | "
                f"{a1}(大腿) max={max(err_p):.2f}° rms={rms_p:.2f}°",
                flush=True,
            )
        if act_vk and act_vp:
            print(
                f"  [实测速度范围] {a0}=[{min(act_vk):+.3f}, {max(act_vk):+.3f}] rad/s | "
                f"{a1}=[{min(act_vp):+.3f}, {max(act_vp):+.3f}] rad/s",
                flush=True,
            )
            print(
                f"  [实测扭矩范围] {a0}=[{min(tq_k):+.3f}, {max(tq_k):+.3f}] Nm | "
                f"{a1}=[{min(tq_p):+.3f}, {max(tq_p):+.3f}] Nm",
                flush=True,
            )


class UsbFeedbackReader:
    """Non-blocking line reader and safety checker for DogH7 USB CDC telemetry."""

    def __init__(
        self,
        fd: int,
        on_block: Optional[Callable[[float, Dict[str, AxisFeedback]], None]] = None,
    ):
        self.fd = fd
        self.on_block = on_block
        self.buffer = bytearray()
        self.latest: Dict[str, AxisFeedback] = {}
        self.last_rx_time: float = 0.0

    def poll(self, timeout_s: float) -> List[str]:
        lines: List[str] = []
        ready = select.select([self.fd], [], [], max(0.0, timeout_s))[0]
        if not ready:
            return lines
        try:
            chunk = os.read(self.fd, 4096)
        except BlockingIOError:
            return lines
        if not chunk:
            raise OSError("USB 连接已断开")
        now = time.monotonic()
        self.last_rx_time = now
        self.buffer.extend(chunk)
        while b"\n" in self.buffer:
            raw_line, _, self.buffer = self.buffer.partition(b"\n")
            text = raw_line.decode("ascii", errors="replace").rstrip("\r")
            lines.append(text)
            if text == "MODE MOTOR1_CALIBRATION":
                raise RuntimeError(
                    "检测到当前烧录的是 Motor1Calibration 单电机标定固件；"
                    "请先烧录 Debug 或 Release 六电机固件后再运行步态"
                )
            if text.startswith("ERR "):
                raise RuntimeError(f"板端返回错误：{text}")
            fb = parse_feedback_line(text, now)
            if fb is not None:
                self.latest[fb.axis] = fb
                if fb.axis == "f" and self.on_block is not None and len(self.latest) == len(AXES):
                    if all(self.latest[ax].mcu_ms == fb.mcu_ms for ax in AXES):
                        self.on_block(now, self.latest)
        if len(self.buffer) > 16384:
            raise RuntimeError("USB 接收缓冲异常（未收到有效换行帧），请确认已烧录 12 电机固件")
        return lines

    def check_health(self, require_all_axes: bool = True) -> None:
        axes = AXES if require_all_axes else tuple(self.latest.keys())
        for axis in axes:
            fb = self.latest.get(axis)
            if fb is None:
                raise RuntimeError(f"未收到电机 {axis} 的反馈")
            if not fb.ok:
                raise RuntimeError(f"电机 {axis} 反馈异常：{fb.raw_state}")
            if not fb.enabled:
                raise RuntimeError(f"电机 {axis} 未使能 (enabled=OFF)")
            if fb.faults != "NONE":
                raise RuntimeError(f"电机 {axis} 存在故障：{fb.faults}")


def drain_stale_usb_input(link: UsbCdcPort, settle_s: float = 0.16, quiet_exit_s: float = 0.02) -> int:
    """Drain stale MCU TX bytes and wait past the 100 ms parser timeout for any open()-echoed bytes.

    On Linux cdc_acm, bytes arriving during the brief window between os.open() and tcsetattr(raw)
    can be echoed back to the STM32H7 if the TTY previously had ECHO enabled. Waiting settle_s
    (> 100 ms MOTOR_USB_FRAME_TIMEOUT_MS) once stream traffic is seen ensures any echoed partial
    frame expires and its ERR FRAME_TIMEOUT / ERR FORMAT reply is completely drained before QZ.
    """
    start = time.monotonic()
    deadline = start + settle_s
    drained = 0
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            break
        wait = min(quiet_exit_s if drained == 0 else 0.02, remaining)
        if not select.select([link.fd], [], [], wait)[0]:
            if drained == 0:
                break
            continue
        try:
            chunk = os.read(link.fd, 4096)
        except BlockingIOError:
            continue
        if not chunk:
            raise OSError("USB 连接已断开")
        drained += len(chunk)
    return drained


def query_initial_state(link: UsbCdcPort, reader: UsbFeedbackReader, timeout_s: float = 2.0) -> Dict[str, AxisFeedback]:
    drain_stale_usb_input(link)
    reader.buffer.clear()
    reader.latest.clear()
    write_all(link.fd, b"QZ")
    deadline = time.monotonic() + timeout_s
    bad = []
    while time.monotonic() < deadline:
        reader.poll(min(0.05, deadline - time.monotonic()))
        if len(reader.latest) == len(AXES):
            reader.check_health(require_all_axes=True)
            # Wait for the board's stationary check, never infer an offset on the host.
            bad = startup_position_errors(reader.latest)
            if not bad:
                return dict(reader.latest)
    if bad:
        raise RuntimeError("上电反馈越界，未发送运动指令，请检查关节姿态和零位 " + " ".join(bad))
    missing = [a for a in AXES if a not in reader.latest]
    raise TimeoutError(
        f"等待 QZ 12 轴反馈超时（缺少：{','.join(missing)}）；请检查供电、双路 CAN FD 总线及 12 电机固件"
    )


def send_twelve_axis_target(
    link: UsbCdcPort,
    angles_deg: Tuple[float, ...],
) -> str:
    cmd = format_twelve_axis_position_command(angles_deg)
    validate(cmd, single_axis=False)
    write_all(link.fd, cmd.encode("ascii"))
    return cmd


def move_to_start_pose(
    link: UsbCdcPort,
    reader: UsbFeedbackReader,
    motor_group: str,
    target_active: Tuple[float, float, float],
    hold_other: Tuple[float, float, float],
    hold_rear: Tuple[float, float, float, float, float, float],
    init_speed_rad_s: float,
    tolerance_deg: float = 2.5,
    ramp_rate_hz: float = 50.0,
) -> None:
    """Smoothly interpolate in small steps to the start pose (required for direct MIT PD mode)."""
    active_axes = ("A", "B", "C") if motor_group == "abc" else ("D", "E", "F")
    final_angles = assemble_twelve_axes(motor_group, target_active, hold_other, hold_rear)
    initial = reader.latest
    start_angles = tuple(
        clamp(initial[axis].angle_deg, low, high)
        for axis, (low, high) in zip(AXES, POSITION_LIMITS)
    )
    max_delta_deg = max(
        abs(final_angles[i] - start_angles[i]) for i in range(len(AXES))
    )
    est_time = math.radians(max_delta_deg) / init_speed_rad_s
    ramp_dt = 1.0 / ramp_rate_hz
    ramp_steps = max(1, int(math.ceil(est_time * ramp_rate_hz)))

    print(
        f"[起步] MIT PD 平滑插值移动到右后腿起始站立姿态 "
        f"{active_axes[0]}={target_active[0]:.2f}° {active_axes[1]}={target_active[1]:.2f}° "
        f"{active_axes[2]}={target_active[2]:.2f}° (速度 {init_speed_rad_s:.2f} rad/s, {ramp_steps} 步 / {est_time:.2f} s)",
        flush=True,
    )

    t0 = time.monotonic()
    last_print = 0.0
    for step in range(1, ramp_steps + 1):
        target_time = t0 + (step - 1) * ramp_dt
        while True:
            remaining = target_time - time.monotonic()
            if remaining <= 0.0:
                break
            reader.poll(min(0.01, remaining))
            reader.check_health(require_all_axes=True)

        alpha = step / ramp_steps
        interp_angles = tuple(
            start_angles[i] + (final_angles[i] - start_angles[i]) * alpha
            for i in range(len(AXES))
        )
        send_twelve_axis_target(link, interp_angles)
        reader.poll(0.0)
        reader.check_health(require_all_axes=True)

        now = time.monotonic()
        if now - last_print >= 0.4:
            errs = [
                abs(reader.latest[axis].angle_deg - target_active[i])
                for i, axis in enumerate(active_axes)
            ]
            print(
                f"  起步中 ({alpha*100:4.0f}%): "
                f"{active_axes[0]}={reader.latest[active_axes[0]].angle_deg:+6.2f}° (err {errs[0]:4.2f}°) | "
                f"{active_axes[1]}={reader.latest[active_axes[1]].angle_deg:+6.2f}° (err {errs[1]:4.2f}°) | "
                f"{active_axes[2]}={reader.latest[active_axes[2]].angle_deg:+6.2f}° (err {errs[2]:4.2f}°)",
                flush=True,
            )
            last_print = now

    # Wait briefly for PD tracking to settle within tolerance.
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        reader.poll(0.02)
        reader.check_health(require_all_axes=True)
        now = time.monotonic()
        if reader.last_rx_time and (now - reader.last_rx_time) > 0.5:
            raise TimeoutError("等待到位期间超过 0.5 s 未收到板端反馈")
        errs = [
            abs(reader.latest[axis].angle_deg - target_active[i])
            for i, axis in enumerate(active_axes)
        ]
        if all(err <= tolerance_deg for err in errs):
            print("[起步] 已到达右后腿起始站立姿态。", flush=True)
            return
    raise TimeoutError(
        f"移动到起始姿态超时（允许误差 ±{tolerance_deg:.1f}°），"
        f"当前 {active_axes[0]}={reader.latest[active_axes[0]].angle_deg:.2f}° "
        f"{active_axes[1]}={reader.latest[active_axes[1]].angle_deg:.2f}° "
        f"{active_axes[2]}={reader.latest[active_axes[2]].angle_deg:.2f}°"
    )


def print_plan_summary(plan: GaitPlan, motor_group: str) -> None:
    p = plan.params
    g = plan.geometry
    w0 = plan.waypoints[0]
    a_lbl, b_lbl, c_lbl = ("A", "B", "C") if motor_group == "abc" else ("D", "E", "F")
    print(f"=== DogH7 右后腿单腿步态规划摘要（电机组 {a_lbl}/{b_lbl}/{c_lbl}）===")
    print(
        f"连杆参数 (URDF 右后): L1={g.thigh_length_m*1000:.1f} mm, L2={g.calf_length_m*1000:.1f} mm, "
        f"alpha0={math.degrees(g.calf_zero_angle_rad):.2f}°, "
        f"URDF 原生角度协议（{a_lbl} 机械零位={g.knee_zero_urdf_deg:+.1f}°）"
    )
    mode_desc = f"mode={p.gait_mode}" if p.gait_mode == "ellipse" else f"mode=cycloid/{p.stance_profile}"
    print(
        f"步态参数: stand=({p.stand_x_m*1000:+.1f}, {(g.hip_lateral_offset_m+p.stand_y_offset_m)*1000:+.1f}, "
        f"{p.stand_z_m*1000:+.1f}) mm | stride=({p.stride_x_m*1000:.1f}, {p.stride_y_m*1000:.1f}) mm | "
        f"height={p.step_height_m*1000:.1f} mm | period={p.period_s:.2f} s | "
        f"rate={plan.rate_hz:.1f} Hz ({len(plan.waypoints)} 点/周期, {mode_desc})"
    )
    print(
        f"起始站立角 (phase=0): {a_lbl}={w0.knee_deg:+.2f}°, {b_lbl}={w0.hip_pitch_deg:+.2f}°, {c_lbl}={w0.hip_roll_deg:+.2f}°"
    )
    print(
        f"关节角度范围: {a_lbl}=[{plan.knee_range_deg[0]:+.2f}°, {plan.knee_range_deg[1]:+.2f}°] (限位 -25~65°) | "
        f"{b_lbl}=[{plan.hip_pitch_range_deg[0]:+.2f}°, {plan.hip_pitch_range_deg[1]:+.2f}°] (限位 -90~0°) | "
        f"{c_lbl}=[{plan.hip_roll_range_deg[0]:+.2f}°, {plan.hip_roll_range_deg[1]:+.2f}°] (限位 -90~90°)"
    )
    print(
        f"关节指令速度峰值: v{a_lbl}={plan.max_vel_rad_s[0]:.3f} rad/s (限 1.0) | "
        f"v{b_lbl}={plan.max_vel_rad_s[1]:.3f} rad/s (限 3.0) | "
        f"v{c_lbl}={plan.max_vel_rad_s[2]:.3f} rad/s (限 3.0)"
    )
    print(
        f"URDF 膝关节角度范围: [{plan.urdf_knee_range_deg[0]:+.2f}°, {plan.urdf_knee_range_deg[1]:+.2f}°] "
        f"(URDF 限位 [{g.urdf_knee_min_deg:+.1f}°, {g.urdf_knee_max_deg:+.1f}°])"
    )


def save_plan_plot(plan: GaitPlan, out_path: str, motor_group: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise RuntimeError(f"使用 --plot 需要安装 matplotlib：{exc}") from exc

    a_lbl, b_lbl, c_lbl = ("A", "B", "C") if motor_group == "abc" else ("D", "E", "F")
    t = [w.index * plan.dt_s for w in plan.waypoints]
    xs = [w.x_m * 1000.0 for w in plan.waypoints]
    zs = [w.z_m * 1000.0 for w in plan.waypoints]
    knee = [w.knee_deg for w in plan.waypoints]
    hip_p = [w.hip_pitch_deg for w in plan.waypoints]
    hip_r = [w.hip_roll_deg for w in plan.waypoints]
    vk = [w.knee_vel_rad_s for w in plan.waypoints]
    vp = [w.hip_pitch_vel_rad_s for w in plan.waypoints]

    fig, axes = plt.subplots(1, 3, figsize=(14, 4.2))
    axes[0].plot(xs + [xs[0]], zs + [zs[0]], "-o", markersize=2)
    axes[0].scatter([xs[0]], [zs[0]], color="red", zorder=5, label="Start (phase=0)")
    axes[0].set_title("Right-Rear Foot Trajectory (X-Z)")
    axes[0].set_xlabel("X forward (mm)")
    axes[0].set_ylabel("Z up (mm)")
    axes[0].axis("equal")
    axes[0].grid(True, alpha=0.4)
    axes[0].legend()

    axes[1].plot(t, knee, label=f"{a_lbl} (Knee, 0..90)")
    axes[1].plot(t, hip_p, label=f"{b_lbl} (Hip pitch, 0..90)")
    axes[1].plot(t, hip_r, label=f"{c_lbl} (Hip roll, -90..90)")
    axes[1].axhline(0, color="gray", linestyle="--", linewidth=0.8)
    axes[1].axhline(90, color="gray", linestyle="--", linewidth=0.8)
    axes[1].set_title("Joint Angles (DogH7 Output Shaft)")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Angle (deg)")
    axes[1].grid(True, alpha=0.4)
    axes[1].legend()

    axes[2].plot(t, vk, label=f"v{a_lbl} cmd (limit 1.0)")
    axes[2].plot(t, vp, label=f"v{b_lbl} cmd (limit 3.0)")
    axes[2].axhline(1.0, color="red", linestyle="--", linewidth=0.9, label=f"{a_lbl} limit (1.0 rad/s)")
    axes[2].set_title("Commanded Joint Speeds")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Speed (rad/s)")
    axes[2].grid(True, alpha=0.4)
    axes[2].legend()

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"已保存步态轨迹预览图: {out_path}", flush=True)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="DogH7 右后腿单腿摆线步态 USB CDC 实时控制器"
    )
    parser.add_argument("--device", help="USB CDC 设备，如 /dev/ttyACM0；默认自动匹配唯一端口")
    parser.add_argument("--motor-group", choices=("abc", "def"), default="abc",
                        help="右后腿所接电机组：abc（默认，A=膝/B=大腿/C=髋侧摆）或 def（D=膝/E=大腿/F=髋侧摆）")
    parser.add_argument("--dry-run", action="store_true", help="仅规划并校验轨迹、打印示例指令，不连接硬件")
    parser.add_argument("--plot", metavar="PNG_PATH", help="可选：保存足端轨迹和关节曲线图")
    parser.add_argument("--stand-only", action="store_true", help="仅缓慢移动到起始站立姿态并保持，用于实机零位与方向核对")
    parser.add_argument("--stand-hold-s", type=float, default=3.0, help="--stand-only 模式下保持秒数（默认 3.0 s）")
    parser.add_argument("--cycles", type=int, default=0, help="步态循环次数；0 表示持续运行直到 Ctrl+C（默认 0）")
    parser.add_argument("--gait-mode", choices=("ellipse", "cycloid"), default="ellipse",
                        help="步态轨迹模式：ellipse（默认，连续椭圆步态无停顿）或 cycloid（平底支撑+摆线抬腿）")
    parser.add_argument("--period", type=float, default=None, help="单个步态周期秒数（ellipse 默认 2.0 s，cycloid 默认 3.0 s）")
    parser.add_argument("--stride-mm", type=float, default=80.0, help="前后步长 mm（默认 80 mm）")
    parser.add_argument("--height-mm", type=float, default=40.0, help="摆动相抬腿高度 mm（默认 40 mm）")
    parser.add_argument("--stand-x-mm", type=float, default=0.0, help="站立中心 X 坐标 mm，相对髋俯仰轴（默认 0 mm）")
    parser.add_argument("--stand-z-mm", type=float, default=-250.0, help="站立足端 Z 高度 mm，相对髋轴向下为负（默认 -250 mm）")
    parser.add_argument("--stride-y-mm", type=float, default=0.0, help="可选左右侧向步长 mm（默认 0 mm，保持侧摆=0°）")
    parser.add_argument("--stand-y-offset-mm", type=float, default=0.0, help="可选侧向偏移 mm（默认 0 mm）")
    parser.add_argument("--swing-ratio", type=float, default=0.5, help="摆动相占空比（默认 0.5）")
    parser.add_argument("--stance-profile", choices=("linear", "smooth"), default="smooth", help="支撑相速度曲线（默认 smooth，消除起落脚速度拐点）")
    parser.add_argument("--rate", type=float, default=100.0, help="USB 指令下发频率 Hz（MIT PD 模式默认 100 Hz，步距更细）")
    parser.add_argument("--lookahead-steps", type=int, default=0, help="直接 MIT PD 模式无需前瞻（默认 0）")
    parser.add_argument("--init-speed", type=float, default=0.25, help="起步移动到站立姿态的速度 rad/s（默认 0.25）")
    parser.add_argument("--hold-other", "--hold-def", dest="hold_other",
                        help="手动指定另一条腿三轴保持角度（度），例如 0,0,0；默认自动读取 QZ 保持当前角")
    parser.add_argument("--knee-zero-urdf-deg", type=float, default=65.0, help="实机膝关节 0° 对应的 URDF 右后3_joint 角度（默认 +65°）")
    parser.add_argument("--roll-sign", type=int, choices=(-1, 1), default=1, help="侧摆轴相对 URDF 右后1_joint 的符号（默认 +1）")
    parser.add_argument("--margin-deg", type=float, default=2.0, help="软件限位内缩安全余量（默认 2.0°）")
    parser.add_argument("--telemetry-interval", type=float, default=0.25, help="运行期终端打印反馈间隔秒数（默认 0.25 s）")
    parser.add_argument("--log-csv", metavar="CSV_PATH", help="记录高频诊断日志（内存缓冲、结束落盘，不影响实时性）")
    return parser


def resolve_device(device: Optional[str]) -> str:
    if device is not None:
        return device
    devices = sorted(glob.glob("/dev/ttyACM*"))
    if len(devices) != 1:
        raise ValueError(f"未找到唯一 /dev/ttyACM* 设备（当前：{devices or '无'}），请使用 --device 指定")
    return devices[0]


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.cycles < 0:
        parser.error("--cycles 必须为非负整数（0 表示持续运行）")
    if not (math.isfinite(args.init_speed) and 0.02 <= args.init_speed <= 0.8):
        parser.error("--init-speed 必须在 [0.02, 0.8] rad/s 范围内")
    if not (math.isfinite(args.stand_hold_s) and args.stand_hold_s >= 0.0):
        parser.error("--stand-hold-s 必须为非负数")
    if not (math.isfinite(args.telemetry_interval) and args.telemetry_interval > 0.0):
        parser.error("--telemetry-interval 必须为正数")

    active_axes = ("A", "B", "C") if args.motor_group == "abc" else ("D", "E", "F")
    other_axes = ("D", "E", "F") if args.motor_group == "abc" else ("A", "B", "C")

    explicit_hold_other: Optional[Tuple[float, float, float]] = None
    if args.hold_other is not None:
        try:
            explicit_hold_other = parse_hold_triplet(args.hold_other, other_axes)
        except ValueError as err:
            parser.error(str(err))

    geom = RightRearLegGeometry(
        knee_zero_urdf_deg=args.knee_zero_urdf_deg,
        roll_sign=float(args.roll_sign),
    )
    period_s = args.period if args.period is not None else (2.0 if args.gait_mode == "ellipse" else 3.0)
    params = GaitParams(
        stand_x_m=args.stand_x_mm / 1000.0,
        stand_y_offset_m=args.stand_y_offset_mm / 1000.0,
        stand_z_m=args.stand_z_mm / 1000.0,
        stride_x_m=args.stride_mm / 1000.0,
        stride_y_m=args.stride_y_mm / 1000.0,
        step_height_m=args.height_mm / 1000.0,
        period_s=period_s,
        swing_ratio=args.swing_ratio,
        gait_mode=args.gait_mode,
        stance_profile=args.stance_profile,
    )

    try:
        plan = build_gait_plan(
            params=params,
            geom=geom,
            rate_hz=args.rate,
            limit_margin_deg=args.margin_deg,
            lookahead_steps=args.lookahead_steps,
        )
    except ValueError as err:
        print(f"步态规划校验失败：{err}", file=sys.stderr)
        return 2

    print_plan_summary(plan, args.motor_group)
    if args.plot:
        save_plan_plot(plan, args.plot, args.motor_group)

    if args.dry_run:
        hold_other = explicit_hold_other if explicit_hold_other is not None else (0.0, 0.0, 0.0)
        print("\n=== Dry-Run 示例 USB 指令（12 轴 MIT PD 无 V 协议，未连接硬件）===")
        for idx in (0, len(plan.waypoints) // 4, len(plan.waypoints) // 2, 3 * len(plan.waypoints) // 4):
            w = plan.waypoints[idx]
            angles = assemble_twelve_axes(
                args.motor_group,
                (w.knee_deg, w.hip_pitch_deg, w.hip_roll_deg),
                hold_other,
            )
            cmd = format_twelve_axis_position_command(angles)
            validate(cmd, single_axis=False)
            print(
                f"  step={w.index:3d} phase={w.phase:.2f} foot=({w.x_m*1000:+6.1f},{w.z_m*1000:+6.1f})mm -> {cmd}"
            )
        return 0

    try:
        device = resolve_device(args.device)
    except ValueError as err:
        print(str(err), file=sys.stderr)
        return 2

    link = UsbCdcPort(device)
    logger: Optional[GaitDiagnosticsLogger] = (
        GaitDiagnosticsLogger(active_axes, other_axes) if args.log_csv else None
    )
    reader = UsbFeedbackReader(link.fd, on_block=logger.log_fb_block if logger else None)
    motion_started = False
    try:
        print(f"\n已打开 USB CDC: {device}，正在查询 QZ 检查六轴状态...", flush=True)
        initial = query_initial_state(link, reader)
        for axis in AXES:
            fb = initial[axis]
            print(
                f"  初始 {axis}: angle={fb.angle_deg:+6.2f}° | torque={fb.torque_nm:+6.3f} Nm | "
                f"temp={fb.temp_c} C | faults={fb.faults}",
                flush=True,
            )

        if explicit_hold_other is not None:
            hold_other = explicit_hold_other
        else:
            hold_other = tuple(
                clamp(initial[axis].angle_deg, low, high)
                for axis, (low, high) in zip(other_axes, POSITION_LIMITS[:3])
            )  # type: ignore[assignment]
        hold_rear = tuple(
            clamp(initial[axis].angle_deg, low, high)
            for axis, (low, high) in zip("abcdef", POSITION_LIMITS[6:])
        )  # type: ignore[assignment]
        print(
            f"另一条前腿 {''.join(other_axes)} 保持角度: "
            f"{other_axes[0]}={hold_other[0]:.2f}°, {other_axes[1]}={hold_other[1]:.2f}°, {other_axes[2]}={hold_other[2]:.2f}°",
            flush=True,
        )

        w0 = plan.waypoints[0]
        motion_started = True
        if logger is not None:
            logger.set_stage("move_to_start")
        move_to_start_pose(
            link=link,
            reader=reader,
            motor_group=args.motor_group,
            target_active=(w0.knee_deg, w0.hip_pitch_deg, w0.hip_roll_deg),
            hold_other=hold_other,
            hold_rear=hold_rear,
            init_speed_rad_s=args.init_speed,
        )

        if args.stand_only:
            if logger is not None:
                logger.set_stage("stand_hold")
            print(f"[站立校验] 保持右后腿站立姿态 {args.stand_hold_s:.1f} s（可按 Ctrl+C 提前结束）...", flush=True)
            hold_end = time.monotonic() + args.stand_hold_s
            while time.monotonic() < hold_end:
                reader.poll(min(0.05, hold_end - time.monotonic()))
                reader.check_health(require_all_axes=True)
            print("[站立校验] 完成。", flush=True)
            return 0

        steps_per_cycle = len(plan.waypoints)
        total_steps: Optional[int] = None if args.cycles == 0 else (args.cycles * steps_per_cycle + 1)
        cycle_label = "持续（Ctrl+C 停止）" if args.cycles == 0 else f"{args.cycles} 周期"
        print(
            f"\n[步态运行] 开始右后腿（{''.join(active_axes)}）MIT PD 直接角度步态：{cycle_label}，频率 {plan.rate_hz:.1f} Hz ...",
            flush=True,
        )

        t0 = time.monotonic()
        if logger is not None:
            logger.reset_origin("gait")
        last_telemetry = t0
        step_idx = 0

        while total_steps is None or step_idx < total_steps:
            target_time = t0 + step_idx * plan.dt_s
            while True:
                remaining = target_time - time.monotonic()
                if remaining <= 0.0:
                    break
                reader.poll(min(0.01, remaining))
                reader.check_health(require_all_axes=True)

            w = plan.waypoints[step_idx % steps_per_cycle]
            nominal_angles = (w.knee_deg, w.hip_pitch_deg, w.hip_roll_deg)
            angles = assemble_twelve_axes(args.motor_group, nominal_angles, hold_other, hold_rear)
            tx_start = time.monotonic()
            send_twelve_axis_target(link, angles)
            tx_end = time.monotonic()
            if logger is not None:
                logger.log_cmd(
                    now=tx_end,
                    write_us=(tx_end - tx_start) * 1e6,
                    step_idx=step_idx,
                    phase=w.phase,
                    cmd_angles=nominal_angles,
                    cmd_speeds=(0.0, 0.0, 0.0),
                )
            reader.poll(0.0)
            reader.check_health(require_all_axes=True)

            now = time.monotonic()
            if reader.last_rx_time and (now - reader.last_rx_time) > 0.5:
                raise TimeoutError("步态运行中超过 0.5 s 未收到板端反馈")

            if now - last_telemetry >= args.telemetry_interval:
                fb0 = reader.latest[active_axes[0]]
                fb1 = reader.latest[active_axes[1]]
                fb2 = reader.latest[active_axes[2]]
                cycle_num = step_idx // steps_per_cycle + 1
                print(
                    f"  [cyc {cycle_num} p={w.phase:.2f}] "
                    f"{active_axes[0]}:{w.knee_deg:5.1f}->{fb0.angle_deg:5.1f}°({fb0.torque_nm:+.2f}Nm) | "
                    f"{active_axes[1]}:{w.hip_pitch_deg:5.1f}->{fb1.angle_deg:5.1f}°({fb1.torque_nm:+.2f}Nm) | "
                    f"{active_axes[2]}:{w.hip_roll_deg:+5.1f}->{fb2.angle_deg:+5.1f}°",
                    flush=True,
                )
                last_telemetry = now

            step_idx += 1

        print("[步态运行] 已完成预定周期，回到中性站立姿态。", flush=True)
        return 0
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，正在安全停止电机...", file=sys.stderr)
        return 130
    finally:
        if motion_started:
            prev_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
            try:
                # Leading '\n' safely resets any half-written command before SZ.
                write_all(link.fd, b"\nSZ")
                print("已发送 SZ，停止全部轨迹并保持当前位置。", flush=True)
            except (OSError, TimeoutError) as err:
                print(f"发送 SZ 失败：{err}；请立即检查硬件急停状态！", file=sys.stderr)
            finally:
                signal.signal(signal.SIGINT, prev_sigint)
        link.close()
        if logger is not None and args.log_csv:
            try:
                logger.save_and_print_summary(args.log_csv)
            except OSError as err:
                print(f"保存诊断日志失败：{err}", file=sys.stderr)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"运行中止：{exc}", file=sys.stderr)
        sys.exit(1)
