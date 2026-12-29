#!/usr/bin/env python3
"""Four-leg standing controller for DogH7 (12 motors, dual FDCAN) using direct MIT PD angle control.

Pure Python standard library only.

Motor layout (matching Core/Src/main.c):
  - FDCAN1 (id 1..6):
      FL 左前腿: A(id=1 膝 3:1), B(id=2 大腿 1:1), C(id=3 侧摆 1:1)
      FR 右前腿: D(id=4 膝 3:1), E(id=5 大腿 1:1), F(id=6 侧摆 1:1)
  - FDCAN2 (id 7..12):
      RL 左后腿: a(id=7 膝 3:1), b(id=8 大腿 1:1), c(id=9 侧摆 1:1)
      RR 右后腿: d(id=10 膝 3:1), e(id=11 大腿 1:1), f(id=12 侧摆 1:1)

Protocol (direct MIT PD, no V speed field):
  AL<a1>BL<b1>CL<c1>DL<a2>EL<b2>FL<c2>aL<a3>bL<b3>cL<c3>dL<a4>eL<b4>fL<c4>Z

Safety design:
  1. Validates all 12 target angles against DogH7 software limits before touching USB.
  2. Drains stale STM32 TX buffer and verifies all 12 motors report fresh, enabled,
     fault-free feedback via QZ.
  3. Uses a C1-smooth cosine S-curve interpolation at 100 Hz (capped by --max-speed)
     so all four legs smoothly lift into standing posture without sudden PD jumps.
  4. Continuously monitors all 12 motors for ERR, faults, STALE/NO_DATA, and excessive
     motor-side torque (--max-torque-nm), and always sends '\\nSZ' on exit or Ctrl+C.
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
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from leg_kinematics import (
    RightRearLegGeometry,
    format_twelve_axis_position_command,
    ik_right_rear,
)
from usb_cdc import UsbCdcPort
from usb_motor import AXES, POSITION_LIMITS, startup_position_errors, validate, write_all


LEG_NAMES: Tuple[str, ...] = ("FL", "FR", "RL", "RR")
LEG_CN_NAMES: Tuple[str, ...] = ("左前", "右前", "左后", "右后")
LEG_AXES: Tuple[Tuple[str, str, str], ...] = (
    ("A", "B", "C"),
    ("D", "E", "F"),
    ("a", "b", "c"),
    ("d", "e", "f"),
)
KNEE_AXES: Tuple[str, ...] = ("A", "D", "a", "d")
THIGH_AXES: Tuple[str, ...] = ("B", "E", "b", "e")
# USB speed is measured at the joint. Only the knees have an external 3:1 gear.
MOTOR_SPEED_WARN_RAD_S = {
    ax: 9.0 if ax in KNEE_AXES else 3.0
    for ax in AXES
}
DEFAULT_KNEE_MAX_TORQUE_NM: float = 11.5
DEFAULT_THIGH_MAX_TORQUE_NM: float = 28.0
DEFAULT_OTHER_MAX_TORQUE_NM: float = 18.0


def build_axis_torque_limits(
    knee_max_torque_nm: float = DEFAULT_KNEE_MAX_TORQUE_NM,
    other_max_torque_nm: float = DEFAULT_OTHER_MAX_TORQUE_NM,
    thigh_max_torque_nm: Optional[float] = None,
) -> Dict[str, float]:
    thigh_limit = (
        DEFAULT_THIGH_MAX_TORQUE_NM
        if thigh_max_torque_nm is None
        else thigh_max_torque_nm
    )
    limits: Dict[str, float] = {}
    for axis in AXES:
        if axis in KNEE_AXES:
            limits[axis] = knee_max_torque_nm
        elif axis in THIGH_AXES:
            limits[axis] = thigh_limit
        else:
            limits[axis] = other_max_torque_nm
    return limits


def parse_active_legs(spec: str) -> Tuple[str, ...]:
    token = spec.strip().lower()
    aliases = {
        "all": LEG_NAMES,
        "right": ("FR", "RR"),
        "left": ("FL", "RL"),
        "front": ("FL", "FR"),
        "rear": ("RL", "RR"),
    }
    if token in aliases:
        return aliases[token]
    chosen: List[str] = []
    for part in spec.split(","):
        name = part.strip().upper()
        if name not in LEG_NAMES:
            raise ValueError(
                f"无效腿名 '{part.strip()}'；可选 all/right/left/front/rear 或 FL,FR,RL,RR 组合"
            )
        if name not in chosen:
            chosen.append(name)
    if not chosen:
        raise ValueError("--legs 不能为空")
    return tuple(name for name in LEG_NAMES if name in chosen)


def mask_inactive_legs(
    target_angles: Tuple[float, ...],
    hold_angles: Tuple[float, ...],
    active_legs: Sequence[str],
) -> Tuple[float, ...]:
    active_set = set(active_legs)
    merged = list(hold_angles)
    for leg_idx, name in enumerate(LEG_NAMES):
        if name in active_set:
            base = leg_idx * 3
            merged[base:base + 3] = target_angles[base:base + 3]
    return tuple(merged)

FEEDBACK_OK_RE = re.compile(
    r"^\[(?P<ms>\d+)\s+ms\]\s+(?P<axis>[A-Fa-f])\(id=(?P<id>\d+)\)\s+"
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
    r"^\[(?P<ms>\d+)\s+ms\]\s+(?P<axis>[A-Fa-f])\(id=(?P<id>\d+)\)\s+(?P<state>NO_DATA|STALE.*)$"
)
IMU_OK_RE = re.compile(
    r"^\[(?P<ms>\d+)\s+ms\]\s+IMU\s+"
    r"roll=(?P<roll>[+-]?\d+(?:\.\d+)?|---)\s+deg\s+\|\s+"
    r"pitch=(?P<pitch>[+-]?\d+(?:\.\d+)?|---)\s+deg\s+\|\s+"
    r"yaw=(?P<yaw>[+-]?\d+(?:\.\d+)?|---)\s+deg\s+\|\s+"
    r"gyro_x=(?P<gx>[+-]?\d+(?:\.\d+)?|---)\s+rad/s\s+\|\s+"
    r"gyro_y=(?P<gy>[+-]?\d+(?:\.\d+)?|---)\s+rad/s\s+\|\s+"
    r"gyro_z=(?P<gz>[+-]?\d+(?:\.\d+)?|---)\s+rad/s\s+\|\s+"
    r"age=(?P<age>\d+)\s+ms(?:\s*\|.*)?$"
)
IMU_BAD_RE = re.compile(r"^\[(?P<ms>\d+)\s+ms\]\s+IMU\s+(?P<state>NO_DATA.*|STALE.*)$")


class BoardTorqueTripError(RuntimeError):
    """Raised when MCU reports ERR TORQUE and enters soft-damping descent."""


@dataclass
class ImuFeedback:
    mcu_ms: int
    ok: bool
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    gyro_x_rad_s: float = 0.0
    gyro_y_rad_s: float = 0.0
    gyro_z_rad_s: float = 0.0
    age_ms: int = 0
    raw_state: str = ""
    host_time: float = 0.0


def parse_imu_line(line: str, now: float) -> Optional[ImuFeedback]:
    match = IMU_OK_RE.match(line)
    if match:
        fields = ("roll", "pitch", "yaw", "gx", "gy", "gz")
        if any(match.group(k) == "---" for k in fields):
            return ImuFeedback(
                mcu_ms=int(match.group("ms")),
                ok=False,
                age_ms=int(match.group("age")),
                raw_state="PARTIAL_IMU",
                host_time=now,
            )
        return ImuFeedback(
            mcu_ms=int(match.group("ms")),
            ok=True,
            roll_deg=float(match.group("roll")),
            pitch_deg=float(match.group("pitch")),
            yaw_deg=float(match.group("yaw")),
            gyro_x_rad_s=float(match.group("gx")),
            gyro_y_rad_s=float(match.group("gy")),
            gyro_z_rad_s=float(match.group("gz")),
            age_ms=int(match.group("age")),
            host_time=now,
        )
    bad = IMU_BAD_RE.match(line)
    if bad:
        return ImuFeedback(
            mcu_ms=int(bad.group("ms")),
            ok=False,
            raw_state=bad.group("state"),
            host_time=now,
        )
    return None


@dataclass
class AxisFeedback:
    axis: str
    display_id: int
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
            display_id=int(match.group("id")),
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
            display_id=int(bad.group("id")),
            mcu_ms=int(bad.group("ms")),
            ok=False,
            raw_state=bad.group("state"),
            host_time=now,
        )
    return None


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def cosine_smoothstep(u: float) -> float:
    """C1-smooth S-curve in [0, 1] with zero slope at u=0 and u=1."""
    u = clamp(u, 0.0, 1.0)
    return 0.5 * (1.0 - math.cos(math.pi * u))


def compute_four_leg_angles(
    stand_z_m: float,
    front_x_m: float = 0.0,
    rear_x_m: float = 0.0,
    roll_deg: float = 0.0,
    geom: RightRearLegGeometry = RightRearLegGeometry(),
    margin_deg: float = 2.0,
) -> Tuple[float, ...]:
    """Compute validated 12-axis target angles (FL, FR, RL, RR) for a symmetric four-leg pose."""
    fk_knee_f, fk_hip_f, _ = ik_right_rear(front_x_m, geom.hip_lateral_offset_m, stand_z_m, geom)
    fk_knee_r, fk_hip_r, _ = ik_right_rear(rear_x_m, geom.hip_lateral_offset_m, stand_z_m, geom)
    angles = (
        fk_knee_f, fk_hip_f, roll_deg,   # FL: A, B, C
        fk_knee_f, fk_hip_f, roll_deg,   # FR: D, E, F
        fk_knee_r, fk_hip_r, roll_deg,   # RL: a, b, c
        fk_knee_r, fk_hip_r, roll_deg,   # RR: d, e, f
    )
    return validate_twelve_angles(angles, margin_deg=margin_deg)


def parse_direct_leg_triplet(text: str, margin_deg: float = 2.0) -> Tuple[float, ...]:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 3:
        raise ValueError("--angles 需要三个逗号分隔角度：膝,大腿,侧摆，例如 49.7,42.8,0")
    vals = tuple(float(p) for p in parts)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("--angles 必须为有限数值")
    return validate_twelve_angles(vals * 4, margin_deg=margin_deg)


def validate_twelve_angles(angles: Sequence[float], margin_deg: float = 2.0) -> Tuple[float, ...]:
    if len(angles) != 12:
        raise ValueError(f"需要 12 个目标角度，当前 {len(angles)} 个")
    for axis, angle, (low, high) in zip(AXES, angles, POSITION_LIMITS):
        if not math.isfinite(angle):
            raise ValueError(f"轴 {axis} 目标角度非法：{angle}")
        safe_low = low + margin_deg
        safe_high = high - margin_deg
        if not (safe_low <= angle <= safe_high):
            raise ValueError(
                f"轴 {axis} 目标角度 {angle:.2f}° 超出安全范围 [{safe_low:.1f}°, {safe_high:.1f}°] "
                f"(固件限位 [{low:.1f}°, {high:.1f}°])"
            )
    return tuple(float(a) for a in angles)


class StandDiagnosticsLogger:
    """In-memory 12-motor logger flushed cleanly on exit (zero disk I/O during motion)."""

    COLUMNS = (
        "event", "stage", "host_t_ms", "mcu_ms", "tx_dt_ms", "max_age_ms",
        *(f"cmd_{ax}_deg" for ax in AXES),
        *(f"act_{ax}_deg" for ax in AXES),
        *(f"tq_{ax}_nm" for ax in AXES),
    )

    def __init__(self) -> None:
        self.t0 = time.monotonic()
        self.stage = "init"
        self.rows: List[Tuple] = []
        self._last_cmd_t: Optional[float] = None
        self._last_cmd_angles: Optional[Tuple[float, ...]] = None

    def set_stage(self, stage: str) -> None:
        self.stage = stage

    def log_cmd(self, now: float, angles: Tuple[float, ...]) -> None:
        tx_dt = "" if self._last_cmd_t is None else f"{(now - self._last_cmd_t) * 1000.0:.3f}"
        self._last_cmd_t = now
        self._last_cmd_angles = angles
        self.rows.append((
            "CMD", self.stage, f"{(now - self.t0) * 1000.0:.3f}", "", tx_dt, "",
            *(f"{a:.3f}" for a in angles),
            *("" for _ in AXES),
            *("" for _ in AXES),
        ))

    def log_fb_block(self, now: float, snapshot: Dict[str, AxisFeedback]) -> None:
        if not all(ax in snapshot and snapshot[ax].ok for ax in AXES):
            return
        mcu_ms = snapshot["A"].mcu_ms
        max_age = max(snapshot[ax].age_ms for ax in AXES)
        cmd_cols = (
            tuple(f"{a:.3f}" for a in self._last_cmd_angles)
            if self._last_cmd_angles is not None
            else tuple("" for _ in AXES)
        )
        self.rows.append((
            "FB", self.stage, f"{(now - self.t0) * 1000.0:.3f}", mcu_ms, "", max_age,
            *cmd_cols,
            *(f"{snapshot[ax].angle_deg:.3f}" for ax in AXES),
            *(f"{snapshot[ax].torque_nm:.4f}" for ax in AXES),
        ))

    def save_and_print_summary(self, path: str) -> None:
        parent = os.path.dirname(os.path.abspath(path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(self.COLUMNS)
            writer.writerows(self.rows)
        fbs = [r for r in self.rows if r[0] == "FB"]
        cmds = [r for r in self.rows if r[0] == "CMD"]
        max_age = max((int(r[5]) for r in fbs), default=0)
        print(
            f"\n=== 12 电机诊断日志已保存: {path} (CMD={len(cmds)}, FB={len(fbs)}, max CAN age={max_age} ms) ===",
            flush=True,
        )


class TwelveAxisReader:
    """Non-blocking line reader and 12-axis health/torque watchdog for DogH7 USB CDC."""

    def __init__(
        self,
        fd: int,
        axis_torque_limits: Optional[Dict[str, float]] = None,
        on_block: Optional[Callable[[float, Dict[str, AxisFeedback]], None]] = None,
        torque_debounce_ms: float = 0.0,
        on_speed_warning: Optional[Callable[[float, str], None]] = None,
    ):
        self.fd = fd
        self.axis_torque_limits: Dict[str, float] = (
            dict(axis_torque_limits)
            if axis_torque_limits is not None
            else build_axis_torque_limits()
        )
        self.on_block = on_block
        self.on_speed_warning = on_speed_warning
        self._speed_warning_active = set()
        self.torque_debounce_ms = max(0.0, float(torque_debounce_ms))
        self.buffer = bytearray()
        self.latest: Dict[str, AxisFeedback] = {}
        self.latest_imu: Optional[ImuFeedback] = None
        self.last_rx_time: float = 0.0
        self._torque_over_since: Dict[str, float] = {}

    def _check_speed(self, fb: AxisFeedback) -> None:
        # Older firmware has no WARN lines. New firmware sends them before the
        # feedback block, so the same excursion has already been marked active.
        limit = MOTOR_SPEED_WARN_RAD_S[fb.axis]
        speed = abs(fb.speed_rad_s) * (3.0 if fb.axis in KNEE_AXES else 1.0)
        if not (fb.ok and fb.enabled and fb.faults == "NONE" and speed > limit):
            self._speed_warning_active.discard(fb.axis)
        elif fb.axis not in self._speed_warning_active:
            self._speed_warning_active.add(fb.axis)
            self.on_speed_warning(fb.host_time, f"WARN SPEED {fb.axis} motor_abs={speed:.3f} rad/s "
                                  f"limit={limit:.3f} rad/s tick={fb.mcu_ms} source=host")

    def poll(self, timeout_s: float) -> List[str]:
        lines: List[str] = []
        ready = select.select([self.fd], [], [], max(0.0, timeout_s))[0]
        if not ready:
            return lines
        try:
            chunk = os.read(self.fd, 8192)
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
                    "请先烧录 12 电机 Debug 或 Release 固件"
                )
            if text.startswith("ERR TORQUE"):
                raise BoardTorqueTripError(
                    f"板端返回错误：{text}（下位机已自动进入退刚度 + 纯阻尼缓降保护，请勿立即发送 SZ）"
                )
            if text.startswith("ERR "):
                raise RuntimeError(f"板端返回错误：{text}")
            if self.on_speed_warning and text.startswith("WARN SPEED "):
                fields = text.split()
                if len(fields) >= 4 and fields[2] in MOTOR_SPEED_WARN_RAD_S:
                    self._speed_warning_active.add(fields[2])
                    self.on_speed_warning(now, text + " source=stm32")
                continue
            fb = parse_feedback_line(text, now)
            if fb is not None:
                self.latest[fb.axis] = fb
                if self.on_speed_warning:
                    self._check_speed(fb)
                if fb.axis == "f" and self.on_block is not None and len(self.latest) == 12:
                    if all(self.latest[ax].mcu_ms == fb.mcu_ms for ax in AXES):
                        self.on_block(now, self.latest)
                continue
            imu_fb = parse_imu_line(text, now)
            if imu_fb is not None:
                self.latest_imu = imu_fb
        if len(self.buffer) > 16384:
            raise RuntimeError("USB 接收缓冲异常（未收到有效换行帧），请确认已烧录 12 电机固件")
        return lines

    def check_health(self, require_all_axes: bool = True, check_torque: bool = False) -> None:
        axes = AXES if require_all_axes else tuple(self.latest.keys())
        for axis in axes:
            fb = self.latest.get(axis)
            if fb is None:
                raise RuntimeError(f"未收到电机 {axis} 的反馈")
            if not fb.ok:
                raise RuntimeError(f"电机 {axis}(id={fb.display_id}) 反馈异常：{fb.raw_state}")
            if not fb.enabled:
                raise RuntimeError(f"电机 {axis}(id={fb.display_id}) 未使能 (enabled=OFF)")
            if fb.faults != "NONE":
                raise RuntimeError(f"电机 {axis}(id={fb.display_id}) 存在故障：{fb.faults}")
            limit_nm = self.axis_torque_limits.get(axis, 0.0)
            if check_torque and limit_nm > 0.0 and abs(fb.torque_nm) > limit_nm:
                now = time.monotonic()
                hard_trip = abs(fb.torque_nm) > limit_nm * 1.6
                if self.torque_debounce_ms <= 0.0:
                    raise RuntimeError(
                        f"安全保护触发：电机 {axis}(id={fb.display_id}) 扭矩 {fb.torque_nm:+.2f} Nm "
                        f"超过阈值 ±{limit_nm:.1f} Nm，立即停止！"
                    )
                since = self._torque_over_since.setdefault(axis, now)
                elapsed_ms = (now - since) * 1000.0
                required_ms = min(self.torque_debounce_ms, 25.0) if hard_trip else self.torque_debounce_ms
                if elapsed_ms >= required_ms:
                    raise RuntimeError(
                        f"安全保护触发：电机 {axis}(id={fb.display_id}) 扭矩 {fb.torque_nm:+.2f} Nm "
                        f"持续超过阈值 ±{limit_nm:.1f} Nm（≥{required_ms:.0f} ms），立即停止！"
                    )
            else:
                self._torque_over_since.pop(axis, None)


def drain_stale_usb_input(link: UsbCdcPort, settle_s: float = 0.16, quiet_exit_s: float = 0.02) -> int:
    """Drain stale MCU TX bytes and wait past the 100 ms parser timeout for any open()-echoed bytes."""
    deadline = time.monotonic() + settle_s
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
            chunk = os.read(link.fd, 8192)
        except BlockingIOError:
            continue
        if not chunk:
            raise OSError("USB 连接已断开")
        drained += len(chunk)
    return drained


def query_initial_state(
    link: UsbCdcPort,
    reader: TwelveAxisReader,
    timeout_s: float = 2.0,
) -> Dict[str, AxisFeedback]:
    drain_stale_usb_input(link)
    reader.buffer.clear()
    reader.latest.clear()
    write_all(link.fd, b"QZ")
    deadline = time.monotonic() + timeout_s
    bad = []
    while time.monotonic() < deadline:
        reader.poll(min(0.05, deadline - time.monotonic()))
        if len(reader.latest) == 12:
            reader.check_health(require_all_axes=True, check_torque=False)
            # Wait for the board's stationary check, never infer an offset on the host.
            bad = startup_position_errors(reader.latest)
            if not bad:
                return dict(reader.latest)
    if bad:
        raise RuntimeError("上电反馈越界，未发送运动指令，请检查关节姿态和零位 " + " ".join(bad))
    missing = [a for a in AXES if a not in reader.latest]
    raise TimeoutError(
        f"等待 QZ 12 轴反馈超时（缺少：{','.join(missing)}）；"
        "请检查 FDCAN1(A~F) 与 FDCAN2(a~f) 供电、接线及 12 电机固件"
    )


def send_twelve_axis_pd(
    link: UsbCdcPort,
    angles_deg: Tuple[float, ...],
    logger: Optional[StandDiagnosticsLogger] = None,
) -> str:
    cmd = format_twelve_axis_position_command(angles_deg)
    validate(cmd, single_axis=False)
    write_all(link.fd, cmd.encode("ascii"))
    if logger is not None:
        logger.log_cmd(time.monotonic(), angles_deg)
    return cmd


def format_four_leg_telemetry(latest: Dict[str, AxisFeedback]) -> str:
    chunks = []
    for name, (k_ax, p_ax, r_ax) in zip(LEG_NAMES, LEG_AXES):
        fk, fp, fr = latest[k_ax], latest[p_ax], latest[r_ax]
        chunks.append(
            f"{name}({k_ax}{p_ax}{r_ax}):{fk.angle_deg:4.1f}/{fp.angle_deg:4.1f}/{fr.angle_deg:+4.1f}°"
            f"[{fk.torque_nm:+.1f}/{fp.torque_nm:+.1f}Nm]"
        )
    return " | ".join(chunks)


def interpolate_twelve_axes(
    link: UsbCdcPort,
    reader: TwelveAxisReader,
    start_angles: Tuple[float, ...],
    target_angles: Tuple[float, ...],
    duration_s: float,
    max_speed_rad_s: float,
    rate_hz: float,
    stage_label: str,
    telemetry_interval_s: float,
    logger: Optional[StandDiagnosticsLogger] = None,
) -> None:
    """Smoothly move all 12 axes via cosine S-curve MIT PD commands."""
    if logger is not None:
        logger.set_stage(stage_label)
    max_delta_deg = max(abs(t - s) for s, t in zip(start_angles, target_angles))
    # Peak derivative of 0.5*(1 - cos(pi*u)) is pi/2 at u=0.5.
    min_time_for_speed = (math.pi * 0.5) * math.radians(max_delta_deg) / max_speed_rad_s if max_delta_deg > 1e-6 else 0.0
    eff_duration = max(duration_s, min_time_for_speed)
    dt = 1.0 / rate_hz
    steps = max(1, int(math.ceil(eff_duration * rate_hz)))

    print(
        f"[{stage_label}] 12 轴 MIT PD 平滑插值：最大角变 {max_delta_deg:.1f}°，"
        f"耗时 {eff_duration:.2f} s（{steps} 步 @ {rate_hz:.0f} Hz，限速 {max_speed_rad_s:.2f} rad/s）",
        flush=True,
    )

    t0 = time.monotonic()
    last_print = 0.0
    for step in range(1, steps + 1):
        target_time = t0 + (step - 1) * dt
        while True:
            remaining = target_time - time.monotonic()
            if remaining <= 0.0:
                break
            reader.poll(min(0.01, remaining))
            reader.check_health(require_all_axes=True, check_torque=True)

        s = cosine_smoothstep(step / steps)
        cmd_angles = tuple(
            start_angles[i] + (target_angles[i] - start_angles[i]) * s
            for i in range(12)
        )
        send_twelve_axis_pd(link, cmd_angles, logger=logger)
        reader.poll(0.0)
        reader.check_health(require_all_axes=True, check_torque=True)

        now = time.monotonic()
        if reader.last_rx_time and (now - reader.last_rx_time) > 0.5:
            raise TimeoutError(f"[{stage_label}] 超过 0.5 s 未收到板端反馈")
        if now - last_print >= telemetry_interval_s:
            print(f"  [{stage_label} {step*100/steps:4.0f}%] {format_four_leg_telemetry(reader.latest)}", flush=True)
            last_print = now


def resolve_device(device: Optional[str]) -> str:
    if device is not None:
        return device
    stm32_by_id = sorted(glob.glob("/dev/serial/by-id/usb-STMicroelectronics_*"))
    if len(stm32_by_id) == 1:
        return os.path.realpath(stm32_by_id[0])
    devices = sorted(glob.glob("/dev/ttyACM*"))
    if len(devices) != 1:
        raise ValueError(f"未找到唯一 /dev/ttyACM* 设备（当前：{devices or '无'}），请使用 --device 指定")
    return devices[0]


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="DogH7 四条腿（12 电机双 FDCAN）MIT 纯 PD 角度站立测试程序"
    )
    parser.add_argument("--device", help="USB CDC 设备，如 /dev/ttyACM0；默认自动匹配唯一端口")
    parser.add_argument("--dry-run", action="store_true", help="仅计算并校验 12 轴站立角度与指令格式，不连接硬件")
    parser.add_argument("--legs", default="all", help="参与站立的腿：all(默认四腿)/right(仅右腿FR+RR)/left(仅左腿FL+RL)/front/rear 或 FL,FR,RL,RR 组合；未选中的腿保持初始角度")
    parser.add_argument("--stand-z-mm", type=float, default=-285.0, help="目标站立足端 Z 高度 mm（相对髋轴向下为负，默认 %(default)g mm）")
    parser.add_argument("--front-x-mm", type=float, default=0.0, help="前腿足端 X 偏移 mm（默认 0 mm，位于髋俯仰轴正下方）")
    parser.add_argument("--rear-x-mm", type=float, default=0.0, help="后腿足端 X 偏移 mm（默认 0 mm，位于髋俯仰轴正下方）")
    parser.add_argument("--roll-deg", type=float, default=0.0, help="四条腿髋侧摆目标角（默认 0.0°）")
    parser.add_argument("--angles", help="可选：直接指定 URDF 原生角度 膝(q3),大腿(q2),侧摆(q1)（度），如 10.3,-42.8,0（覆盖 IK 计算）")
    parser.add_argument("--knee-zero-urdf-deg", type=float, default=65.0, help="兼容参数（下位机已内置膝关节 +65° 偏置并直接收发 URDF 角度）")
    parser.add_argument("--stand-time", type=float, default=3.0, help="平滑起身所用最少秒数（默认 3.0 s）")
    parser.add_argument("--max-speed", type=float, default=0.35, help="起身/下蹲过程最大关节角速度 rad/s（默认 0.35）")
    parser.add_argument("--rate", type=float, default=100.0, help="MIT PD 指令发送频率 Hz（默认 100 Hz）")
    parser.add_argument("--hold-s", type=float, default=0.0, help="站稳后保持秒数；0 表示持续站立直到 Ctrl+C（默认 0）")
    parser.add_argument("--squat-cycles", type=int, default=0, help="可选：站稳后执行 N 次四腿同步下蹲-起身测试（默认 0，仅站立）")
    parser.add_argument("--crouch-z-mm", type=float, default=-195.0, help="--squat-cycles 下蹲最低足端 Z 高度 mm（默认 -195 mm）")
    parser.add_argument("--squat-period", type=float, default=4.0, help="--squat-cycles 单次蹲起周期秒数（默认 4.0 s）")
    parser.add_argument("--margin-deg", type=float, default=2.0, help="软件限位内缩安全余量（默认 2.0°）")
    parser.add_argument("--knee-max-torque-nm", type=float, default=DEFAULT_KNEE_MAX_TORQUE_NM, help="统一覆盖四膝阈值（默认 %(default).1f Nm，0 关闭上位机检查）")
    parser.add_argument("--other-max-torque-nm", type=float, default=DEFAULT_OTHER_MAX_TORQUE_NM, help="其余电机 B/C/E/F/b/c/e/f 过载保护阈值 Nm（0 表示关闭上位机检查，默认 %(default).1f Nm）")
    parser.add_argument("--max-torque-nm", type=float, default=None, help=f"可选：统一覆盖全部 12 电机上位机过载阈值 Nm")
    parser.add_argument("--telemetry-interval", type=float, default=0.5, help="终端打印四腿状态间隔秒数（默认 0.5 s）")
    parser.add_argument("--log-csv", metavar="CSV_PATH", help="可选：保存 12 电机诊断 CSV 日志")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if not (math.isfinite(args.stand_time) and args.stand_time >= 0.1):
        parser.error("--stand-time 必须 ≥ 0.1 s")
    if not (math.isfinite(args.max_speed) and 0.05 <= args.max_speed <= 1.0):
        parser.error("--max-speed 必须在 [0.05, 1.0] rad/s 范围内")
    if not (math.isfinite(args.rate) and 10.0 <= args.rate <= 200.0):
        parser.error("--rate 必须在 [10, 200] Hz 范围内")
    if not (math.isfinite(args.hold_s) and args.hold_s >= 0.0):
        parser.error("--hold-s 必须为非负数")
    if args.squat_cycles < 0:
        parser.error("--squat-cycles 必须为非负整数")
    if not (math.isfinite(args.squat_period) and args.squat_period >= 1.0):
        parser.error("--squat-period 必须 ≥ 1.0 s")
    if not (math.isfinite(args.knee_max_torque_nm) and args.knee_max_torque_nm >= 0.0):
        parser.error("--knee-max-torque-nm 必须为非负数")
    if not (math.isfinite(args.other_max_torque_nm) and args.other_max_torque_nm >= 0.0):
        parser.error("--other-max-torque-nm 必须为非负数")
    if args.max_torque_nm is not None and not (math.isfinite(args.max_torque_nm) and args.max_torque_nm >= 0.0):
        parser.error("--max-torque-nm 必须为非负数")

    if args.max_torque_nm is not None:
        knee_limit_nm = args.max_torque_nm
        other_limit_nm = args.max_torque_nm
    else:
        knee_limit_nm = args.knee_max_torque_nm
        other_limit_nm = args.other_max_torque_nm
    axis_torque_limits = build_axis_torque_limits(knee_limit_nm, other_limit_nm)

    geom = RightRearLegGeometry(knee_zero_urdf_deg=args.knee_zero_urdf_deg)

    try:
        active_legs = parse_active_legs(args.legs)
        if args.angles is not None:
            stand_angles = parse_direct_leg_triplet(args.angles, margin_deg=args.margin_deg)
            pose_desc = f"直接角度 ({args.angles})"
        else:
            stand_angles = compute_four_leg_angles(
                stand_z_m=args.stand_z_mm / 1000.0,
                front_x_m=args.front_x_mm / 1000.0,
                rear_x_m=args.rear_x_mm / 1000.0,
                roll_deg=args.roll_deg,
                geom=geom,
                margin_deg=args.margin_deg,
            )
            pose_desc = (
                f"IK 站高 z={args.stand_z_mm:.0f} mm "
                f"(前x={args.front_x_mm:+.0f}, 后x={args.rear_x_mm:+.0f}, 侧摆={args.roll_deg:+.1f}°)"
            )
        crouch_angles: Optional[Tuple[float, ...]] = None
        if args.squat_cycles > 0:
            crouch_angles = compute_four_leg_angles(
                stand_z_m=args.crouch_z_mm / 1000.0,
                front_x_m=args.front_x_mm / 1000.0,
                rear_x_m=args.rear_x_mm / 1000.0,
                roll_deg=args.roll_deg,
                geom=geom,
                margin_deg=args.margin_deg,
            )
    except ValueError as err:
        print(f"站立姿态校验失败：{err}", file=sys.stderr)
        return 2

    preview_angles = mask_inactive_legs(stand_angles, (0.0,) * 12, active_legs)
    stand_cmd = format_twelve_axis_position_command(preview_angles)
    validate(stand_cmd, single_axis=False)

    print("=== DogH7 四条腿（12 电机）MIT 纯 PD 站立控制 ===")
    print(f"目标姿态: {pose_desc} | 运动腿: {','.join(active_legs)}")
    for name, cn, axes, idx in zip(LEG_NAMES, LEG_CN_NAMES, LEG_AXES, (0, 3, 6, 9)):
        if name in active_legs:
            print(
                f"  {name} {cn} ({''.join(axes)}): "
                f"膝={stand_angles[idx]:5.2f}°, 大腿={stand_angles[idx+1]:5.2f}°, 侧摆={stand_angles[idx+2]:+5.2f}°"
            )
        else:
            print(f"  {name} {cn} ({''.join(axes)}): 保持初始角度（不运动）")
    if crouch_angles is not None:
        print(
            f"同步蹲起测试: {args.squat_cycles} 次，低点 z={args.crouch_z_mm:.0f} mm "
            f"(膝={crouch_angles[0]:.2f}°, 大腿={crouch_angles[1]:.2f}°)，周期 {args.squat_period:.1f} s"
        )
    print(f"扭矩保护阈值: A/D/a/d ≤ {knee_limit_nm:.1f} Nm | 大腿 ≤ {axis_torque_limits['B']:.1f} Nm | 髋 ≤ {other_limit_nm:.1f} Nm")
    print(f"12 轴 MIT PD 指令预览 ({len(stand_cmd)} B): {stand_cmd}")

    if args.dry_run:
        return 0

    try:
        device = resolve_device(args.device)
    except ValueError as err:
        print(str(err), file=sys.stderr)
        return 2

    link = UsbCdcPort(device)
    logger = StandDiagnosticsLogger() if args.log_csv else None
    reader = TwelveAxisReader(
        link.fd,
        axis_torque_limits=axis_torque_limits,
        on_block=logger.log_fb_block if logger else None,
    )
    motion_started = False
    board_torque_tripped = False
    try:
        print(f"\n已打开 USB CDC: {device}，正在查询 QZ 检查全部 12 台电机...", flush=True)
        initial = query_initial_state(link, reader)
        for name, cn, axes in zip(LEG_NAMES, LEG_CN_NAMES, LEG_AXES):
            parts = [
                f"{ax}(id={initial[ax].display_id})={initial[ax].angle_deg:+6.2f}°({initial[ax].torque_nm:+.2f}Nm,{initial[ax].temp_c}C)"
                for ax in axes
            ]
            print(f"  初始 {name} {cn}: " + " | ".join(parts), flush=True)

        start_angles = tuple(
            clamp(initial[ax].angle_deg, low, high)
            for ax, (low, high) in zip(AXES, POSITION_LIMITS)
        )
        effective_stand = mask_inactive_legs(stand_angles, start_angles, active_legs)
        effective_crouch = (
            mask_inactive_legs(crouch_angles, start_angles, active_legs)
            if crouch_angles is not None
            else None
        )
        motion_started = True
        interpolate_twelve_axes(
            link=link,
            reader=reader,
            start_angles=start_angles,
            target_angles=effective_stand,
            duration_s=args.stand_time,
            max_speed_rad_s=args.max_speed,
            rate_hz=args.rate,
            stage_label="stand_up",
            telemetry_interval_s=args.telemetry_interval,
            logger=logger,
        )
        print("[站立] 目标腿已到达站立姿态！", flush=True)

        if effective_crouch is not None and args.squat_cycles > 0:
            half_period = 0.5 * args.squat_period
            for cyc in range(1, args.squat_cycles + 1):
                interpolate_twelve_axes(
                    link=link,
                    reader=reader,
                    start_angles=effective_stand,
                    target_angles=effective_crouch,
                    duration_s=half_period,
                    max_speed_rad_s=args.max_speed,
                    rate_hz=args.rate,
                    stage_label=f"squat_{cyc}_down",
                    telemetry_interval_s=args.telemetry_interval,
                    logger=logger,
                )
                interpolate_twelve_axes(
                    link=link,
                    reader=reader,
                    start_angles=effective_crouch,
                    target_angles=effective_stand,
                    duration_s=half_period,
                    max_speed_rad_s=args.max_speed,
                    rate_hz=args.rate,
                    stage_label=f"squat_{cyc}_up",
                    telemetry_interval_s=args.telemetry_interval,
                    logger=logger,
                )

        if logger is not None:
            logger.set_stage("hold")
        hold_desc = "持续保持（按 Ctrl+C 发送 SZ 停止）" if args.hold_s == 0.0 else f"保持 {args.hold_s:.1f} s"
        print(f"[保持] 四腿站立{hold_desc}...", flush=True)
        hold_start = time.monotonic()
        hold_end = None if args.hold_s == 0.0 else (hold_start + args.hold_s)
        last_print = 0.0
        while hold_end is None or time.monotonic() < hold_end:
            wait = 0.02 if hold_end is None else min(0.02, max(0.0, hold_end - time.monotonic()))
            reader.poll(wait)
            reader.check_health(require_all_axes=True, check_torque=True)
            now = time.monotonic()
            if reader.last_rx_time and (now - reader.last_rx_time) > 0.5:
                raise TimeoutError("站立保持期间超过 0.5 s 未收到板端反馈")
            if now - last_print >= args.telemetry_interval:
                print(
                    f"  [HOLD {now - hold_start:5.1f}s] {format_four_leg_telemetry(reader.latest)}",
                    flush=True,
                )
                last_print = now

        print("[完成] 四腿站立测试结束。", flush=True)
        return 0
    except BoardTorqueTripError as err:
        board_torque_tripped = True
        print(f"\n{err}", file=sys.stderr, flush=True)
        return 1
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，正在发送 SZ 保持当前位置并退出...", file=sys.stderr)
        return 130
    finally:
        if motion_started and not board_torque_tripped:
            prev_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
            try:
                write_all(link.fd, b"\nSZ")
                print("已发送 SZ，全部 12 轴停止轨迹并保持当前位置（未失能）。", flush=True)
            except (OSError, TimeoutError) as err:
                print(f"发送 SZ 失败：{err}；请立即检查硬件状态！", file=sys.stderr)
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
