#!/usr/bin/env python3
"""Real-hardware omnidirectional trot gait controller with real-time IMU fusion for DogH7.

Pure Python standard library only. Runs OmniGaitController on the host PC (without
putting gait planning into the MCU) and streams 12-axis MIT PD angle commands over
USB CDC at 100 Hz while fusing live roll/pitch/yaw/gyro feedback printed by the
STM32H743 WIT-IMU driver (DOGH7_IMU_ENABLE_LOG=1U).

Usage examples:
  # 1) Offline check (no USB required):
  ./scripts/run_dog_omni.sh --demo --dry-run

  # 2) Interactive control (stands up smoothly -> auto-tares IMU -> holds standing):
  #    Press 'i' to toggle IMU stabilization ON/OFF, '0' to re-tare IMU,
  #    'w/s/a/d/q/e/t/m' to walk, Space/x to stop, Esc/Ctrl+C to send SZ.
  ./scripts/run_dog_omni.sh

  # 3) Automatic omni showcase with IMU fusion (stands up, waits for Enter):
  ./scripts/run_dog_omni.sh --demo --wait-enter

  # 4) Pure open-loop mode (disable IMU fusion):
  ./scripts/run_dog_omni.sh --no-imu
"""
import argparse
import math
import os
import select
import signal
import sys
import termios
import time
import tty
from typing import Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from omni_gait_controller import (
    LEG_ORDER,
    BACKWARD_M_S,
    WALK_X_M_S,
    WALK_Y_M_S,
    TURN_RAD_S,
    TileController,
    ImuState,
    OmniGaitConfig,
    OmniGaitController,
    OmniVelocityCmd,
)
from omni_log import OmniLogger
from usb_cdc import UsbCdcPort
from usb_dog_stand import (
    MOTOR_SPEED_WARN_RAD_S,
    DEFAULT_OTHER_MAX_TORQUE_NM,
    DEFAULT_KNEE_MAX_TORQUE_NM,
    DEFAULT_THIGH_MAX_TORQUE_NM,
    LEG_AXES,
    LEG_CN_NAMES,
    LEG_NAMES,
    BoardTorqueTripError,
    ImuFeedback,
    TwelveAxisReader,
    build_axis_torque_limits,
    clamp,
    format_four_leg_telemetry,
    interpolate_twelve_axes,
    query_initial_state,
    resolve_device,
    send_twelve_axis_pd,
    validate_twelve_angles,
)
from usb_motor import AXES, POSITION_LIMITS, write_all


SUSPENDED_DEMO_TIMELINE: Tuple[Tuple[float, str, OmniVelocityCmd, bool], ...] = (
    (3.0, "原地踏步 (检查对角相位 FL+RR vs FR+RL)", OmniVelocityCmd(0.0, 0.0, 0.0), True),
    (3.5, f"前进 +X (vx=+{WALK_X_M_S:.3f} m/s)", OmniVelocityCmd(WALK_X_M_S, 0.0, 0.0), False),
    (3.5, f"左横移 +Y (vy=+{WALK_Y_M_S:.3f} m/s)", OmniVelocityCmd(0.0, WALK_Y_M_S, 0.0), False),
    (3.5, f"右横移 -Y (vy=-{WALK_Y_M_S:.3f} m/s)", OmniVelocityCmd(0.0, -WALK_Y_M_S, 0.0), False),
    (3.5, f"原地左转 +Yaw (wz=+{TURN_RAD_S:.2f} rad/s)", OmniVelocityCmd(0.0, 0.0, TURN_RAD_S), False),
    (3.5, "斜向 + 转弯 (vx=+0.13, vy=+0.08, wz=-0.25)", OmniVelocityCmd(0.13, 0.08, -0.25), False),
    (3.5, f"后退 -X (vx={BACKWARD_M_S:+.2f} m/s)", OmniVelocityCmd(BACKWARD_M_S, 0.0, 0.0), False),
    (2.0, "收步回站姿", OmniVelocityCmd(0.0, 0.0, 0.0), False),
)


def _wrap_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def joint_dict_to_twelve_tuple(joint_deg: Dict[str, Tuple[float, float, float]]) -> Tuple[float, ...]:
    """Flatten OmniGaitController dict (FL, FR, RL, RR) -> 12-axis tuple (A..F, a..f)."""
    out: List[float] = []
    for leg in LEG_ORDER:
        k, p, r = joint_deg[leg]
        out.extend((k, p, r))
    return tuple(out)


def sample_suspended_demo(elapsed_s: float) -> Tuple[str, OmniVelocityCmd, bool]:
    acc = 0.0
    for dur, label, cmd, always_trot in SUSPENDED_DEMO_TIMELINE:
        acc += dur
        if elapsed_s < acc:
            return label, cmd, always_trot
    _, label, cmd, always_trot = SUSPENDED_DEMO_TIMELINE[-1]
    return label, cmd, always_trot


def build_omni_config(args: argparse.Namespace) -> OmniGaitConfig:
    low_friction = args.slick_floor or args.low_friction or args.support_low_friction or args.previous_low_friction or args.legacy_low_friction
    height = args.step_height if args.step_height is not None else OmniGaitConfig.default_step_height(low_friction)
    return OmniGaitConfig(
        stand_height_m=args.stand_height,
        walk_height_m=args.walk_height,
        rear_height_offset_m=args.rear_height_offset_mm / 1000.0,
        stand_x_offset_m=args.stand_x_offset,
        trot_period_s=args.trot_period,
        duty_factor=args.duty_factor,
        step_height_m=height,
        low_friction=low_friction,
        directional_compensation=not args.legacy_low_friction,
        support_compensation=not args.previous_low_friction,
        startup_compensation=not args.support_low_friction,
        slick_floor=args.slick_floor,
        stance_sink_m=args.stance_sink,
        trot_vx_trim_m_s=args.vx_trim,
        imu_enabled=args.imu,
        roll_kp=args.roll_kp,
        roll_kd=args.roll_kd,
        pitch_kp=args.pitch_kp,
        pitch_kd=args.pitch_kd,
        yaw_kp=args.yaw_kp,
        yaw_kd=args.yaw_kd,
        imu_lpf_hz=args.imu_lpf_hz,
        max_attitude_dz_m=args.max_attitude_dz_mm / 1000.0,
    )


def build_controller(cfg: OmniGaitConfig) -> OmniGaitController:
    return TileController(cfg) if cfg.slick_floor else OmniGaitController(cfg)


def build_tared_imu_state(
    imu_fb: Optional[ImuFeedback],
    now: float,
    bias_deg: Tuple[float, float, float],
    imu_timeout_ms: float,
    max_tilt_deg: float,
    require_imu: bool,
) -> ImuState:
    """Convert raw MCU ImuFeedback into tared right-hand Z-up ImuState with safety checks."""
    if not require_imu:
        if imu_fb is not None and imu_fb.ok:
            r_deg = _wrap_deg(imu_fb.roll_deg - bias_deg[0])
            p_deg = _wrap_deg(imu_fb.pitch_deg - bias_deg[1])
            y_deg = _wrap_deg(imu_fb.yaw_deg - bias_deg[2])
            return ImuState(
                roll_rad=math.radians(r_deg),
                pitch_rad=math.radians(p_deg),
                yaw_rad=math.radians(y_deg),
                gyro_x_rad_s=imu_fb.gyro_x_rad_s,
                gyro_y_rad_s=imu_fb.gyro_y_rad_s,
                gyro_z_rad_s=imu_fb.gyro_z_rad_s,
            )
        return ImuState()

    if imu_fb is None:
        raise RuntimeError(
            "未检测到下位机 IMU 串口数据！请确认固件已开启 DOGH7_IMU_ENABLE_LOG=1U 并重新烧录，"
            "或添加 --no-imu 以纯开环模式运行。"
        )
    if not imu_fb.ok:
        raise RuntimeError(f"IMU 数据异常：{imu_fb.raw_state}")
    rx_age_ms = (now - imu_fb.host_time) * 1000.0
    if rx_age_ms > imu_timeout_ms or imu_fb.age_ms > imu_timeout_ms:
        raise TimeoutError(
            f"IMU 数据超时（主机距上次接收 {rx_age_ms:.0f} ms，板端 age={imu_fb.age_ms} ms，阈值 {imu_timeout_ms:.0f} ms）"
        )

    r_deg = _wrap_deg(imu_fb.roll_deg - bias_deg[0])
    p_deg = _wrap_deg(imu_fb.pitch_deg - bias_deg[1])
    y_deg = _wrap_deg(imu_fb.yaw_deg - bias_deg[2])
    if max_tilt_deg > 0.0 and (abs(r_deg) > max_tilt_deg or abs(p_deg) > max_tilt_deg):
        raise RuntimeError(
            f"IMU 倾角安全保护触发：roll={r_deg:+.1f}°, pitch={p_deg:+.1f}° 超过阈值 ±{max_tilt_deg:.0f}°！"
        )

    return ImuState(
        roll_rad=math.radians(r_deg),
        pitch_rad=math.radians(p_deg),
        yaw_rad=math.radians(y_deg),
        gyro_x_rad_s=imu_fb.gyro_x_rad_s,
        gyro_y_rad_s=imu_fb.gyro_y_rad_s,
        gyro_z_rad_s=imu_fb.gyro_z_rad_s,
    )


def validate_open_loop_trajectory(
    ctrl: OmniGaitController,
    rate_hz: float,
    demo: bool,
    fixed_cmd: OmniVelocityCmd,
    always_trot: bool,
    duration_s: float,
    margin_deg: float,
) -> Tuple[Tuple[float, ...], Tuple[float, ...], float, str]:
    """Simulate joint trajectory offline to verify all angles stay inside limits."""
    ctrl.reset()
    dt = 1.0 / rate_hz
    total_s = sum(seg[0] for seg in SUSPENDED_DEMO_TIMELINE) if demo else max(duration_s, ctrl.cfg.trot_period_s * 2.0)
    steps = max(1, int(math.ceil(total_s * rate_hz)))

    mins = [1e9] * 12
    maxs = [-1e9] * 12
    max_vel_rad_s = 0.0
    prev: Optional[Tuple[float, ...]] = None
    sample_frame = ""
    zero_imu = ImuState()

    for idx in range(steps):
        if demo:
            _, cmd, seg_trot = sample_suspended_demo(idx * dt)
        else:
            cmd, seg_trot = fixed_cmd, always_trot
        out = ctrl.step(dt, cmd, zero_imu, always_trot=seg_trot)
        angles = validate_twelve_angles(joint_dict_to_twelve_tuple(out.joint_deg), margin_deg=margin_deg)
        for j in range(12):
            mins[j] = min(mins[j], angles[j])
            maxs[j] = max(maxs[j], angles[j])
            if prev is not None:
                v = abs(math.radians(angles[j] - prev[j])) / dt
                max_vel_rad_s = max(max_vel_rad_s, v)
        if idx == steps // 4:
            sample_frame = ctrl.format_usb_mit_frame(out.joint_deg)
        prev = angles

    ctrl.reset()
    return tuple(mins), tuple(maxs), max_vel_rad_s, sample_frame


class _TerminalKeyReader:
    """Non-blocking terminal single-key reader (supports arrows & WASD/QE/Space/Esc)."""

    def __init__(self) -> None:
        self._fd = sys.stdin.fileno() if sys.stdin.isatty() else -1
        self._old_attrs = None

    def __enter__(self) -> "_TerminalKeyReader":
        if self._fd >= 0:
            self._old_attrs = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
        return self

    def __exit__(self, *_exc) -> None:
        if self._fd >= 0 and self._old_attrs is not None:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_attrs)
            self._old_attrs = None

    def read_key(self) -> Optional[str]:
        if self._fd < 0:
            return None
        if not select.select([self._fd], [], [], 0.0)[0]:
            return None
        ch = os.read(self._fd, 1)
        if not ch:
            return None
        if ch == b"\x1b":
            if select.select([self._fd], [], [], 0.005)[0]:
                ch2 = os.read(self._fd, 1)
                if ch2 == b"[" and select.select([self._fd], [], [], 0.005)[0]:
                    ch3 = os.read(self._fd, 1)
                    arrow_map = {b"A": "UP", b"B": "DOWN", b"C": "RIGHT", b"D": "LEFT"}
                    return arrow_map.get(ch3, "ESC")
            return "ESC"
        return ch.decode("ascii", errors="ignore").lower()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="DogH7 全向步态控制程序（上位机融合实时 IMU 姿态闭环，12 轴 MIT PD @ 100 Hz）"
    )
    p.add_argument("--device", help="USB CDC 设备，如 /dev/ttyACM0；默认自动匹配 STM32 端口")
    p.add_argument("--dry-run", action="store_true", help="离线校验全向轨迹与 12 轴角度限位，不连接硬件")
    p.add_argument("--demo", action="store_true", help="自动依次演示原地踏步/前进/左移/右移/原地左转/斜走/后退/停稳")
    p.add_argument("--interactive", action="store_true", help="终端键盘交互控制（未指定 --demo 或速度时默认启用）")
    p.add_argument("--imu", dest="imu", action="store_true", default=True, help="启用上位机 IMU 姿态闭环融合（默认开启）")
    p.add_argument("--no-imu", dest="imu", action="store_false", help="关闭 IMU 姿态闭环，以纯开环步态运行")
    p.add_argument("--no-imu-tare", action="store_true", help="关闭站稳自动扣除 IMU 静态安装零偏")
    defaults = OmniGaitConfig.usb_defaults()
    p.add_argument("--roll-kp", type=float, default=defaults.roll_kp, help="IMU Roll 比例调平增益（默认 0.35，温和防振荡）")
    p.add_argument("--roll-kd", type=float, default=defaults.roll_kd, help="IMU Roll 角速度阻尼增益（默认 0.04）")
    p.add_argument("--pitch-kp", type=float, default=defaults.pitch_kp, help="IMU Pitch 比例调平增益（默认 0.35）")
    p.add_argument("--pitch-kd", type=float, default=defaults.pitch_kd, help="IMU Pitch 角速度阻尼增益（默认 0.04）")
    p.add_argument("--yaw-kp", type=float, default=defaults.yaw_kp, help="IMU Yaw 航向保持比例增益（默认 0.50）")
    p.add_argument("--yaw-kd", type=float, default=defaults.yaw_kd, help="IMU Yaw 角速度阻尼增益（默认 0.08）")
    p.add_argument("--imu-lpf-hz", type=float, default=defaults.imu_lpf_hz, help="IMU 姿态调平低通滤波截止频率 Hz（默认 12.0）")
    p.add_argument("--max-attitude-dz-mm", type=float, default=defaults.max_attitude_dz_m * 1000, help="IMU 单腿高度调平最大幅值 mm（默认 30 mm）")
    p.add_argument("--max-tilt-deg", type=float, default=35.0, help="IMU 倾角安全保护上限 deg（超过立即停机，默认 35°）")
    p.add_argument("--imu-timeout-ms", type=float, default=250.0, help="IMU 数据超时保护阈值 ms（默认 250 ms）")
    p.add_argument("--vx", type=float, default=0.0, help=f"固定前进速度 m/s（+X 向前，键盘前进 {WALK_X_M_S:.3f}）")
    p.add_argument("--vy", type=float, default=0.0, help=f"固定横移速度 m/s（+Y 向左，键盘横移 {WALK_Y_M_S:.3f}）")
    p.add_argument("--wz", type=float, default=0.0, help=f"固定转向角速度 rad/s（+Z 左转，键盘转向 {TURN_RAD_S:.2f}）")
    p.add_argument("--vx-trim", type=float, default=defaults.trot_vx_trim_m_s, help="全膝后弯步态 X 方向微调补偿 m/s（悬空 0.0，落地可设 0.015）")
    p.add_argument("--always-trot", action="store_true", help="零速度时保持原地踏步")
    p.add_argument("--duration", type=float, default=6.0, help="固定速度模式运行秒数（默认 6.0 s）")
    p.add_argument("--stand-height", type=float, default=0.245, help="前腿标称站高 m（默认 %(default).3f）")
    p.add_argument("--walk-height", type=float, default=0.245, help="行走时前后腿中较高一对的标称高度 m（默认 %(default).3f）")
    p.add_argument("--rear-height-offset-mm", type=float, default=0.0, help="后腿比前腿增加的标称站高 mm（默认 %(default)g，0 为等高）")
    p.add_argument("--stand-x-offset", type=float, default=OmniGaitConfig.stand_x_offset_m, help="足端 X 中心偏移 m（默认 %(default).3f）")
    profiles = p.add_mutually_exclusive_group()
    profiles.add_argument("--slick-floor", action="store_true", help="低抓地力地面，前进和左移采用短抬脚及延长支撑，IMU 开启时加入后退及左移调平")
    profiles.add_argument("--low-friction", action="store_true", help="启用低摩擦模式，优化前进和左移")
    profiles.add_argument("--support-low-friction", action="store_true", help="使用上一版支撑补偿模式")
    profiles.add_argument("--previous-low-friction", action="store_true", help="使用上一版方向优化模式")
    profiles.add_argument("--legacy-low-friction", action="store_true", help="使用初版低摩擦模式")
    p.add_argument("--step-height", type=float, default=None, help="抬脚高度 m（常规 0.028，低摩擦 0.026）")
    p.add_argument("--stance-sink", type=float, default=0.000, help="支撑腿中段主动下压预载 m（抵消双腿支撑下沉，悬空 0.0，落地建议 0.012）")
    p.add_argument("--trot-period", type=float, default=OmniGaitConfig.trot_period_s, help="步态周期 s（默认 %(default).2f）")
    p.add_argument("--duty-factor", type=float, default=OmniGaitConfig.duty_factor, help="支撑相占比（默认 %(default).2f）")
    p.add_argument("--stand-time", type=float, default=3.0, help="平滑进入标称站姿的最少时间 s（默认 3.0）")
    p.add_argument("--stand-hold", type=float, default=2.0, help="到达站姿后静止保持与 IMU 零偏标定秒数 s（默认 2.0）")
    p.add_argument("--wait-enter", action="store_true", help="到达站姿后持续保持站立并等待按回车确认再开走")
    p.add_argument("--max-stand-speed", type=float, default=0.25, help="进入站姿阶段最大角速度 rad/s（默认 0.25）")
    p.add_argument("--rate", type=float, default=100.0, help="MIT PD 控制指令发送频率 Hz（默认 100 Hz）")
    p.add_argument("--margin-deg", type=float, default=1.0, help="软件限位内缩安全裕度 deg（默认 1.0°）")
    p.add_argument("--knee-max-torque-nm", type=float, default=DEFAULT_KNEE_MAX_TORQUE_NM, help="统一覆盖四膝阈值（默认 %(default).1f Nm）")
    p.add_argument("--thigh-max-torque-nm", type=float, default=DEFAULT_THIGH_MAX_TORQUE_NM, help="大腿 B/E/b/e 扭矩保护阈值 Nm（默认 %(default).1f）")
    p.add_argument("--other-max-torque-nm", type=float, default=DEFAULT_OTHER_MAX_TORQUE_NM, help="髋侧摆 C/F/c/f 扭矩保护阈值 Nm（默认 %(default).1f）")
    p.add_argument("--torque-debounce-ms", type=float, default=80.0, help="上位机兜底扭矩去抖 ms（略大于下位机 60 ms，让下位机先执行平滑缓降）")
    p.add_argument("--telemetry-interval", type=float, default=0.5, help="终端遥测打印间隔 s（默认 0.5）")
    logging = p.add_mutually_exclusive_group()
    logging.add_argument("--log-csv", help="指定新的 CSV 文件，默认自动保存至 logs/omni_时间.csv")
    logging.add_argument("--no-log", action="store_true", help="本次关闭自动日志")
    return p


def _format_imu_telemetry(imu_state: ImuState, enabled: bool) -> str:
    tag = "ON" if enabled else "OFF"
    return (
        f"IMU({tag}) R={math.degrees(imu_state.roll_rad):+5.1f}° "
        f"P={math.degrees(imu_state.pitch_rad):+5.1f}° "
        f"Y={math.degrees(imu_state.yaw_rad):+5.1f}°"
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if not math.isfinite(args.walk_height) or not 0.15 <= args.walk_height <= 0.35:
        print("参数错误：行走高度必须在 0.15 到 0.35 m 之间", file=sys.stderr)
        return 2
    if not math.isfinite(args.rear_height_offset_mm):
        print("参数错误：后腿站高偏移必须是有限数值", file=sys.stderr)
        return 2
    cfg = build_omni_config(args)
    args.step_height = cfg.step_height_m
    if args.rate <= 0.0 or args.trot_period <= 0.1 or not math.isfinite(cfg.step_height_m) or cfg.step_height_m <= 0.0:
        print("参数错误：rate / trot_period / step_height 必须为正数", file=sys.stderr)
        return 2

    has_fixed_vel = (abs(args.vx) > 1e-6) or (abs(args.vy) > 1e-6) or (abs(args.wz) > 1e-6) or args.always_trot
    interactive_mode = args.interactive or (not args.demo and not has_fixed_vel)
    fixed_cmd = OmniVelocityCmd(args.vx, args.vy, args.wz)

    if not (math.isfinite(args.knee_max_torque_nm) and args.knee_max_torque_nm >= 0):
        print("膝关节扭矩阈值必须是有限非负数", file=sys.stderr)
        return 2
    axis_torque_limits = build_axis_torque_limits(
        args.knee_max_torque_nm,
        args.other_max_torque_nm,
        thigh_max_torque_nm=args.thigh_max_torque_nm,
    )
    try:
        ctrl = build_controller(cfg)
        stand_angles = validate_twelve_angles(
            joint_dict_to_twelve_tuple(ctrl.nominal_stance_angles_deg()),
            margin_deg=args.margin_deg,
        )
        # The stand-up ramp sends these targets before step() applies the reach limit.
        knee_floor = POSITION_LIMITS[0][0] + cfg.knee_reserve_deg
        for axis, knee in zip(AXES[::3], stand_angles[::3]):
            if knee < knee_floor - 1e-6:
                raise ValueError(
                    f"静站膝关节 {axis} 目标 {knee:.2f}° 低于规划下限 {knee_floor:g}°，"
                    "请降低站高或减小后腿高度偏移"
                )
        mins, maxs, peak_vel, sample_frame = validate_open_loop_trajectory(
            ctrl=ctrl,
            rate_hz=args.rate,
            demo=args.demo or interactive_mode,
            fixed_cmd=fixed_cmd,
            always_trot=args.always_trot,
            duration_s=args.duration,
            margin_deg=args.margin_deg,
        )
    except ValueError as err:
        print(f"轨迹校验失败：{err}", file=sys.stderr)
        return 2

    mode_str = "自动全向演示 (--demo)" if args.demo else ("终端键盘交互遥控" if interactive_mode else f"固定全向指令 (vx={args.vx:+.3f}, vy={args.vy:+.2f}, wz={args.wz:+.2f}, {args.duration:.1f}s)")
    imu_desc = (
        f"开启 (R/P kp={cfg.roll_kp:.2f}/{cfg.pitch_kp:.2f}, kd={cfg.roll_kd * cfg.attitude_rate_scale:.3f}/{cfg.pitch_kd * cfg.attitude_rate_scale:.3f}, "
        f"yaw_kp={cfg.yaw_kp:.2f}, LPF={cfg.imu_lpf_hz:.0f}Hz, 限幅±{args.max_attitude_dz_mm:.0f}mm)"
        if args.imu
        else "关闭（纯开环步态）"
    )
    print("=" * 74)
    print("DogH7 上位机全向步态控制（IMU 融合版，步态算法运行在上位机）")
    print(f"  运行模式: {mode_str}")
    print(f"  IMU 闭环: {imu_desc}")
    if cfg.low_friction:
        profile = "起步与支撑优化"
        if args.slick_floor:
            profile = "低抓地力地面"
        elif args.legacy_low_friction:
            profile = "初版"
        elif args.previous_low_friction:
            profile = "方向优化"
        elif args.support_low_friction:
            profile = "支撑补偿"
        print(f"  低摩擦模式已启用，{profile}")
        if isinstance(ctrl, TileController) and cfg.imu_enabled:
            back_duty = ctrl.back.duty if cfg.duty_factor == OmniGaitConfig.duty_factor else cfg.duty_factor
            left_duty = ctrl.left.duty if cfg.duty_factor == OmniGaitConfig.duty_factor else cfg.duty_factor
            print(f"  瓷砖调平已开启，满速支撑相 前进 {cfg.duty_factor + .04:.1%} | "
                  f"后退 {back_duty:.1%} | 左移 {left_duty + .055:.1%}")
        elif cfg.directional_compensation and cfg.support_compensation:
            left_extra = 5.5 if cfg.slick_floor else (4 if cfg.startup_compensation else 3)
            forward_extra = 4 if cfg.slick_floor else 2.5
            print(f"  前进支撑相增加 {forward_extra} 个百分点，左移增加 {left_extra} 个百分点")
    print(
        f"  步态参数: 周期 T={cfg.trot_period_s:.2f}s | 抬脚 h={cfg.step_height_m*1000:.0f}mm | "
        f"支撑预压={cfg.stance_sink_m*1000:.0f}mm | 前/后站高={cfg.stand_height_m*1000:g}/{(cfg.stand_height_m+cfg.rear_height_offset_m)*1000:g}mm | "
        f"占空比={cfg.duty_factor:.2f} | 步频={1/cfg.trot_period_s:.2f}Hz | 控制频率={args.rate:.0f}Hz"
    )
    if cfg.slick_floor:
        print(f"  前进满速抬脚 {cfg.step_height_m*1000*12/13:.1f} mm，前进轨迹中心后偏 "
              f"{7 - cfg.stand_x_offset_m*1000:g} mm")
        print(f"  后退和左移调平: {'开启' if cfg.imu_enabled else '关闭'}（随 IMU 闭环切换）")
    print("  平滑落脚已开启，摆腿首尾水平速度与支撑段衔接")
    lift_time = "前进/左移 0.45，其他 1.2" if cfg.fast_start_enabled else f"{cfg.lift_ramp_s:g}"
    print(f"  行走标称高度 {cfg.walk_height_m*1000:g} mm | 足端 X 偏移 {cfg.stand_x_offset_m*1000:g} mm | 抬脚渐增 {lift_time} s | "
          f"膝关节下限预留 {cfg.knee_reserve_deg:g}°")
    print(
        f"  电机侧超速报警（仅提示） 膝 {MOTOR_SPEED_WARN_RAD_S['A']:.1f} | "
        f"大腿 {MOTOR_SPEED_WARN_RAD_S['B']:.1f} | 髋 {MOTOR_SPEED_WARN_RAD_S['C']:.1f} rad/s"
    )
    print(
        f"  扭矩保护: 膝(A/D/a/d) ≤ {args.knee_max_torque_nm:.1f} Nm | "
        f"大腿(B/E/b/e) ≤ {args.thigh_max_torque_nm:.1f} Nm | "
        f"髋(C/F/c/f) ≤ {args.other_max_torque_nm:.1f} Nm（下位机 60 ms 去抖 + 0.80s 零跳变 S 曲线阻尼缓降）"
    )
    print(
        f"  离线限位校验通过: 膝[{min(mins[0],mins[3],mins[6],mins[9]):+.1f}°, {max(maxs[0],maxs[3],maxs[6],maxs[9]):+.1f}°] | "
        f"大腿[{min(mins[1],mins[4],mins[7],mins[10]):+.1f}°, {max(maxs[1],maxs[4],maxs[7],maxs[10]):+.1f}°] | "
        f"侧摆[{min(mins[2],mins[5],mins[8],mins[11]):+.1f}°, {max(maxs[2],maxs[5],maxs[8],maxs[11]):+.1f}°] | "
        f"最大规划关节速度 {peak_vel:.2f} rad/s"
    )
    print(f"  示例 MIT PD 帧 ({len(sample_frame)} B): {sample_frame}")
    print("=" * 74)

    if args.dry_run:
        return 0

    try:
        device = resolve_device(args.device)
    except ValueError as err:
        print(str(err), file=sys.stderr)
        return 2

    link = UsbCdcPort(device)
    try:
        logger = None if args.no_log else OmniLogger(args)
    except OSError as err:
        link.close()
        print(f"无法创建日志，尚未启动运动。请检查目录权限或更换文件名。{err}", file=sys.stderr)
        return 2
    def report_speed_warning(now, message):
        if logger:
            logger.log_speed_warning(now, message)
        try:
            print(f"电机超速报警 {message}", file=sys.stderr, flush=True)
        except OSError:
            pass

    reader = TwelveAxisReader(
        link.fd,
        axis_torque_limits=axis_torque_limits,
        on_block=logger.log_fb_block if logger else None,
        on_speed_warning=report_speed_warning,
        torque_debounce_ms=args.torque_debounce_ms,
    )

    stop_requested = False

    def _on_sig(_signum, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    old_sigint = signal.signal(signal.SIGINT, _on_sig)
    old_sigterm = signal.signal(signal.SIGTERM, _on_sig)
    motion_started = False
    board_torque_tripped = False
    exit_reason = "异常退出"

    try:
        print(f"\n已打开 USB CDC: {device}，正在查询 QZ 检查全部 12 台电机...", flush=True)
        initial = query_initial_state(link, reader)
        for name, cn, axes in zip(LEG_NAMES, LEG_CN_NAMES, LEG_AXES):
            parts = [
                f"{ax}(id={initial[ax].display_id})={initial[ax].angle_deg:+6.2f}°({initial[ax].torque_nm:+.2f}Nm,{initial[ax].temp_c}C)"
                for ax in axes
            ]
            print(f"  初始 {name} {cn}: " + " | ".join(parts), flush=True)

        if args.imu:
            # USB FS CDC delivers 64-byte packets; loop until the trailing IMU line completes (up to 0.5 s).
            imu_deadline = time.monotonic() + 0.5
            while reader.latest_imu is None and time.monotonic() < imu_deadline:
                reader.poll(min(0.02, max(0.0, imu_deadline - time.monotonic())))
            _ = build_tared_imu_state(
                reader.latest_imu,
                time.monotonic(),
                (0.0, 0.0, 0.0),
                args.imu_timeout_ms,
                max_tilt_deg=0.0,
                require_imu=True,
            )
            assert reader.latest_imu is not None
            print(
                f"  初始 IMU: roll={reader.latest_imu.roll_deg:+.2f}° | pitch={reader.latest_imu.pitch_deg:+.2f}° | "
                f"yaw={reader.latest_imu.yaw_deg:+.2f}° | age={reader.latest_imu.age_ms} ms",
                flush=True,
            )

        start_angles = tuple(
            clamp(initial[ax].angle_deg, low, high)
            for ax, (low, high) in zip(AXES, POSITION_LIMITS)
        )
        motion_started = True
        interpolate_twelve_axes(
            link=link,
            reader=reader,
            start_angles=start_angles,
            target_angles=stand_angles,
            duration_s=args.stand_time,
            max_speed_rad_s=args.max_stand_speed,
            rate_hz=args.rate,
            stage_label="to_stand",
            telemetry_interval_s=args.telemetry_interval,
            logger=logger,
        )
        print("[to_stand] 已平滑到达标称站姿。", flush=True)

        dt = 1.0 / args.rate
        imu_bias_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        tare_samples: List[Tuple[float, float, float]] = []

        # Phase 2: Hold standing posture & collect stationary IMU samples for auto-tare.
        hold_duration = args.stand_hold if not interactive_mode else (0.40 if (args.imu and not args.no_imu_tare) else 0.0)
        if hold_duration > 0.0 or (not interactive_mode and args.wait_enter):
            if logger is not None:
                logger.set_stage("stand_hold")
            if (not interactive_mode) and args.wait_enter:
                print(
                    "[stand_hold] 当前保持四足站立（100 Hz MIT PD 维持中，同时采集 IMU 零偏）。"
                    "请检查四腿姿态无误后按【回车】开始全向运动，或按 Ctrl+C 安全退出...",
                    flush=True,
                )
            elif interactive_mode:
                print(f"[stand_hold] 静站 {hold_duration:.1f} s 自动标定 IMU 静态零偏...", flush=True)
            else:
                print(
                    f"[stand_hold] 保持四足站立 {hold_duration:.1f} s 检查姿态并标定 IMU 零偏，随后自动开始全向运动...",
                    flush=True,
                )
            hold_t0 = time.monotonic()
            hold_last_print = 0.0
            hold_step = 0
            stdin_fd = sys.stdin.fileno() if ((not interactive_mode) and args.wait_enter and sys.stdin.isatty()) else -1
            while not stop_requested:
                target_time = hold_t0 + hold_step * dt
                while True:
                    remaining = target_time - time.monotonic()
                    if remaining <= 0.0:
                        break
                    reader.poll(min(0.005, remaining))
                    reader.check_health(require_all_axes=True, check_torque=True)
                send_twelve_axis_pd(link, stand_angles, logger=logger)
                reader.poll(0.0)
                reader.check_health(require_all_axes=True, check_torque=True)
                now = time.monotonic()
                if reader.last_rx_time and (now - reader.last_rx_time) > 0.5:
                    raise TimeoutError("[stand_hold] 超过 0.5 s 未收到板端反馈")
                if reader.latest_imu is not None and reader.latest_imu.ok:
                    tare_samples.append((
                        reader.latest_imu.roll_deg,
                        reader.latest_imu.pitch_deg,
                        reader.latest_imu.yaw_deg,
                    ))
                if now - hold_last_print >= args.telemetry_interval:
                    print(
                        f"  [stand_hold {now - hold_t0:4.1f}s] {format_four_leg_telemetry(reader.latest)}",
                        flush=True,
                    )
                    hold_last_print = now
                hold_step += 1
                if (not interactive_mode) and args.wait_enter:
                    if stdin_fd >= 0 and select.select([stdin_fd], [], [], 0.0)[0]:
                        _ = os.read(stdin_fd, 64)
                        print("[stand_hold] 已确认，开始全向运动！", flush=True)
                        break
                    if stdin_fd < 0 and (now - hold_t0) >= max(hold_duration, 0.5):
                        break
                elif (now - hold_t0) >= hold_duration:
                    break

        if not args.no_imu_tare and tare_samples:
            n_t = float(len(tare_samples))
            r_mean = sum(s[0] for s in tare_samples) / n_t
            p_mean = sum(s[1] for s in tare_samples) / n_t
            y_mean = sum(s[2] for s in tare_samples) / n_t
            imu_bias_deg = (r_mean, p_mean, y_mean)
            print(
                f"[IMU 零偏标定完成] 采样 {len(tare_samples)} 帧，静态安装偏置 "
                f"roll={r_mean:+.2f}°, pitch={p_mean:+.2f}°, yaw={y_mean:+.2f}° -> 已自动归零！",
                flush=True,
            )

        if interactive_mode:
            print(
                "\n[stand_hold] 当前保持四足静止站立（可先轻压机头/右侧测试 IMU 反向自平衡！）：\n"
                "--- 终端遥控键位 ---\n"
                "  m                : 一键开始 / 停止【自动全向演示】(踏步→前进→横移→自转→斜走→后退→回站姿)\n"
                f"  w / s (或 ↑ / ↓) : 前进 / 后退 (vx = +{WALK_X_M_S:.3f} / {BACKWARD_M_S:+.2f} m/s)\n"
                f"  a / d (或 ← / →) : 左横移 / 右横移 (vy = ±{WALK_Y_M_S:.3f} m/s)\n"
                f"  q / e            : 原地左转 / 右转 (wz = ±{TURN_RAD_S:.2f} rad/s)\n"
                "  t                : 切换原地踏步 (核对 FL+RR / FR+RL 对角相位)\n"
                "  i                : 实时开关 IMU 姿态闭环（对比开/关效果）\n"
                "  0                : 以当前姿态重新归零 IMU 偏置 (Tare)\n"
                "  空格 或 x        : 收步停止并回到静止站姿\n"
                "  Esc 或 Ctrl+C    : 立即发送 SZ 急停退出\n"
                "--------------------",
                flush=True,
            )

        ctrl.reset(initial_yaw_rad=0.0)
        t_start = time.monotonic()
        last_print = 0.0
        last_stage = ""
        step_idx = 0
        total_demo_s = sum(seg[0] for seg in SUSPENDED_DEMO_TIMELINE)

        cmd_vx = fixed_cmd.vx_m_s
        cmd_vy = fixed_cmd.vy_m_s
        cmd_wz = fixed_cmd.wz_rad_s
        trot_in_place = args.always_trot
        interactive_demo = False
        interactive_demo_t0 = 0.0

        key_ctx = _TerminalKeyReader() if interactive_mode else None
        if key_ctx is not None:
            key_ctx.__enter__()
        try:
            while not stop_requested:
                target_time = t_start + step_idx * dt
                while True:
                    remaining = target_time - time.monotonic()
                    if remaining <= 0.0:
                        break
                    reader.poll(min(0.005, remaining))
                    reader.check_health(require_all_axes=True, check_torque=True)

                elapsed = step_idx * dt

                if args.demo:
                    if elapsed >= total_demo_s:
                        break
                    stage, cmd, seg_trot = sample_suspended_demo(elapsed)
                    if stage != last_stage:
                        print(f"\n[演示阶段 t={elapsed:4.1f}s] >>> {stage}", flush=True)
                        last_stage = stage
                elif interactive_mode:
                    assert key_ctx is not None
                    while True:
                        key = key_ctx.read_key()
                        if key is None:
                            break
                        if key == "ESC":
                            stop_requested = True
                            break
                        if key == "i":
                            ctrl.cfg.imu_enabled = not ctrl.cfg.imu_enabled
                            print(f"\n[遥控] IMU 姿态闭环: {'开启' if ctrl.cfg.imu_enabled else '关闭'}", flush=True)
                            continue
                        if key == "0":
                            if reader.latest_imu is not None and reader.latest_imu.ok:
                                imu_bias_deg = (
                                    reader.latest_imu.roll_deg,
                                    reader.latest_imu.pitch_deg,
                                    reader.latest_imu.yaw_deg,
                                )
                                ctrl.yaw_target_rad = 0.0
                                if isinstance(ctrl, TileController):
                                    ctrl.clear_leveling_history()
                                print(
                                    f"\n[遥控] 已重新清零 IMU 零偏: roll={imu_bias_deg[0]:+.2f}°, "
                                    f"pitch={imu_bias_deg[1]:+.2f}°, yaw={imu_bias_deg[2]:+.2f}°",
                                    flush=True,
                                )
                            continue
                        if key == "m":
                            interactive_demo = not interactive_demo
                            interactive_demo_t0 = elapsed
                            last_stage = ""
                            cmd_vx = cmd_vy = cmd_wz = 0.0
                            trot_in_place = False
                            print(
                                f"\n[遥控] 自动全向演示: {'开始' if interactive_demo else '已停止并收步回站姿'}",
                                flush=True,
                            )
                            continue
                        if key in ("w", "UP"):
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = WALK_X_M_S, 0.0, 0.0, False
                        elif key in ("s", "DOWN"):
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = BACKWARD_M_S, 0.0, 0.0, False
                        elif key in ("a", "LEFT"):
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = 0.0, WALK_Y_M_S, 0.0, False
                        elif key in ("d", "RIGHT"):
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = 0.0, -WALK_Y_M_S, 0.0, False
                        elif key == "q":
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = 0.0, 0.0, TURN_RAD_S, False
                        elif key == "e":
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = 0.0, 0.0, -TURN_RAD_S, False
                        elif key == "t":
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz = 0.0, 0.0, 0.0
                            trot_in_place = not trot_in_place
                        elif key in (" ", "x"):
                            interactive_demo = False
                            cmd_vx, cmd_vy, cmd_wz, trot_in_place = 0.0, 0.0, 0.0, False
                        else:
                            continue
                        print(
                            f"\n[遥控] vx={cmd_vx:+.3f} m/s | vy={cmd_vy:+.3f} m/s | wz={cmd_wz:+.2f} rad/s | 原地踏步={'ON' if trot_in_place else 'OFF'}",
                            flush=True,
                        )
                    if stop_requested:
                        break
                    if interactive_demo:
                        demo_elapsed = elapsed - interactive_demo_t0
                        if demo_elapsed >= total_demo_s:
                            interactive_demo = False
                            cmd = OmniVelocityCmd(0.0, 0.0, 0.0)
                            seg_trot = False
                            print("\n[遥控] 自动全向演示完成，已回到四足站姿保持。", flush=True)
                        else:
                            stage, cmd, seg_trot = sample_suspended_demo(demo_elapsed)
                            if stage != last_stage:
                                print(f"\n[演示阶段 t={demo_elapsed:4.1f}s] >>> {stage}", flush=True)
                                last_stage = stage
                    else:
                        cmd = OmniVelocityCmd(cmd_vx, cmd_vy, cmd_wz)
                        seg_trot = trot_in_place
                else:
                    if elapsed >= args.duration:
                        break
                    cmd = fixed_cmd
                    seg_trot = args.always_trot

                now = time.monotonic()
                imu_state = build_tared_imu_state(
                    imu_fb=reader.latest_imu,
                    now=now,
                    bias_deg=imu_bias_deg,
                    imu_timeout_ms=args.imu_timeout_ms,
                    max_tilt_deg=args.max_tilt_deg,
                    require_imu=ctrl.cfg.imu_enabled,
                )

                out = ctrl.step(dt, cmd, imu_state, always_trot=seg_trot)
                cmd_angles = validate_twelve_angles(
                    joint_dict_to_twelve_tuple(out.joint_deg),
                    margin_deg=args.margin_deg,
                )
                if logger is not None:
                    logger.set_motion(cmd, seg_trot, out, imu_state, reader.latest_imu, ctrl.cfg.imu_enabled)
                send_twelve_axis_pd(link, cmd_angles, logger=logger)
                reader.poll(0.0)
                reader.check_health(require_all_axes=True, check_torque=True)

                now = time.monotonic()
                if reader.last_rx_time and (now - reader.last_rx_time) > 0.5:
                    raise TimeoutError("超过 0.5 s 未收到板端反馈")
                if now - last_print >= args.telemetry_interval:
                    print(
                        f"  [t={elapsed:5.1f}s ph={out.gait_phase:.2f}] {format_four_leg_telemetry(reader.latest)} | "
                        f"{_format_imu_telemetry(imu_state, ctrl.cfg.imu_enabled)}",
                        flush=True,
                    )
                    last_print = now
                step_idx += 1
        finally:
            if key_ctx is not None:
                key_ctx.__exit__(None, None, None)

        exit_reason = "用户停止" if stop_requested else "运行完成"
        print("\n全向步态测试正常结束。", flush=True)
        return 0
    except BoardTorqueTripError as err:
        board_torque_tripped = True
        exit_reason = str(err)
        print(f"\n运行中止：{err}", file=sys.stderr, flush=True)
        return 1
    except (RuntimeError, TimeoutError, ValueError, OSError) as err:
        exit_reason = str(err)
        print(f"\n运行中止：{err}", file=sys.stderr, flush=True)
        return 1
    finally:
        signal.signal(signal.SIGINT, old_sigint)
        signal.signal(signal.SIGTERM, old_sigterm)
        if motion_started and not board_torque_tripped:
            try:
                write_all(link.fd, b"\nSZ")
                print("已发送 SZ，全部 12 轴停止轨迹并保持当前位置（未失能）。", flush=True)
            except OSError as err:
                exit_reason += f" | SZ 发送失败 {err}"
        try:
            link.close()
        finally:
            if logger is not None:
                logger.close(exit_reason)


if __name__ == "__main__":
    raise SystemExit(main())
