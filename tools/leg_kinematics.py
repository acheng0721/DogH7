#!/usr/bin/env python3
"""Right-rear leg kinematics and cycloid gait planner for DogH7.

Pure Python standard library module. Geometry constants are extracted directly
from the robot URDF (Z-up, X-forward):

  - 右后1_joint (hip roll,  motor C/F): origin [-0.228, -0.115, 0.000] m, axis [-1, 0, 0]
  - 右后2_joint (hip pitch, motor B/E): origin [-0.274, -0.0614, 0.000] m, axis [0, -1, 0]
  - 右后3_joint (knee,      motor A/D): origin [-0.274, -0.16175, -0.180] m, axis [0, -1, 0]
  - jiaoyh foot sphere center at URDF zero: [-0.10765, -0.17451, -0.21375] m (radius ~15.4 mm)

DogH7 hardware coordinate mapping (aligned 1:1 to robot.urdf in degrees):
  - B/E/b/e (hip pitch, -90..0 deg):
      0 deg   -> thigh vertical straight down (-Z), same as URDF q2 = 0 deg.
      < 0 deg -> thigh swings backward (knee toward -X): q2_urdf = angle.
  - A/D/a/d (knee with 3:1 reducer, -30..+60 deg):
      +60 deg -> calf folded tight against thigh mechanical stop (drive mechanical zero = +60 deg).
      0 deg   -> URDF zero pose (thigh-calf interior angle 101.5 deg).
      < 0 deg -> calf extends further straight: q3_urdf = angle.
  - C/F/c/f (hip roll, -90..+90 deg):
      0 deg   -> leg plane vertical (no abduction/adduction).
      > 0 deg -> leg swings outward (abduction): q1_urdf = roll_sign * angle.

Foot coordinates (x, y, z) in this module use the right-rear leg frame:
  - x: forward from hip pitch axis (右后2_joint X = -0.274 m), +X forward
  - y: lateral from hip roll axis (右后1_joint Y = -0.115 m), +Y left;
       nominal vertical-leg foot center sits at y = hip_lateral_offset_m (-0.05951 m)
  - z: vertical from hip roll/pitch height (Z = 0.0 m), +Z up (foot is at z < 0)
"""
from dataclasses import dataclass
import math
from typing import List, Tuple


MOTOR_POSITION_LIMITS_DEG: Tuple[Tuple[float, float], ...] = (
    (-30.0, 60.0),  # Knee:      A/D/a/d (3:1, URDF q3, drive zero = +60 deg)
    (-90.0, 0.0),   # Hip pitch: B/E/b/e (1:1, URDF q2)
    (-90.0, 90.0),  # Hip roll:  C/F/c/f (1:1, URDF q1)
)
MOTOR_SPEED_LIMITS_RAD_S: Tuple[float, float, float] = (
    1.0,  # Knee (A / D)
    3.0,  # Hip pitch (B / E)
    3.0,  # Hip roll (C / F)
)


@dataclass(frozen=True)
class RightRearLegGeometry:
    """Exact kinematic dimensions for the right-rear leg extracted from robot.urdf."""
    thigh_length_m: float = 0.180
    calf_dx0_m: float = 0.16635
    calf_dz0_m: float = -0.03375
    hip_lateral_offset_m: float = -0.05951
    hip2_x_in_base_m: float = -0.274
    hip1_y_in_base_m: float = -0.115
    foot_radius_m: float = 0.01538
    knee_zero_urdf_deg: float = 60.0
    roll_sign: float = 1.0
    urdf_knee_min_deg: float = -50.0
    urdf_knee_max_deg: float = 60.0

    @property
    def calf_length_m(self) -> float:
        return math.hypot(self.calf_dx0_m, self.calf_dz0_m)

    @property
    def calf_zero_angle_rad(self) -> float:
        """Angle of calf vector from -Z toward +X at URDF q3 = 0."""
        return math.atan2(self.calf_dx0_m, -self.calf_dz0_m)


@dataclass(frozen=True)
class GaitParams:
    """Single-leg gait parameters in the right-rear leg frame (meters, seconds)."""
    stand_x_m: float = 0.0
    stand_y_offset_m: float = 0.0  # Offset relative to nominal hip_lateral_offset_m
    stand_z_m: float = -0.250
    stride_x_m: float = 0.080
    stride_y_m: float = 0.0
    step_height_m: float = 0.040
    period_s: float = 2.0
    swing_ratio: float = 0.5
    gait_mode: str = "ellipse"      # "ellipse" (continuous C-inf flow, no pauses) or "cycloid" (flat stance)
    stance_profile: str = "smooth"  # Used in "cycloid" mode: "smooth" or "linear"


@dataclass(frozen=True)
class GaitWaypoint:
    """One discrete sample along the periodic gait trajectory."""
    index: int
    phase: float
    x_m: float
    y_m: float
    z_m: float
    knee_deg: float
    hip_pitch_deg: float
    hip_roll_deg: float
    cmd_knee_deg: float
    cmd_hip_pitch_deg: float
    cmd_hip_roll_deg: float
    knee_vel_rad_s: float
    hip_pitch_vel_rad_s: float
    hip_roll_vel_rad_s: float


@dataclass(frozen=True)
class GaitPlan:
    """Validated periodic gait plan ready for real-time streaming to DogH7."""
    params: GaitParams
    geometry: RightRearLegGeometry
    rate_hz: float
    dt_s: float
    waypoints: Tuple[GaitWaypoint, ...]
    knee_range_deg: Tuple[float, float]
    hip_pitch_range_deg: Tuple[float, float]
    hip_roll_range_deg: Tuple[float, float]
    max_vel_rad_s: Tuple[float, float, float]
    urdf_knee_range_deg: Tuple[float, float]


def fk_right_rear(
    knee_deg: float,
    hip_pitch_deg: float,
    hip_roll_deg: float,
    geom: RightRearLegGeometry = RightRearLegGeometry(),
) -> Tuple[float, float, float]:
    """Forward kinematics: URDF-aligned joint angles (knee q3, hip_pitch q2, hip_roll q1) [deg] -> foot (x, y, z) [m]."""
    q1 = math.radians(geom.roll_sign * hip_roll_deg)
    q2 = math.radians(hip_pitch_deg)
    q3 = math.radians(knee_deg)

    l1 = geom.thigh_length_m
    l2 = geom.calf_length_m
    phi = q2 + q3 + geom.calf_zero_angle_rad

    x_leg = l1 * math.sin(q2) + l2 * math.sin(phi)
    z_leg = -l1 * math.cos(q2) - l2 * math.cos(phi)
    y_leg = geom.hip_lateral_offset_m

    # Rotate around hip1 axis (-X) by q1 -> Rx(-q1).
    cos_q1 = math.cos(q1)
    sin_q1 = math.sin(q1)
    y = y_leg * cos_q1 + z_leg * sin_q1
    z = -y_leg * sin_q1 + z_leg * cos_q1
    return (x_leg, y, z)


def ik_right_rear(
    x_m: float,
    y_m: float,
    z_m: float,
    geom: RightRearLegGeometry = RightRearLegGeometry(),
) -> Tuple[float, float, float]:
    """Closed-form 3D inverse kinematics: foot (x, y, z) [m] -> hardware (knee, hip_pitch, hip_roll) [deg].

    Uses the mechanical knee-backward branch (beta in (0, pi)) matching the URDF leg.
    """
    if not (math.isfinite(x_m) and math.isfinite(y_m) and math.isfinite(z_m)):
        raise ValueError("足端目标坐标必须为有限数值")

    l_hip = geom.hip_lateral_offset_m
    r_yz_sq = y_m * y_m + z_m * z_m
    if r_yz_sq < l_hip * l_hip:
        raise ValueError(
            f"目标点 (y={y_m:.4f}, z={z_m:.4f}) 距离髋侧摆轴过近，小于偏置 |{l_hip:.4f}| m"
        )
    z_leg = -math.sqrt(r_yz_sq - l_hip * l_hip)

    cos_q1 = (y_m * l_hip + z_m * z_leg) / r_yz_sq
    sin_q1 = (y_m * z_leg - z_m * l_hip) / r_yz_sq
    q1 = math.atan2(sin_q1, cos_q1)

    l1 = geom.thigh_length_m
    l2 = geom.calf_length_m
    r_sq = x_m * x_m + z_leg * z_leg
    cos_beta = (r_sq - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if cos_beta < -1.0 - 1e-9 or cos_beta > 1.0 + 1e-9:
        r = math.sqrt(r_sq)
        raise ValueError(
            f"目标足端 ({x_m*1000:.1f}, {y_m*1000:.1f}, {z_m*1000:.1f}) mm 超出连杆可达范围 "
            f"(r={r*1000:.1f} mm, 允许 [{abs(l1-l2)*1000:.1f}, {(l1+l2)*1000:.1f}] mm)"
        )
    cos_beta = max(-1.0, min(1.0, cos_beta))
    beta = math.acos(cos_beta)

    psi = math.atan2(l2 * math.sin(beta), l1 + l2 * math.cos(beta))
    q2 = math.atan2(x_m, -z_leg) - psi
    q3 = beta - geom.calf_zero_angle_rad

    hip_roll_deg = math.degrees(q1) * geom.roll_sign
    hip_pitch_deg = math.degrees(q2)
    knee_deg = math.degrees(q3)
    return (knee_deg, hip_pitch_deg, hip_roll_deg)


def _cycloid_progress(u: float) -> float:
    """Monotonic C1-smooth cycloid progress in [0, 1] with zero slope at u=0 and u=1."""
    theta = 2.0 * math.pi * u
    return (theta - math.sin(theta)) / (2.0 * math.pi)


def sample_cycloid_foot(
    phase: float,
    params: GaitParams,
    geom: RightRearLegGeometry = RightRearLegGeometry(),
) -> Tuple[float, float, float]:
    """Sample foot position (x, y, z) [m] at normalized phase in [0, 1).

    Supports two gait modes, both starting and ending at neutral mid-stance (stand_x, nominal_y, stand_z):
      - "ellipse": C-infinity continuous elliptical stride with zero stops anywhere in the cycle:
            x(p) = stand_x - 0.5 * stride_x * sin(2*pi*p)
            y(p) = y_center - 0.5 * stride_y * sin(2*pi*p)
            z(p) = stand_z + 0.5 * step_height * (1 - cos(2*pi*p))
      - "cycloid": flat-bottom stance + cycloid swing arch:
            [0, stance_half):                 rear half of stance (center -> rear)
            [stance_half, stance_half+swing): swing phase (rear -> front with cycloid lift)
            [stance_half+swing, 1):           front half of stance (front -> center)
    """
    if params.gait_mode not in ("ellipse", "cycloid"):
        raise ValueError("gait_mode 仅支持 'ellipse' 或 'cycloid'")

    p = phase % 1.0
    y_center = geom.hip_lateral_offset_m + params.stand_y_offset_m

    if params.gait_mode == "ellipse":
        theta = 2.0 * math.pi * p
        x = params.stand_x_m - 0.5 * params.stride_x_m * math.sin(theta)
        y = y_center - 0.5 * params.stride_y_m * math.sin(theta)
        z = params.stand_z_m + 0.5 * params.step_height_m * (1.0 - math.cos(theta))
        return (x, y, z)

    if not (0.1 <= params.swing_ratio <= 0.9):
        raise ValueError("swing_ratio 必须在 [0.1, 0.9] 范围内")
    if params.stance_profile not in ("linear", "smooth"):
        raise ValueError("stance_profile 仅支持 'linear' 或 'smooth'")

    stance_ratio = 1.0 - params.swing_ratio
    stance_half = 0.5 * stance_ratio
    swing_end = stance_half + params.swing_ratio

    if p < stance_half:
        u_stance = 0.5 + 0.5 * (p / stance_half)
        s = _cycloid_progress(u_stance) if params.stance_profile == "smooth" else u_stance
        x = params.stand_x_m + params.stride_x_m * (0.5 - s)
        y = y_center + params.stride_y_m * (0.5 - s)
        z = params.stand_z_m
    elif p < swing_end:
        u = (p - stance_half) / params.swing_ratio
        s = _cycloid_progress(u)
        x = params.stand_x_m + params.stride_x_m * (-0.5 + s)
        y = y_center + params.stride_y_m * (-0.5 + s)
        z = params.stand_z_m + params.step_height_m * 0.5 * (1.0 - math.cos(2.0 * math.pi * u))
    else:
        u_stance = 0.5 * ((p - swing_end) / stance_half)
        s = _cycloid_progress(u_stance) if params.stance_profile == "smooth" else u_stance
        x = params.stand_x_m + params.stride_x_m * (0.5 - s)
        y = y_center + params.stride_y_m * (0.5 - s)
        z = params.stand_z_m

    return (x, y, z)


sample_gait_foot = sample_cycloid_foot


def build_gait_plan(
    params: GaitParams,
    geom: RightRearLegGeometry = RightRearLegGeometry(),
    rate_hz: float = 50.0,
    limit_margin_deg: float = 2.0,
    velocity_gain: float = 1.0,
    min_cmd_speed_rad_s: float = 0.005,
    max_speed_scale: float = 0.95,
    enforce_urdf_knee_limits: bool = True,
    lookahead_steps: int = 2,
) -> GaitPlan:
    """Pre-compute and validate an entire periodic gait cycle against all DogH7 limits."""
    if not (math.isfinite(params.period_s) and params.period_s > 0.0):
        raise ValueError("步态周期 period_s 必须为正数")
    if not (math.isfinite(rate_hz) and 5.0 <= rate_hz <= 200.0):
        raise ValueError("下发频率 rate_hz 必须在 [5, 200] Hz 范围内")
    if not (0.0 <= limit_margin_deg < 20.0):
        raise ValueError("limit_margin_deg 必须在 [0, 20) 度范围内")
    if not (1.0 <= velocity_gain <= 2.0):
        raise ValueError("velocity_gain 必须在 [1.0, 2.0] 范围内")
    if not (0.001 <= min_cmd_speed_rad_s <= 0.5):
        raise ValueError("min_cmd_speed_rad_s 必须在 [0.001, 0.5] rad/s 范围内")
    if not (0.1 <= max_speed_scale <= 1.0):
        raise ValueError("max_speed_scale 必须在 [0.1, 1.0] 范围内")
    if not (0 <= lookahead_steps <= 10):
        raise ValueError("lookahead_steps 必须在 [0, 10] 范围内")

    steps = max(4, int(round(params.period_s * rate_hz)))
    dt = params.period_s / steps
    actual_rate_hz = 1.0 / dt

    samples_xyz: List[Tuple[float, float, float]] = []
    samples_joints: List[Tuple[float, float, float]] = []

    for i in range(steps):
        phase = i / steps
        xyz = sample_cycloid_foot(phase, params, geom)
        joints = ik_right_rear(*xyz, geom=geom)
        samples_xyz.append(xyz)
        samples_joints.append(joints)

    axis_names = ("膝关节(A/D)", "大腿俯仰(B/E)", "髋侧摆(C/F)")
    for i, joints in enumerate(samples_joints):
        for axis_idx, angle in enumerate(joints):
            low, high = MOTOR_POSITION_LIMITS_DEG[axis_idx]
            safe_low = low + limit_margin_deg
            safe_high = high - limit_margin_deg
            if not (safe_low <= angle <= safe_high):
                raise ValueError(
                    f"步态第 {i}/{steps} 点 {axis_names[axis_idx]} 角度 {angle:.2f}° "
                    f"超出安全范围 [{safe_low:.1f}°, {safe_high:.1f}°] "
                    f"(固件限位 [{low:.1f}°, {high:.1f}°])；请减小步长/抬腿高度或调整站高 stand_z"
                )
        q3_urdf = joints[0]
        if enforce_urdf_knee_limits and not (
            geom.urdf_knee_min_deg - 1e-6 <= q3_urdf <= geom.urdf_knee_max_deg + 1e-6
        ):
            raise ValueError(
                f"步态第 {i}/{steps} 点膝关节 URDF 角度 {q3_urdf:.2f}° 超出模型限位 "
                f"[{geom.urdf_knee_min_deg:.1f}°, {geom.urdf_knee_max_deg:.1f}°]"
            )

    waypoints: List[GaitWaypoint] = []
    max_vels = [0.0, 0.0, 0.0]

    for i in range(steps):
        curr_j = samples_joints[i]
        next_j = samples_joints[(i + 1) % steps]
        vels: List[float] = []
        cmd_targets: List[float] = []
        for axis_idx in range(3):
            dq_fwd = next_j[axis_idx] - curr_j[axis_idx]
            raw_vel = abs(math.radians(dq_fwd)) / dt
            cmd_vel = max(min_cmd_speed_rad_s, raw_vel * velocity_gain)
            hard_limit = MOTOR_SPEED_LIMITS_RAD_S[axis_idx]
            safe_limit = hard_limit * max_speed_scale
            if cmd_vel > safe_limit:
                suggested_period = params.period_s * (cmd_vel / safe_limit) * 1.05
                raise ValueError(
                    f"步态第 {i}/{steps} 点 {axis_names[axis_idx]} 所需速度 {cmd_vel:.3f} rad/s "
                    f"超过允许上限 {safe_limit:.3f} rad/s (固件上限 {hard_limit:.1f} rad/s)；"
                    f"建议将周期 --period 增大至 ≥ {suggested_period:.2f} s 或减小步长/抬腿高度"
                )
            vels.append(cmd_vel)
            if cmd_vel > max_vels[axis_idx]:
                max_vels[axis_idx] = cmd_vel

            # Monotonic lookahead keeps MCU's 5 ms stepper from prematurely hitting
            # the waypoint and zeroing MIT velocity feedforward between USB frames.
            target_angle = next_j[axis_idx]
            if lookahead_steps > 0 and abs(dq_fwd) > 1e-9:
                for step_ahead in range(2, lookahead_steps + 2):
                    q_prev = samples_joints[(i + step_ahead - 1) % steps][axis_idx]
                    q_next = samples_joints[(i + step_ahead) % steps][axis_idx]
                    if dq_fwd * (q_next - q_prev) > 0.0:
                        target_angle = q_next
                    else:
                        break
            cmd_targets.append(target_angle)

        x, y, z = samples_xyz[i]
        knee_deg, hip_pitch_deg, hip_roll_deg = curr_j
        waypoints.append(
            GaitWaypoint(
                index=i,
                phase=i / steps,
                x_m=x,
                y_m=y,
                z_m=z,
                knee_deg=knee_deg,
                hip_pitch_deg=hip_pitch_deg,
                hip_roll_deg=hip_roll_deg,
                cmd_knee_deg=cmd_targets[0],
                cmd_hip_pitch_deg=cmd_targets[1],
                cmd_hip_roll_deg=cmd_targets[2],
                knee_vel_rad_s=vels[0],
                hip_pitch_vel_rad_s=vels[1],
                hip_roll_vel_rad_s=vels[2],
            )
        )

    k_vals = [w.knee_deg for w in waypoints]
    p_vals = [w.hip_pitch_deg for w in waypoints]
    r_vals = [w.hip_roll_deg for w in waypoints]
    q3_vals = list(k_vals)

    return GaitPlan(
        params=params,
        geometry=geom,
        rate_hz=actual_rate_hz,
        dt_s=dt,
        waypoints=tuple(waypoints),
        knee_range_deg=(min(k_vals), max(k_vals)),
        hip_pitch_range_deg=(min(p_vals), max(p_vals)),
        hip_roll_range_deg=(min(r_vals), max(r_vals)),
        max_vel_rad_s=(max_vels[0], max_vels[1], max_vels[2]),
        urdf_knee_range_deg=(min(q3_vals), max(q3_vals)),
    )


def format_six_axis_position_command(
    angles_deg: Tuple[float, float, float, float, float, float],
) -> str:
    """Format a DogH7 6-axis direct MIT PD position USB command string (no V field)."""
    parts = []
    for axis, angle in zip("ABCDEF", angles_deg):
        clean_angle = 0.0 if abs(angle) < 1e-6 else angle
        parts.append(f"{axis}L{clean_angle:.2f}")
    return "".join(parts) + "Z"


def format_twelve_axis_position_command(
    angles_deg: Tuple[float, ...],
) -> str:
    """Format a DogH7 12-axis direct MIT PD position USB command string (A..F, a..f, no V field)."""
    if len(angles_deg) != 12:
        raise ValueError(f"12 轴指令需要 12 个角度，当前收到 {len(angles_deg)} 个")
    parts = []
    for axis, angle in zip("ABCDEFabcdef", angles_deg):
        clean_angle = 0.0 if abs(angle) < 1e-6 else angle
        parts.append(f"{axis}L{clean_angle:.2f}")
    return "".join(parts) + "Z"


def format_twelve_axis_position_command(
    angles_deg: Tuple[float, ...],
) -> str:
    """Format a DogH7 12-axis direct MIT PD position USB command string (A..F, a..f, no V field)."""
    if len(angles_deg) != 12:
        raise ValueError(f"12 轴指令需要 12 个角度，当前收到 {len(angles_deg)} 个")
    parts = []
    for axis, angle in zip("ABCDEFabcdef", angles_deg):
        clean_angle = 0.0 if abs(angle) < 1e-6 else angle
        parts.append(f"{axis}L{clean_angle:.2f}")
    return "".join(parts) + "Z"


def format_six_axis_command(
    angles_deg: Tuple[float, float, float, float, float, float],
    speeds_rad_s: Tuple[float, float, float, float, float, float],
) -> str:
    """Format a legacy 6-axis position+speed USB command string."""
    parts = []
    for axis, angle, speed in zip("ABCDEF", angles_deg, speeds_rad_s):
        clean_angle = 0.0 if abs(angle) < 1e-6 else angle
        parts.append(f"{axis}L{clean_angle:.2f}V{speed:.3f}")
    return "".join(parts) + "Z"
