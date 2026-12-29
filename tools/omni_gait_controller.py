#!/usr/bin/env python3
"""Four-leg omnidirectional trot gait and IMU attitude controller for DogH7.

Pure Python standard-library module (zero MuJoCo dependency), designed so the
exact same controller runs in MuJoCo physics simulation and later on the real
STM32H743 DogH7 hardware.

Coordinate convention (matching robot.urdf, Z-up, X-forward, Y-left):
  - Body velocity command:
      vx_m_s > 0 : walk forward (+X)
      vy_m_s > 0 : strafe left  (+Y)
      wz_rad_s > 0 : turn left / counter-clockwise (+Z)
  - IMU attitude (right-hand Z-up body frame):
      roll_rad > 0  : right side (-Y) dips down
      pitch_rad > 0 : nose (+X) dips down
      yaw_rad > 0   : heading turned left (+Z)
  - Joint angles (degrees, aligned 1:1 to robot.urdf and DogH7 hardware):
      knee      (A/D/a/d, 3:1): [-25, +65] deg (0 = URDF zero, +65 = folded stop)
      hip_pitch (B/E/b/e, 1:1): [-90,   0] deg (0 = thigh vertical down, <0 = knee backward)
      hip_roll  (C/F/c/f, 1:1): [-90, +90] deg (0 = vertical plane, >0 = abduct outward)
"""
from dataclasses import dataclass
import math
from typing import Dict, Tuple

try:
    from tools.leg_kinematics import (
        MOTOR_POSITION_LIMITS_DEG,
        RightRearLegGeometry,
        fk_right_rear,
        ik_right_rear,
    )
except ImportError:
    from leg_kinematics import (  # type: ignore
        MOTOR_POSITION_LIMITS_DEG,
        RightRearLegGeometry,
        fk_right_rear,
        ik_right_rear,
    )


LEG_ORDER: Tuple[str, ...] = ("FL", "FR", "RL", "RR")
WALK_X_M_S = 0.145
BACKWARD_M_S = -0.16
WALK_Y_M_S = 0.12
TURN_RAD_S = 0.45


@dataclass(frozen=True)
class LegSpec:
    """Kinematic mount & hardware axis mapping for one leg."""
    name: str
    hip1_x_m: float
    hip1_y_m: float
    hip2_x_m: float
    side_sign: float  # +1.0 for left legs (FL, RL), -1.0 for right legs (FR, RR)
    axis_knee: str
    axis_hip_pitch: str
    axis_hip_roll: str
    trot_phase_offset: float  # 0.0 for FL/RR pair, 0.5 for FR/RL pair


LEG_SPECS: Dict[str, LegSpec] = {
    "FL": LegSpec(
        name="FL",
        hip1_x_m=0.20865,
        hip1_y_m=0.11551,
        hip2_x_m=0.27400,
        side_sign=1.0,
        axis_knee="A",
        axis_hip_pitch="B",
        axis_hip_roll="C",
        trot_phase_offset=0.0,
    ),
    "FR": LegSpec(
        name="FR",
        hip1_x_m=0.22800,
        hip1_y_m=-0.11500,
        hip2_x_m=0.27400,
        side_sign=-1.0,
        axis_knee="D",
        axis_hip_pitch="E",
        axis_hip_roll="F",
        trot_phase_offset=0.5,
    ),
    "RL": LegSpec(
        name="RL",
        hip1_x_m=-0.22800,
        hip1_y_m=0.11500,
        hip2_x_m=-0.27400,
        side_sign=1.0,
        axis_knee="a",
        axis_hip_pitch="b",
        axis_hip_roll="c",
        trot_phase_offset=0.5,
    ),
    "RR": LegSpec(
        name="RR",
        hip1_x_m=-0.22800,
        hip1_y_m=-0.11500,
        hip2_x_m=-0.27400,
        side_sign=-1.0,
        axis_knee="d",
        axis_hip_pitch="e",
        axis_hip_roll="f",
        trot_phase_offset=0.0,
    ),
}

DEFAULT_GEOM = RightRearLegGeometry()


def fk_leg_base(
    leg_name: str,
    knee_deg: float,
    hip_pitch_deg: float,
    hip_roll_deg: float,
    geom: RightRearLegGeometry = DEFAULT_GEOM,
) -> Tuple[float, float, float]:
    """Forward kinematics: URDF/hardware joint angles [deg] -> foot position (x, y, z) in base_link [m]."""
    spec = LEG_SPECS[leg_name]
    x_local, y_rr, z_local = fk_right_rear(knee_deg, hip_pitch_deg, hip_roll_deg, geom)
    # Mirror Y for left legs because their hip1 roll axis is +X and lateral offset is +|hip_lateral_offset|.
    y_from_hip1 = -y_rr if spec.side_sign > 0.0 else y_rr
    return (spec.hip2_x_m + x_local, spec.hip1_y_m + y_from_hip1, z_local)


def ik_leg_base(
    leg_name: str,
    x_base_m: float,
    y_base_m: float,
    z_base_m: float,
    geom: RightRearLegGeometry = DEFAULT_GEOM,
) -> Tuple[float, float, float]:
    """Inverse kinematics: foot position (x, y, z) in base_link [m] -> (knee, hip_pitch, hip_roll) [deg]."""
    spec = LEG_SPECS[leg_name]
    x_local = x_base_m - spec.hip2_x_m
    y_from_hip1 = y_base_m - spec.hip1_y_m
    y_rr = -y_from_hip1 if spec.side_sign > 0.0 else y_from_hip1
    return ik_right_rear(x_local, y_rr, z_base_m, geom)


def clamp_joint_angles_deg(
    knee_deg: float,
    hip_pitch_deg: float,
    hip_roll_deg: float,
) -> Tuple[float, float, float]:
    """Clamp joint targets to exact DogH7 firmware software limits."""
    (k_lo, k_hi), (p_lo, p_hi), (r_lo, r_hi) = MOTOR_POSITION_LIMITS_DEG
    return (
        max(k_lo, min(k_hi, knee_deg)),
        max(p_lo, min(p_hi, hip_pitch_deg)),
        max(r_lo, min(r_hi, hip_roll_deg)),
    )


@dataclass
class ImuState:
    """Body attitude and angular rate (matching WtImu / MuJoCo IMU sensor)."""
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    gyro_x_rad_s: float = 0.0
    gyro_y_rad_s: float = 0.0
    gyro_z_rad_s: float = 0.0
    vx_body_m_s: float = 0.0  # Optional (sim ground-truth or state estimator; 0 if unavailable)
    vy_body_m_s: float = 0.0


@dataclass
class OmniVelocityCmd:
    """Desired omnidirectional body velocity in body frame."""
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    wz_rad_s: float = 0.0


@dataclass
class OmniGaitConfig:
    """Parameters for DogH7 omnidirectional trot gait and IMU attitude closed-loop.

    Stand height and foot clearance are in metres. The USB controller
    enforces the motor torque limits independently of trajectory generation.
    """
    stand_height_m: float = 0.240       # Nominal hip-to-foot vertical distance
    stand_x_offset_m: float = -0.020    # Foot center relative to the hip pitch axis
    stance_y_extra_m: float = 0.005     # Slight outward stance widening for extra lateral roll stability
    trot_period_s: float = 0.80         # One full gait cycle in seconds
    duty_factor: float = 0.52           # Stance fraction of each leg's cycle
    step_height_m: float = 0.028        # Peak swing height relative to nominal stance
    stance_sink_m: float = 0.000        # Extra mid-stance downward press (0 avoids knee-backward X shear)
    trot_vx_trim_m_s: float = 0.015     # Compensates tiny backward shear inherent to all-knee-backward legs
    max_vx_m_s: float = 0.25
    max_vy_m_s: float = 0.18
    max_wz_rad_s: float = 0.55
    vx_accel_m_s2: float = 0.45
    vy_accel_m_s2: float = 0.35
    wz_accel_rad_s2: float = 1.00
    cmd_deadband: float = 0.015         # Below this speed, smoothly finish step and settle into 4-leg stance
    # IMU attitude stabilization gains (Route B closed-loop)
    imu_enabled: bool = True
    roll_kp: float = 0.55               # rad -> virtual leveling angle gain
    roll_kd: float = 0.05               # rad/s -> virtual damping gain
    pitch_kp: float = 0.55
    pitch_kd: float = 0.05
    imu_lpf_hz: float = 20.0            # Low-pass cutoff on IMU leveling output (prevents high-freq chatter)
    max_attitude_dz_m: float = 0.040    # Clamp per-leg leveling height adjustment
    # Yaw stabilization (keeps straight / lateral walk from drifting)
    yaw_kp: float = 0.90
    yaw_kd: float = 0.12
    # Maximum single-step foot offset from nominal anchor
    max_step_x_m: float = 0.110
    max_step_y_m: float = 0.075
    # Initial stand-up and step-height ramp durations
    standup_duration_s: float = 0.80
    lift_ramp_s: float = 1.20           # Ramp swing height and any optional change in body height
    rear_height_offset_m: float = 0.010  # Positive extends the rear legs relative to the front pair
    walk_height_m: float = 0.250       # Taller pair's nominal height during locomotion
    knee_reserve_deg: float = 6.0     # Planned extension margin above the knee lower limit


@dataclass
class OmniStepOutput:
    """Output of one control tick: 12 joint angle targets, velocities, and diagnostics."""
    joint_deg: Dict[str, Tuple[float, float, float]]       # leg -> (knee, hip_pitch, hip_roll) deg
    joint_vel_rad_s: Dict[str, Tuple[float, float, float]] # leg -> (knee, hip_pitch, hip_roll) rad/s
    foot_pos_base: Dict[str, Tuple[float, float, float]]   # leg -> (x, y, z) in base_link m
    in_stance: Dict[str, bool]
    gait_phase: float
    is_trotting: bool
    cmd_smoothed: OmniVelocityCmd
    yaw_target_rad: float
    yaw_correction_rad_s: float
    height_shift_m: float = 0.0


def _wrap_angle_rad(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _ramp(current: float, target: float, rate: float, dt: float) -> float:
    max_delta = max(0.0, rate * dt)
    delta = target - current
    if delta > max_delta:
        return current + max_delta
    if delta < -max_delta:
        return current - max_delta
    return target


def _swing_lift(u: float) -> float:
    """Normalized swing arch with zero vertical velocity at lift-off and touchdown."""
    return math.sin(math.pi * u) ** 1.35


def _swing_sweep(u: float, duty: float) -> float:
    """Cubic Hermite sweep from -1 to +1 with stance velocity at both ends."""
    # The endpoint slope is -2 * swing_time / stance_time in swing phase units.
    # The small overtravel starts the return sweep before touchdown.
    return (2.0 * u - 1.0) * (1.0 + 2.0 * u * (1.0 - u) / duty)


class OmniGaitController:
    """Omnidirectional trot gait planner with IMU roll/pitch/yaw closed-loop stabilization."""

    def __init__(
        self,
        config: OmniGaitConfig = OmniGaitConfig(),
        geom: RightRearLegGeometry = DEFAULT_GEOM,
    ) -> None:
        self.cfg = config
        self.geom = geom
        self.phase: float = 0.0
        self.trotting: bool = False
        self.cmd_smooth = OmniVelocityCmd()
        self.yaw_target_rad: float = 0.0
        self.elapsed_s: float = 0.0
        self._roll_corr_filt: float = 0.0
        self._pitch_corr_filt: float = 0.0
        self._lift_scale: float = 0.0
        self._height_progress = 0.0
        # The knee fixes the hip-to-foot distance, including the lateral hip offset.
        beta = geom.calf_zero_angle_rad + math.radians(MOTOR_POSITION_LIMITS_DEG[0][0] + config.knee_reserve_deg)
        self._reach_sq = (geom.thigh_length_m**2 + geom.calf_length_m**2 + geom.hip_lateral_offset_m**2
                          + 2 * geom.thigh_length_m * geom.calf_length_m * math.cos(beta))
        self._prev_joint_deg: Dict[str, Tuple[float, float, float]] = {}
        self._init_nominal_angles()

    def _init_nominal_angles(self) -> None:
        self.nominal_foot: Dict[str, Tuple[float, float, float]] = {}
        self.nominal_joint_deg: Dict[str, Tuple[float, float, float]] = {}
        for leg in LEG_ORDER:
            spec = LEG_SPECS[leg]
            x0 = spec.hip2_x_m + self.cfg.stand_x_offset_m
            y0 = spec.hip1_y_m + spec.side_sign * (
                abs(self.geom.hip_lateral_offset_m) + self.cfg.stance_y_extra_m
            )
            z0 = -self.cfg.stand_height_m
            if leg in ("RL", "RR"):
                z0 -= self.cfg.rear_height_offset_m
            self.nominal_foot[leg] = (x0, y0, z0)
            self.nominal_joint_deg[leg] = clamp_joint_angles_deg(
                *ik_leg_base(leg, x0, y0, z0, self.geom)
            )

    def reset(self, initial_yaw_rad: float = 0.0) -> None:
        self.phase = 0.0
        self.trotting = False
        self.cmd_smooth = OmniVelocityCmd()
        self.yaw_target_rad = initial_yaw_rad
        self.elapsed_s = 0.0
        self._roll_corr_filt = 0.0
        self._pitch_corr_filt = 0.0
        self._lift_scale = 0.0
        self._height_progress = 0.0
        self._prev_joint_deg.clear()

    def nominal_stance_angles_deg(self) -> Dict[str, Tuple[float, float, float]]:
        return dict(self.nominal_joint_deg)

    def step(
        self,
        dt_s: float,
        cmd: OmniVelocityCmd,
        imu: ImuState,
        always_trot: bool = False,
    ) -> OmniStepOutput:
        """Advance gait phase and compute 12-axis joint targets for one control tick."""
        dt = max(1e-5, float(dt_s))
        self.elapsed_s += dt

        # Clamp and smoothly ramp velocity commands.
        vx_tgt = max(-self.cfg.max_vx_m_s, min(self.cfg.max_vx_m_s, cmd.vx_m_s))
        vy_tgt = max(-self.cfg.max_vy_m_s, min(self.cfg.max_vy_m_s, cmd.vy_m_s))
        wz_tgt = max(-self.cfg.max_wz_rad_s, min(self.cfg.max_wz_rad_s, cmd.wz_rad_s))

        self.cmd_smooth = OmniVelocityCmd(
            vx_m_s=_ramp(self.cmd_smooth.vx_m_s, vx_tgt, self.cfg.vx_accel_m_s2, dt),
            vy_m_s=_ramp(self.cmd_smooth.vy_m_s, vy_tgt, self.cfg.vy_accel_m_s2, dt),
            wz_rad_s=_ramp(self.cmd_smooth.wz_rad_s, wz_tgt, self.cfg.wz_accel_rad_s2, dt),
        )

        # Before the phase update, trotting still describes the previous tick.
        # Follow yaw through standstill and the first step, then hold that heading
        # until a requested turn or a completed stop at double support.
        wz_corr = 0.0
        if not self.trotting or abs(self.cmd_smooth.wz_rad_s) > 0.02:
            self.yaw_target_rad = _wrap_angle_rad(imu.yaw_rad)
        elif self.cfg.imu_enabled:
            yaw_err = _wrap_angle_rad(self.yaw_target_rad - imu.yaw_rad)
            wz_corr = self.cfg.yaw_kp * yaw_err - self.cfg.yaw_kd * imu.gyro_z_rad_s
            wz_corr = max(-0.45, min(0.45, wz_corr))
        wz_eff = self.cmd_smooth.wz_rad_s + wz_corr

        # Determine whether to trot or smoothly settle to 4-foot stance.
        speed_mag = (
            abs(self.cmd_smooth.vx_m_s)
            + abs(self.cmd_smooth.vy_m_s)
            + 0.35 * abs(self.cmd_smooth.wz_rad_s)
        )
        want_trot = always_trot or (speed_mag > self.cfg.cmd_deadband)
        if want_trot:
            self.trotting = True

        prev_phase = self.phase
        if self.trotting:
            self.phase = (self.phase + dt / self.cfg.trot_period_s) % 1.0
            # If user commanded stop, finish the active half-cycle and settle at double-support.
            if not want_trot:
                crossed_zero = prev_phase > self.phase
                crossed_half = (prev_phase < 0.5) and (self.phase >= 0.5)
                if crossed_zero or crossed_half:
                    self.trotting = False
                    self.phase = 0.0
        ramp_rate = 1.0 / max(0.05, self.cfg.lift_ramp_s)
        if self.trotting and want_trot:
            self._lift_scale = min(1.0, self._lift_scale + ramp_rate * dt)
        elif not self.trotting:
            self._lift_scale = 0.0

        # Hold height through the last swing. Lower only after all feet are down.
        # Reverse an interrupted transition from its current height.
        if want_trot or not self.trotting:
            self._height_progress = _ramp(self._height_progress, float(want_trot), ramp_rate, dt)
        t = self._height_progress
        taller_stand = self.cfg.stand_height_m + max(0.0, self.cfg.rear_height_offset_m)
        height_shift = (self.cfg.walk_height_m - taller_stand) * t * t * (3.0 - 2.0 * t)

        # IMU roll/pitch leveling angles (Route B closed-loop) with gentle first-order LPF.
        if self.cfg.imu_enabled:
            roll_corr_raw = -(self.cfg.roll_kp * imu.roll_rad + self.cfg.roll_kd * imu.gyro_x_rad_s)
            pitch_corr_raw = -(self.cfg.pitch_kp * imu.pitch_rad + self.cfg.pitch_kd * imu.gyro_y_rad_s)
        else:
            roll_corr_raw = 0.0
            pitch_corr_raw = 0.0
        rc = 1.0 / (2.0 * math.pi * max(1.0, self.cfg.imu_lpf_hz))
        alpha = dt / (rc + dt)
        self._roll_corr_filt += alpha * (roll_corr_raw - self._roll_corr_filt)
        self._pitch_corr_filt += alpha * (pitch_corr_raw - self._pitch_corr_filt)
        roll_corr = self._roll_corr_filt
        pitch_corr = self._pitch_corr_filt

        t_stance = self.cfg.trot_period_s * self.cfg.duty_factor
        duty = self.cfg.duty_factor
        swing_frac = 1.0 - duty

        joint_deg: Dict[str, Tuple[float, float, float]] = {}
        joint_vel_rad_s: Dict[str, Tuple[float, float, float]] = {}
        foot_pos_base: Dict[str, Tuple[float, float, float]] = {}
        in_stance: Dict[str, bool] = {}

        for leg in LEG_ORDER:
            spec = LEG_SPECS[leg]
            x0, y0, z0 = self.nominal_foot[leg]

            # Per-leg leveling height adjustment from IMU roll & pitch.
            # roll > 0 (right drops) -> roll_corr < 0 -> for y0 < 0, -y0 * roll_corr < 0 (extend right leg down).
            # pitch > 0 (nose drops) -> pitch_corr < 0 -> for x0 > 0, +x0 * pitch_corr < 0 (extend front leg down).
            dz_imu = -y0 * roll_corr + x0 * pitch_corr
            dz_imu = max(-self.cfg.max_attitude_dz_m, min(self.cfg.max_attitude_dz_m, dz_imu))

            if not self.trotting:
                dx = 0.0
                dy = 0.0
                dz = dz_imu
                stance_flag = True
            else:
                # Omnidirectional foot velocity under this hip due to (vx, vy, wz).
                v_leg_x = (self.cmd_smooth.vx_m_s + self.cfg.trot_vx_trim_m_s) - wz_eff * y0
                v_leg_y = self.cmd_smooth.vy_m_s + wz_eff * x0

                # Half-stride amplitude from nominal anchor.
                hx = max(-self.cfg.max_step_x_m, min(self.cfg.max_step_x_m, 0.5 * t_stance * v_leg_x))
                hy = max(-self.cfg.max_step_y_m, min(self.cfg.max_step_y_m, 0.5 * t_stance * v_leg_y))

                leg_phase = (self.phase + spec.trot_phase_offset) % 1.0
                if leg_phase < duty:
                    # Stance phase: sweep foot backward from +h to -h at ground level.
                    u = leg_phase / duty
                    dx = hx * (1.0 - 2.0 * u)
                    dy = hy * (1.0 - 2.0 * u)
                    dz = dz_imu - (self.cfg.stance_sink_m * self._lift_scale) * math.sin(math.pi * u)
                    stance_flag = True
                else:
                    u = (leg_phase - duty) / swing_frac
                    sweep = _swing_sweep(u, duty)
                    dx = max(-self.cfg.max_step_x_m, min(self.cfg.max_step_x_m, hx * sweep))
                    dy = max(-self.cfg.max_step_y_m, min(self.cfg.max_step_y_m, hy * sweep))
                    eff_step_h = self.cfg.step_height_m * self._lift_scale
                    # Match stance leveling at both ends, taper to 35% at the apex.
                    lift = _swing_lift(u)
                    dz = eff_step_h * lift + (1.0 - 0.65 * lift) * dz_imu
                    stance_flag = False

            fx = x0 + dx
            fy = y0 + dy
            # Keep horizontal placement and trim only excess downward reach before IK.
            depth_sq = self._reach_sq - (fx - spec.hip2_x_m)**2 - (fy - spec.hip1_y_m)**2
            fz = max(z0 - height_shift + dz, -math.sqrt(max(0.0, depth_sq)))

            try:
                raw_angles = ik_leg_base(leg, fx, fy, fz, self.geom)
            except ValueError:
                # Safe fallback if combined step + IMU adjustment approaches workspace boundary.
                fx = x0 + 0.5 * dx
                fy = y0 + 0.5 * dy
                fz = max(-0.310, min(-0.150, fz))
                raw_angles = ik_leg_base(leg, fx, fy, fz, self.geom)

            clamped = clamp_joint_angles_deg(*raw_angles)
            joint_deg[leg] = clamped
            foot_pos_base[leg] = (fx, fy, fz)
            in_stance[leg] = stance_flag

            prev = self._prev_joint_deg.get(leg)
            if prev is None:
                joint_vel_rad_s[leg] = (0.0, 0.0, 0.0)
            else:
                joint_vel_rad_s[leg] = (
                    math.radians(clamped[0] - prev[0]) / dt,
                    math.radians(clamped[1] - prev[1]) / dt,
                    math.radians(clamped[2] - prev[2]) / dt,
                )
            self._prev_joint_deg[leg] = clamped

        return OmniStepOutput(
            joint_deg=joint_deg,
            joint_vel_rad_s=joint_vel_rad_s,
            foot_pos_base=foot_pos_base,
            in_stance=in_stance,
            gait_phase=self.phase,
            is_trotting=self.trotting,
            cmd_smoothed=self.cmd_smooth,
            yaw_target_rad=self.yaw_target_rad,
            yaw_correction_rad_s=wz_corr,
            height_shift_m=height_shift,
        )

    @staticmethod
    def format_usb_mit_frame(joint_deg: Dict[str, Tuple[float, float, float]]) -> str:
        """Format 12-axis MIT PD command string compatible with DogH7 USB CDC protocol."""
        parts = []
        for leg in LEG_ORDER:
            spec = LEG_SPECS[leg]
            knee, pitch, roll = joint_deg[leg]
            parts.append(f"{spec.axis_knee}L{knee:.2f}")
            parts.append(f"{spec.axis_hip_pitch}L{pitch:.2f}")
            parts.append(f"{spec.axis_hip_roll}L{roll:.2f}")
        parts.append("Z")
        return "".join(parts)
