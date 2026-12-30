"""MuJoCo-only comparison of support shifts on the directional-friction floor."""
import csv
import math
import sys
from dataclasses import replace

import numpy as np

from tools.omni_gait_controller import (
    BACKWARD_M_S, WALK_X_M_S, WALK_Y_M_S,
    FlatLevelingController, OmniGaitController, OmniVelocityCmd,
)
from tools.slip_benchmark import loaded_slip


class LevelingExperiment(FlatLevelingController):
    # Fore/aft and lateral amplitudes in metres, then phase lead in cycles.
    backward_shift = (0.002, -0.009, 0.09)
    left_shift = (0.003, -0.005, 0.05)
    left_half_stride_m = 0.0
    left_advance_reduction = (0.8, 0.15)


def flat_config(config):
    """Remove the front/rear difference without changing mean leg extension."""
    height = config.stand_height_m + 0.5 * config.rear_height_offset_m
    return replace(config, stand_height_m=height, rear_height_offset_m=0.0,
                   walk_height_m=config.walk_height_m - 0.5 * config.rear_height_offset_m)


def measure(sim, cmd, duration):
    sim.reset()
    model, data = sim.model, sim.data
    dt = model.opt.timestep
    for _ in range(round(0.8 / dt)):
        sim.step_control(OmniVelocityCmd())
    start = data.qpos[:2].copy()
    pads = []
    for leg in ("rl", "rr"):
        geom = model.geom("foot_col_" + leg).id
        mesh = model.geom_dataid[geom]
        first = model.mesh_vertadr[mesh]
        pads.append((geom, model.mesh_vert[first:first + model.mesh_vertnum[mesh]]))
    knee = sim.joint_info["rr_knee"][1]
    jac, force = np.zeros((3, model.nv)), np.zeros(6)
    slip = loaded = 0.0
    samples, targets = [], []
    for i in range(round(duration / dt)):
        imu, stats = sim.step_control(cmd)
        out = sim._last_out
        if i % sim._ctrl_div == 0:
            targets.append(out)
        # Lowest point of each CAD sole in world coordinates, relative to z=0.
        heights = [1000 * (data.geom_xpos[g, 2] + np.min(vertices @ data.geom_xmat[g, 6:9]))
                   for g, vertices in pads]
        samples.append((math.degrees(imu.roll_rad), math.degrees(imu.pitch_rad), *heights,
                        abs(data.qvel[knee]) * 3, abs(out.joint_vel_rad_s["RR"][0]) * 3,
                        stats["max_knee_motor_vel"], stats["max_other_motor_vel"],
                        stats["max_knee_motor_nm"], stats["max_other_motor_nm"], out.gait_phase))
        distance, time = loaded_slip(sim, jac, force)
        slip += distance
        loaded += time
    values = np.asarray(samples)
    steady = values[round(1.6 / dt):]
    if not loaded:
        raise RuntimeError("没有检测到承重足端")
    result = [
        *((data.qpos[:2] - start) / (len(samples) * dt)), math.degrees(imu.yaw_rad),
        *np.sqrt(np.mean(steady[:, :2] ** 2, axis=0)), *steady[:, 2:4].max(axis=0),
        *values[:, 4:10].max(axis=0), values[values[:, 4].argmax(), 10],
        np.count_nonzero(values[:, 4] > 9) * dt * 1000, slip / loaded * 1000,
    ]
    return result, targets


def compare_leveling(sim, duration, flat_stance=False):
    duration = 6.4 if duration is None else duration
    if not math.isfinite(duration) or duration < 2.4:
        raise ValueError("调平对比至少需要 2.4 秒")
    config = sim.controller.cfg
    profiles = [("current", OmniGaitController, config), ("experiment", LevelingExperiment, config)]
    if flat_stance:
        flat = flat_config(config)
        profiles.extend([("flat_only", OmniGaitController, flat),
                         ("flat_previous", LevelingExperiment, flat),
                         ("flat_optimized", FlatLevelingController, flat)])
    writer = csv.writer(sys.stdout)
    writer.writerow(("weak_mu", "strong_mu", "delay_ms", "direction", "mode",
                     "vx_m_s", "vy_m_s", "yaw_deg", "roll_rms_deg", "pitch_rms_deg",
                     "rl_mm", "rr_mm", "rr_motor_rad_s", "rr_target_rad_s",
                     "all_knee_rad_s", "other_rad_s", "knee_Nm", "other_Nm",
                     "rr_peak_phase", "rr_over_9_ms", "loaded_slip_mm_s"))
    for name, cmd in (("backward", OmniVelocityCmd(BACKWARD_M_S)),
                      ("left", OmniVelocityCmd(0, WALK_Y_M_S)),
                      ("forward", OmniVelocityCmd(WALK_X_M_S)),
                      ("right", OmniVelocityCmd(0, -WALK_Y_M_S))):
        for mode, controller, profile in profiles:
            sim.controller = controller(profile, sim.geom)
            result, targets = measure(sim, cmd, duration)
            if controller is OmniGaitController:
                reference = targets
            elif name in ("forward", "right") and targets != reference:
                raise RuntimeError(f"{name} 指令与同高度基准不一致")
            writer.writerow((sim.friction, sim.friction * sim.grip_ratio, sim.imu_delay_ms,
                             name, mode, *(round(float(value), 6) for value in result)))
    return 0
