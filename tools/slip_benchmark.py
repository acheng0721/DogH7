"""Repeatable flat-ground trials. Only the evaluator reads MuJoCo contact forces."""
import math
from dataclasses import replace

import mujoco
import numpy as np

from tools.omni_gait_controller import (
    BACKWARD_M_S, WALK_X_M_S, WALK_Y_M_S, OmniGaitController, OmniVelocityCmd,
)


def loaded_slip(sim, jac, force):
    """Sum tangential contact travel and loaded contact time for this step."""
    model, data = sim.model, sim.data
    dt = model.opt.timestep
    slip = loaded_time = 0.0
    for index, contact in enumerate(data.contact):
        if contact.geom1 != sim.floor_id or contact.geom2 not in sim.foot_ids:
            continue
        mujoco.mj_contactForce(model, data, index, force)
        if force[0] < 5.0:
            continue
        # Point velocity includes the rotational motion of the foot pad.
        body = model.geom_bodyid[contact.geom2]
        mujoco.mj_jac(model, data, jac, None, contact.pos, body)
        velocity = jac @ data.qvel
        slip += math.hypot(velocity[0], velocity[1]) * dt
        loaded_time += dt
    return slip, loaded_time


def measure(sim, cmd, duration):
    sim.reset()
    model, data = sim.model, sim.data
    dt = model.opt.timestep
    for _ in range(round(0.8 / dt)):
        sim.step_control(OmniVelocityCmd())

    start = data.qpos[:2].copy()
    jac = np.zeros((3, model.nv))
    force = np.zeros(6)
    slip = 0.0
    loaded_time = 0.0
    peaks = np.zeros(6)
    steps = round(duration / dt)
    for _ in range(steps):
        imu, stats = sim.step_control(cmd)
        peaks = np.maximum(peaks, [
            stats["max_knee_motor_vel"], stats["max_other_motor_vel"],
            stats["max_knee_motor_nm"], stats["max_other_motor_nm"],
            abs(math.degrees(imu.roll_rad)), abs(math.degrees(imu.pitch_rad)),
        ])
        distance, time = loaded_slip(sim, jac, force)
        slip += distance
        loaded_time += time
    if not loaded_time:
        raise RuntimeError("没有检测到承重足端")
    displacement = data.qpos[:2] - start
    return np.array([slip * 1000, slip / loaded_time * 1000,
                     *(displacement / (steps * dt)), math.degrees(imu.yaw_rad), *peaks])


def compare_slip(sim, friction, duration):
    duration = 6.4 if duration is None else duration
    if not math.isfinite(duration) or duration < 0.8:
        raise ValueError("对比时长至少为 0.8 秒")
    commands = [
        ("forward", OmniVelocityCmd(WALK_X_M_S)),
        ("left", OmniVelocityCmd(0, WALK_Y_M_S)),
        ("backward", OmniVelocityCmd(BACKWARD_M_S)),
        ("right", OmniVelocityCmd(0, -WALK_Y_M_S)),
    ]
    config = sim.controller.cfg
    print("mu,direction,mode,slip_mm,loaded_slip_mm_s,vx_m_s,vy_m_s,yaw_deg,"
          "knee_rad_s,other_rad_s,knee_Nm,other_Nm,roll_deg,pitch_deg,foot_model,mu_strong,travel_ratio")
    for mu in ([friction] if friction is not None else [1.0, 0.25, 0.15, 0.08]):
        sim.set_friction(mu)
        for direction, cmd in commands:
            profiles = (
                ("base", False, False, False),
                ("low", True, False, False),
                ("optimized", True, True, False),
                ("support", True, True, True),
                ("startup", True, True, True),
                ("slick", True, True, True),
            )
            for mode, low, directional, support in profiles:
                height = config.default_step_height(low)
                profile = replace(config, low_friction=low, step_height_m=height,
                                  directional_compensation=directional, support_compensation=support,
                                  startup_compensation=mode in ("startup", "slick"),
                                  slick_floor=mode == "slick")
                sim.controller = OmniGaitController(profile, sim.geom)
                result = measure(sim, cmd, duration)
                axis = 2 if cmd.vx_m_s else 3
                travel_ratio = result[axis] / (cmd.vx_m_s or cmd.vy_m_s)
                metrics = ",".join(f"{v:.5f}" for v in result)
                print(f"{mu:g},{direction},{mode},{metrics},{sim.foot_model},"
                      f"{mu * sim.grip_ratio:g},{travel_ratio:.5f}", flush=True)
    return 0
