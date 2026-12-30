"""Offline MuJoCo replay of 029560ec…mp4 and omni_20261230_175028_476139.csv.

Run with the simulation Python: python -m tools.tile_replay --all-scenes
The candidate shares the host --slick-floor controller. "current" is the previous baseline.
"""
import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from tools.mujoco_dogh7 import DogH7MuJoCoSim, JOINT_GEAR_RATIOS
from tools.omni_gait_controller import (
    BACKWARD_M_S, LEG_ORDER, WALK_X_M_S, WALK_Y_M_S,
    FlatLevelingController, OmniGaitConfig, OmniGaitController, OmniVelocityCmd, TileController,
)
from tools.sim_leveling import flat_config
from tools.slip_benchmark import loaded_slip


# Start, key-up and next start (video seconds). Keep momentum through the stops.
SEQUENCE = (
    ("forward", 2.19, 5.44, 6.35, OmniVelocityCmd(WALK_X_M_S)),
    ("back", 6.35, 10.01, 10.97, OmniVelocityCmd(BACKWARD_M_S)),
    ("left", 10.97, 13.68, 14.82, OmniVelocityCmd(0, WALK_Y_M_S)),
    ("right", 14.82, 18.10, 20.40, OmniVelocityCmd(0, -WALK_Y_M_S)),
)


@dataclass(frozen=True)
class Scene:
    weak: float
    strong: float
    base_x_mm: float
    base_y_mm: float
    angular_damping: float
    delay_ms: int


# Effective fits, not measurements of the floor, the tether or the centre of mass.
SCENES = {
    "tile": Scene(.10, .16, 25, -45, 17, 10),
    "light_bias": Scene(.08, .20, 15, -25, 12, 6),
    "slick": Scene(.04, .45, 0, 0, 0, 6),
    "high_grip": Scene(.13, .21, 35, -45, 15, 14),
    "long_delay": Scene(.09, .16, 20, -40, 18, 20),
    "low_bias": Scene(.12, .18, 0, -20, 10, 8),
}


def controller(mode):
    cfg = OmniGaitConfig.usb_defaults(low_friction=True, slick_floor=True, step_height_m=.026)
    if mode == "video":
        return OmniGaitController(cfg)
    return {"current": FlatLevelingController, "candidate": TileController}[mode](flat_config(cfg))


class TileSim(DogH7MuJoCoSim):
    tare = (0., 0., 0.)

    def __init__(self):
        super().__init__(foot_model="mesh")
        m = self.model
        self.knees = [self.joint_info[leg.lower() + "_knee"][1] for leg in LEG_ORDER]
        self.pads = []
        for leg in ("rl", "rr"):
            g = m.geom("foot_col_" + leg).id
            mesh = m.geom_dataid[g]
            start = m.mesh_vertadr[mesh]
            self.pads.append((g, m.mesh_vert[start:start + m.mesh_vertnum[mesh]]))

    def configure(self, scene):
        m = self.model
        self.set_friction(scene.weak)
        self.grip_ratio = scene.strong / scene.weak
        self.imu_delay_ms = scene.delay_ms
        self._imu_delay_steps = round(scene.delay_ms / (1000 * m.opt.timestep))
        m.body_mass[self.base_id] = 5.
        m.body_ipos[self.base_id, :2] = np.array([scene.base_x_mm, scene.base_y_mm]) / 1000
        m.dof_damping[:2] = (60., 10.) if scene.angular_damping else (0., 0.)
        m.dof_damping[3:5] = scene.angular_damping
        m.dof_armature[6:] = .007 if scene.angular_damping else .012
        m.geom_solref[[*self.foot_ids, self.floor_id], 0] = .014 if scene.angular_damping else .015
        mujoco.mj_setConst(m, self.data)

    def read_imu(self):
        imu = super().read_imu()
        imu.roll_rad -= self.tare[0]
        imu.pitch_rad -= self.tare[1]
        imu.yaw_rad -= self.tare[2]
        return imu

    def prepare(self, ctrl):
        self.controller = ctrl
        self.tare = (0., 0., 0.)
        self.reset()
        enabled = ctrl.cfg.imu_enabled
        ctrl.cfg.imu_enabled = False
        for _ in range(round(.8 / self.model.opt.timestep)):
            self.step_control(OmniVelocityCmd())
        imu = self.read_imu()
        self.tare = imu.roll_rad, imu.pitch_rad, imu.yaw_rad
        ctrl.cfg.imu_enabled = enabled
        ctrl.reset()
        self._imu_hist = [self.read_imu()] * (self._imu_delay_steps + 1)

    def segment(self, cmd, duration, stop, poses=None):
        d, dt = self.data, self.model.opt.timestep
        start = d.qpos[:2].copy()
        heading = self.read_imu().yaw_rad
        jac, force = np.zeros((3, self.model.nv)), np.zeros(6)
        samples = []
        slip = loaded = 0.
        steps = round(duration / dt)
        for i in range(steps + round(stop / dt)):
            if poses is not None:
                poses.append(d.qpos.copy())
            imu, stats = self.step_control(cmd if i < steps else OmniVelocityCmd())
            ds, t = loaded_slip(self, jac, force)
            slip += ds
            loaded += t
            heights = [1000 * (d.geom_xpos[g, 2] + np.min(v @ d.geom_xmat[g, 6:9]))
                       for g, v in self.pads]
            samples.append([math.degrees(imu.roll_rad), math.degrees(imu.pitch_rad), *heights,
                            *abs(d.qvel[self.knees]) * JOINT_GEAR_RATIOS[0],
                            stats["max_other_motor_vel"], stats["max_knee_motor_nm"],
                            stats["max_other_motor_nm"]])
        if not loaded:
            raise RuntimeError("No loaded pads in replay")
        values = np.asarray(samples)
        steady = values[round(.85 / dt):steps]
        dx, dy = d.qpos[:2] - start
        c, s = math.cos(heading), math.sin(heading)
        return [c*dx + s*dy, c*dy - s*dx, math.degrees(self.read_imu().yaw_rad - heading),
                *np.sqrt(np.mean(steady[:, :2]**2, axis=0)), *steady[:, 2:4].max(axis=0),
                *values[:, 4:].max(axis=0), 1000 * slip / loaded]

    def replay(self, ctrl, poses=None):
        self.prepare(ctrl)
        for _ in range(round(SEQUENCE[0][1] / self.model.opt.timestep)):
            if poses is not None:
                poses.append(self.data.qpos.copy())
            self.step_control(OmniVelocityCmd())
        results = {}
        for name, start, release, end, cmd in SEQUENCE:
            if ctrl.trotting:
                raise RuntimeError("This replay requires full stops between runs")
            results[name] = self.segment(cmd, release-start, end-release, poses)
        return results


FIELDS = ("dx_m", "dy_m", "yaw_deg", "roll_rms_deg", "pitch_rms_deg", "rl_mm", "rr_mm",
          "A_rad_s", "D_rad_s", "a_rad_s", "d_rad_s", "other_rad_s", "knee_Nm", "other_Nm",
          "loaded_slip_mm_s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all-scenes", action="store_true")
    parser.add_argument("--release-test", action="store_true",
                        help="Also sweep 16 key-up phases for backward and left motion.")
    parser.add_argument("--out", type=Path, default=Path("build/tile_replay"))
    parser.add_argument("--poses", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    sim = TileSim()
    scenes = list(SCENES) if args.all_scenes else ["tile"]
    with (args.out / "replay.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["scene", "mode", "direction", *FIELDS])
        for scene in scenes:
            sim.configure(SCENES[scene])
            for mode in ("video", "current", "candidate"):
                poses = [] if scene == "tile" and args.poses else None
                for name, row in sim.replay(controller(mode), poses).items():
                    writer.writerow([scene, mode, name, *np.round(row, 6)])
                if poses is not None:
                    np.save(args.out / (mode + ".npy"), poses)
    print(args.out / "replay.csv")
    if args.release_test:
        with (args.out / "release.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["scene", "direction", "mode", "duration", *FIELDS])
            for scene in scenes:
                sim.configure(SCENES[scene])
                for name, _, _, _, cmd in SEQUENCE[1:3]:
                    for mode in ("current", "candidate"):
                        for phase in range(16):
                            duration = round(3.31 + .05 * phase, 2)
                            sim.prepare(controller(mode))
                            row = sim.segment(cmd, duration, .96)
                            writer.writerow([scene, name, mode, duration, *np.round(row, 5)])
        print(args.out / "release.csv")


if __name__ == "__main__":
    main()
