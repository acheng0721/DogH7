"""Check the generated foot geoms and solved friction forces with MuJoCo installed."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import mujoco
    import numpy as np
except ImportError:
    raise unittest.SkipTest("需要 MuJoCo 和 NumPy")

from tools.mujoco_dogh7 import DEFAULT_URDF_PATH, DogH7MuJoCoSim, directional_friction
from tools.omni_gait_controller import OmniVelocityCmd


class FootContactTest(unittest.TestCase):
    def test_directional_law(self):
        for x, y, expected in [(1, 0, 0.45), (0, 1, 0.45), (-1, 0, 0.15),
                               (0, -1, 0.15), (1, -1, 0.30), (0, 0, 0.30)]:
            self.assertAlmostEqual(directional_friction(x, y, 0.15, 3), expected)

    @unittest.skipUnless(Path(DEFAULT_URDF_PATH).exists(), "需要本机 DogH7 URDF")
    def test_cad_contact_forces_follow_body_yaw(self):
        sim = DogH7MuJoCoSim(friction=0.15, grip_ratio=3)
        self.assertEqual(len(sim.foot_ids), 4)
        for geom in sim.foot_ids:
            self.assertEqual(sim.model.geom_type[geom], mujoco.mjtGeom.mjGEOM_MESH)
        for _ in range(400):
            sim.step_control(OmniVelocityCmd())
        pose = sim.data.qpos.copy()
        for yaw in (0, math.pi / 2):
            for x, y, expected in [(1, 0, 0.45), (0, 1, 0.45), (-1, 0, 0.15), (0, -1, 0.15)]:
                sim.data.qpos[:] = pose
                sim.data.qpos[3:7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
                sim.data.qvel[:] = 0
                sim.data.qvel[:2] = [x * math.cos(yaw) - y * math.sin(yaw),
                                     x * math.sin(yaw) + y * math.cos(yaw)]
                sim.data.ctrl[:] = 0
                sim.data.qacc_warmstart[:] = 0
                sim._step_physics()
                force = np.zeros(6)
                total = np.zeros(3)
                for index, contact in enumerate(sim.data.contact):
                    mujoco.mj_contactForce(sim.model, sim.data, index, force)
                    total += contact.frame.reshape(3, 3).T @ force[:3]
                self.assertGreater(total[2], 0)
                self.assertAlmostEqual(np.linalg.norm(total[:2]) / total[2], expected, places=4)
                self.assertLess(np.dot(total[:2], sim.data.qvel[:2]), 0)


if __name__ == "__main__":
    unittest.main()
