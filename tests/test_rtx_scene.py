import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

try:
    from pxr import Usd, UsdGeom, UsdShade
    from robot_bench.rtx_scene import build_scene, matrix
except ImportError:
    Usd = None

from robot_bench.dual_yam import DualYamTask


@unittest.skipIf(Usd is None, 'USD authoring dependency is optional')
class RTXSceneTests(unittest.TestCase):
    def test_articulated_body_world_transforms_match_mujoco(self):
        s = DualYamTask()
        s.reset_case('water_tank_lid_remove')
        pose = s.pose('water_tank')
        pose[3:] = [np.cos(.2), 0, 0, np.sin(.2)]
        s.set_pose_for_preview('water_tank', pose)
        s.data.joint('tank_lid_latch').qpos[0] = .8
        s.data.qpos[s.arm_q['left'][0]] += .2
        mujoco.mj_forward(s.model, s.data)
        before = s.data.qpos.copy()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scene.usda'
            mapping = build_scene(s, path)
            stage = Usd.Stage.Open(str(path))
            cache = UsdGeom.XformCache()
            self.assertEqual(len(mapping), s.model.nbody-1)
            for name, prim_path in mapping.items():
                body = s.data.body(name)
                actual = np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(prim_path)))
                np.testing.assert_allclose(actual, matrix(body.xpos, body.xmat), atol=1e-8, err_msg=name)
            for name, ior in [('tank_polymer', 1.47), ('clear_water', 1.333)]:
                mat = UsdShade.Material(stage.GetPrimAtPath(f'/World/Vacuum/_materials/{name}'))
                self.assertTrue(mat.GetSurfaceOutput('mdl').HasConnectedSource())
                shader = UsdShade.Shader(stage.GetPrimAtPath(str(mat.GetPath())+'/RTXGlass'))
                self.assertAlmostEqual(shader.GetInput('glass_ior').Get(), ior, places=6)
        np.testing.assert_array_equal(s.data.qpos, before)


if __name__ == '__main__':
    unittest.main()
