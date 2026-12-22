import unittest

import mujoco
import numpy as np

from robot_bench.task import ASSET_DIR, AssemblyError, VacuumTask


class MaintenanceTests(unittest.TestCase):
    def setUp(self):
        self.s = VacuumTask(ASSET_DIR.parent / "maintenance_vacuum")

    def press_and_lift_roller(self):
        s=self.s
        j=s.model.joint("roller_release_button")
        v=int(j.dofadr[0])
        s.data.qfrc_applied[v]=.35
        s.step(200)
        self.assertGreater(s.data.qpos[int(j.qposadr[0])],.002)
        s.release("roller")
        s.data.qfrc_applied[v]=0
        pose=s.target_pose("roller"); pose[2]+=.15
        s.set_pose_for_preview("roller",pose)
        return pose

    def assert_no_part_penetration(self, name, tolerance=.0002):
        s=self.s
        bid=s.model.body(name).id
        for c in s.data.contact:
            if bid in (s.model.geom_bodyid[c.geom1],s.model.geom_bodyid[c.geom2]):
                self.assertGreater(c.dist,-tolerance,
                    f"{name}: {s.model.geom(c.geom1).name} / {s.model.geom(c.geom2).name}")

    def test_scene_stability_and_initial_clearance(self):
        s=self.s
        for n in s.movable:
            self.assert_no_part_penetration(n)
        s.step(2000)
        self.assertTrue(s.observation()["assembly_complete"])
        self.assertLess(np.max(np.abs(s.data.qvel)),.01)
        self.assertEqual(int(s.data.warning.number.sum()),0)
        s.reset("disassembled")
        s.step(2000)
        self.assertTrue(s.observation()["disassembly_complete"])
        self.assertTrue(np.isfinite(s.data.qpos).all())

    def test_button_gates_release_and_springs_back(self):
        s=self.s
        with self.assertRaises(AssemblyError):
            s.release("roller")
        with self.assertRaises(AssemblyError):
            s.release("end_cap")
        self.press_and_lift_roller()
        self.assertTrue(s.mounted("end_cap"))
        np.testing.assert_allclose(s.pose("end_cap"),s.target_pose("end_cap"),atol=1e-6)
        s.step(300)
        q=int(s.model.joint("roller_release_button").qposadr[0])
        self.assertLess(s.data.qpos[q],.001)

    def test_end_cap_target_follows_lifted_rotated_roller(self):
        s=self.s
        pose=self.press_and_lift_roller()
        pose[3:]=[np.cos(.3),0,0,np.sin(.3)]
        s.set_pose_for_preview("roller",pose)
        np.testing.assert_allclose(s.pose("end_cap"),s.target_pose("end_cap"),atol=1e-6)
        np.testing.assert_allclose(s.data.site("target_end_cap").xpos,s.target_pose("end_cap")[:3],atol=1e-8)
        s.release("end_cap")
        s.set_pose_for_preview("end_cap",s.parts["end_cap"]["tray_pose_world"])
        self.assertTrue(s.removed("end_cap"))
        s.set_pose_for_preview("end_cap",s.target_pose("end_cap"))
        s.latch("end_cap")

    def test_axial_cap_path_and_reverse_assembly(self):
        s=self.s
        self.press_and_lift_roller()
        s.release("end_cap")
        cap_goal=s.target_pose("end_cap")
        for x in np.linspace(.001,.07,25):
            pose=cap_goal.copy(); pose[0]-=x
            s.set_pose_for_preview("end_cap",pose)
            self.assert_no_part_penetration("end_cap")
        s.set_pose_for_preview("end_cap",s.parts["end_cap"]["tray_pose_world"])
        s.release("scraper")
        s.set_pose_for_preview("scraper",s.parts["scraper"]["tray_pose_world"])
        with self.assertRaises(AssemblyError):
            s.latch("roller")
        for n in ("scraper","end_cap","roller"):
            s.set_pose_for_preview(n,s.target_pose(n))
            s.latch(n)
        s.step(1000)
        self.assertTrue(s.observation()["assembly_complete"])

    def test_tank_upward_extraction_and_insertion(self):
        s=self.s
        s.release("water_tank")
        goal=s.target_pose("water_tank")
        for lift in [*np.linspace(0,.24,35),*np.linspace(.24,0,35)]:
            pose=goal.copy();pose[2]+=lift
            s.set_pose_for_preview("water_tank",pose)
            self.assert_no_part_penetration("water_tank")
        s.latch("water_tank")
        self.assertTrue(s.mounted("roller"))
        self.assertTrue(s.observation()["assembly_complete"])


if __name__ == "__main__":
    unittest.main()
