"""Functional checks for physical assets and task gating (no policy evaluation)."""
import math
import unittest

import mujoco
import numpy as np

from robot_bench.task import ASSET_DIR, AssemblyError, VacuumTask


class VacuumTests(unittest.TestCase):
    def setUp(self):
        self.task = VacuumTask()

    def park(self, name):
        self.task.release(name)
        self.task.set_pose_for_preview(name, self.task.parts[name]["tray_pose_world"])

    def clear_cover(self):
        for i in range(1,5):
            self.park(f"screw_{i}")
        self.park("top_cover")

    def test_assembled_stays_aligned_under_gravity(self):
        s = self.task
        s.step(2000)
        self.assertTrue(s.observation()["assembly_complete"])
        self.assertTrue(np.isfinite(s.data.qpos).all())
        self.assertEqual(int(s.data.warning.number.sum()), 0)
        self.assertLess(max(s.alignment(n)["position_error_m"] for n in s.movable), 0.001)
        self.assertLess(np.max(np.abs(s.data.qvel)), 0.01)

    def test_disassembled_layout_is_valid_and_supported(self):
        s = self.task
        s.reset("disassembled")
        self.assertTrue(s.observation()["disassembly_complete"])
        self.assertTrue(all(c.dist > -0.0001 for c in s.data.contact))
        s.step(2000)
        self.assertTrue(np.isfinite(s.data.qpos).all())
        self.assertEqual(int(s.data.warning.number.sum()), 0)
        for n in s.movable:
            self.assertGreater(s.pose(n)[2], .38, n)
            self.assertLess(s.alignment(n)["linear_speed_m_s"], 0.05, n)

    def test_releasing_fasteners_is_not_removing_them(self):
        s = self.task
        with self.assertRaises(AssemblyError):
            s.release("top_cover")
        for i in range(1,5):
            s.release(f"screw_{i}")
        with self.assertRaises(AssemblyError):
            s.release("top_cover")
        for i in range(1,5):
            n = f"screw_{i}"
            s.set_pose_for_preview(n, s.parts[n]["tray_pose_world"])
        s.release("top_cover")
        with self.assertRaises(AssemblyError):
            s.release("battery")

    def test_latch_checks_order_pose_rotation_and_speed(self):
        s = self.task
        s.reset("disassembled")
        with self.assertRaises(AssemblyError):
            s.latch("top_cover")
        with self.assertRaises(AssemblyError):
            s.latch("screw_1")
        goal = s.target_pose("battery")
        for delta in (.004, .1):
            bad = goal.copy(); bad[0] += delta
            s.set_pose_for_preview("battery",bad)
            with self.assertRaises(AssemblyError):
                s.latch("battery")
        bad = goal.copy(); bad[3:] = [math.cos(.1),0,0,math.sin(.1)]
        s.set_pose_for_preview("battery", bad)
        with self.assertRaises(AssemblyError):
            s.latch("battery")
        s.set_pose_for_preview("battery",goal)
        _, v = s._joint("battery")
        s.data.qvel[v] = .1
        with self.assertRaises(AssemblyError):
            s.latch("battery")
        s.data.qvel[v] = 0
        s.data.qvel[v+5] = .3
        with self.assertRaises(AssemblyError):
            s.latch("battery")
        s.data.qvel[v+5] = 0
        before = s.pose("battery")
        s.latch("battery")
        np.testing.assert_array_equal(s.pose("battery"), before)

    def test_full_state_cycle_and_reset(self):
        s = self.task
        self.clear_cover()
        internal = s.parts["top_cover"]["install_after"]
        for n in internal:
            self.park(n)
        self.assertTrue(s.observation()["disassembly_complete"])
        for n in [*internal, "top_cover", "screw_1", "screw_2", "screw_3", "screw_4"]:
            s.set_pose_for_preview(n, s.target_pose(n))
            s.latch(n)
        self.assertTrue(s.observation()["assembly_complete"])
        s.step(1000)
        self.assertTrue(s.observation()["assembly_complete"])
        s.reset("disassembled")
        s.reset()
        self.assertTrue(s.observation()["assembly_complete"])

    def test_extraction_and_insertion_paths_are_clear(self):
        s = self.task
        order = ["screw_1", "screw_2", "screw_3", "screw_4", "top_cover",
                 *s.parts["top_cover"]["install_after"]]
        for n in order:
            s.release(n)
            body_id = s.model.body(n).id
            for z in np.linspace(.0005, .20, 35):
                pose = s.target_pose(n)
                pose[2] += z
                s.set_pose_for_preview(n, pose)
                for contact in s.data.contact:
                    bodies = {int(s.model.geom_bodyid[contact.geom1]), int(s.model.geom_bodyid[contact.geom2])}
                    if body_id in bodies:
                        self.assertGreater(contact.dist, -.0001,
                            f"{n} at lift {z}: {s.model.geom(contact.geom1).name}, {s.model.geom(contact.geom2).name}")
            s.set_pose_for_preview(n, s.parts[n]["tray_pose_world"])
        # Test reverse paths with parts accumulating in their final slots.
        for n in reversed(order):
            body_id = s.model.body(n).id
            for z in np.linspace(.20, .0005, 35):
                pose = s.target_pose(n); pose[2] += z
                s.set_pose_for_preview(n, pose)
                for contact in s.data.contact:
                    if body_id in (s.model.geom_bodyid[contact.geom1], s.model.geom_bodyid[contact.geom2]):
                        self.assertGreater(contact.dist, -.0001, n)
            s.set_pose_for_preview(n, s.target_pose(n))
            s.latch(n)

    def test_released_body_falls_and_contacts_table(self):
        s = self.task
        s.reset("disassembled")
        pose = np.array(s.parts["battery"]["tray_pose_world"])
        pose[2] += .12
        s.set_pose_for_preview("battery", pose)
        s.step(20)
        self.assertLess(s.pose("battery")[2], pose[2]-.002)
        s.step(800)
        self.assertAlmostEqual(s.pose("battery")[2], .4, delta=.001)
        bid = s.model.body("battery").id
        self.assertTrue(any(bid in (s.model.geom_bodyid[c.geom1],s.model.geom_bodyid[c.geom2])
                            for c in s.data.contact))

    def test_incorrect_insertion_hits_physical_guide(self):
        s = self.task
        self.clear_cover()
        s.release("battery")
        pose = s.target_pose("battery")
        pose[0] += .005
        s.set_pose_for_preview("battery",pose)
        bid = s.model.body("battery").id
        self.assertTrue(any(c.dist < -.0005 and bid in
                            (s.model.geom_bodyid[c.geom1], s.model.geom_bodyid[c.geom2])
                            for c in s.data.contact))


if __name__ == "__main__":
    unittest.main()
