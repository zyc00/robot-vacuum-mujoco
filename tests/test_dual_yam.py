import unittest
import numpy as np

from robot_bench.dual_yam import CASES, DualYamTask
from robot_bench.task import AssemblyError


class DualYamTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.task = DualYamTask()

    def test_all_resets_are_stable_and_do_not_solve_the_task(self):
        s = self.task
        for case in CASES:
            with self.subTest(case=case):
                s.reset_case(case)
                obs = s.move(seconds=1.)
                self.assertFalse(obs['success'])
                self.assertEqual(obs['warnings'], 0)
                self.assertFalse(obs['robot_contacts'])
                self.assertGreater(min([c.dist for c in s.data.contact], default=0), -.0002)

    def test_ik_never_changes_live_state(self):
        s = self.task
        s.reset_case('roller_remove')
        before = (s.data.qpos.copy(), s.data.qvel.copy(), s.data.ctrl.copy(), s.data.time)
        result = s.ik('left', [-.25, -.115, .6])
        self.assertLess(result['position_error_m'], .001)
        for original, current in zip(before[:3], (s.data.qpos, s.data.qvel, s.data.ctrl)):
            np.testing.assert_array_equal(original, current)
        self.assertEqual(before[3], s.data.time)

    def test_actions_obey_limits_and_release_gates(self):
        s = self.task
        s.reset_case('roller_remove')
        with self.assertRaises(AssemblyError):
            s.release('roller')
        with self.assertRaises(AssemblyError):
            s.release('water_tank_lid')
        for arguments in ({'left': [9] * 6}, {'right_gripper': .2}, {'seconds': float('nan')},
                          {'left': [float('nan')] * 6}):
            with self.assertRaises(ValueError):
                s.move(**arguments)
        q = s.data.qpos[s.arm_q['left']].copy()
        target = s.data.ctrl[s.arm_u['left']].copy()
        target[0] += .15
        s.move(left=target, seconds=1.)
        self.assertGreater(s.data.qpos[s.arm_q['left']][0] - q[0], .10)
        self.assertTrue(s.mounted('roller'))
        self.assertFalse(s.success)


if __name__ == '__main__':
    unittest.main()
