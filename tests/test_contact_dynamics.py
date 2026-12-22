"""Mechanism probes use explicit external test loads, not agent actions.

One end-cap probe clamps the roller in a bench fixture. Production v2 resets
have no mount welds, and the policy API cannot apply these loads or fixtures.
"""
import unittest

import mujoco
import numpy as np

from robot_bench.contact_dynamics import detent_force
from robot_bench.dual_yam import CASES, PARTS
from robot_bench.dual_yam_contact import ContactDualYamTask
from robot_bench.task import AssemblyError


class ContactDynamicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.s=ContactDualYamTask()
        cls.original_eq=cls.s.model.eq_data.copy()

    def setUp(self):
        self.s.model.eq_data[:]=self.original_eq
        self.s.model.opt.gravity[:]=[0,0,-9.81]

    def run_load(self,seconds,load=lambda s:None):
        for _ in range(round(seconds/self.s.model.opt.timestep)):
            self.s.physics_step(score=False,external_load=load)
        self.assertEqual(int(self.s.data.warning.number.sum()),0)

    def force(self,name,force,point=(0,0,0)):
        s=self.s;b=s.data.body(name);f=np.array(force)
        p=b.xpos+b.xmat.reshape(3,3)@point
        s.data.xfrc_applied[b.id,:3]+=f
        s.data.xfrc_applied[b.id,3:]+=np.cross(p-b.xipos,f)

    def press(self,name='roller_release_button',force=3):
        self.s.data.qfrc_applied[int(self.s.model.joint(name).dofadr[0])]+=force

    def cap_fixture(self,install=False):
        s=self.s;s.reset_case('end_cap_install' if install else 'end_cap_remove')
        s._place('roller',[-.2,-.2,.7,1,0,0,0])
        s.model.equality('mount_roller').data[3:6]=[-.05,.15,-.3]
        s.data.eq_active[s.model.equality('mount_roller').id]=1
        s.model.opt.gravity[:]=0
        if install:
            p=s.target_pose('end_cap');p[0]-=.025;s._place('end_cap',p)
        mujoco.mj_forward(s.model,s.data)

    def test_all_initial_states_are_stable_without_mount_welds(self):
        for case in CASES:
            with self.subTest(case=case):
                self.s.reset_case(case);obs=self.s.move(seconds=.55)
                self.assertFalse(obs['success'])
                self.assertFalse(obs['quality_failures'])
                self.assertEqual(obs['warnings'],0)
                for part in PARTS:
                    self.assertFalse(self.s.data.eq_active[self.s.model.equality('mount_'+part).id])

    def test_software_release_and_latch_cannot_bypass_mechanics(self):
        self.s.reset_case('roller_remove');q=self.s.data.qpos.copy()
        for method in (self.s.release,self.s.latch):
            with self.assertRaises(AssemblyError):method('roller')
        np.testing.assert_array_equal(self.s.data.qpos,q)

    def test_roller_press_must_overlap_extraction(self):
        lifts={}
        for mode in ('never','released','held'):
            self.s.reset_case('roller_remove')
            if mode=='released':
                self.run_load(.1,lambda s:self.press())
                self.run_load(.06)  # Wait for the physical spring return.
            def load(s):
                if mode=='held':self.press()
                self.force('roller',[0,0,8],(-.12,0,0))
            self.run_load(.045,load)
            lifts[mode]=self.s.connections.metrics['roller']['near_end_lift_m']
            if mode!='held':self.assertTrue(self.s.connections.roller_catch)
        self.assertLess(lifts['never'],.003)
        self.assertLess(lifts['released'],.003)
        self.assertGreater(lifts['held'],.012)

    def test_end_cap_table_drag_does_not_extract(self):
        self.s.reset_case('end_cap_remove')
        before=self.s.pose('roller')[0]
        self.run_load(.15,lambda s:self.force('roller',[5,0,0]))
        self.assertGreater(self.s.pose('roller')[0]-before,.02)
        self.assertTrue(self.s.connections.engaged['end_cap'])
        self.assertLess(abs(self.s.connections.metrics['end_cap']['axial_extraction_m']),.001)

    def test_cap_requires_axial_reaction_not_transverse_force(self):
        self.cap_fixture()
        self.run_load(.06,lambda s:self.force('end_cap',[0,8,0]))
        self.assertTrue(self.s.connections.engaged['end_cap'])
        self.assertLess(abs(self.s.connections.metrics['end_cap']['axial_extraction_m']),.003)
        self.cap_fixture()
        self.run_load(.045,lambda s:self.force('end_cap',[-12,0,0]))
        self.assertFalse(self.s.connections.engaged['end_cap'])
        self.assertGreater(self.s.connections.metrics['end_cap']['axial_extraction_m'],.025)

    def test_cap_axial_insertion_seats_without_latch_api(self):
        self.cap_fixture(install=True)
        self.run_load(.1,lambda s:self.force('end_cap',[12,0,0]))
        self.run_load(.3)
        self.assertTrue(self.s.mounted('end_cap'))
        self.assertLess(self.s.alignment('end_cap')['position_error_m'],.001)

    def test_misaligned_cap_is_not_magnetically_captured(self):
        self.cap_fixture(install=True)
        p=self.s.target_pose('end_cap');p[0]-=.017;p[1]+=.006
        self.s._place('end_cap',p);mujoco.mj_forward(self.s.model,self.s.data)
        self.s.data.xfrc_applied[:]=0;self.s.data.qfrc_applied[:]=0
        self.s.connections.apply()
        self.assertFalse(self.s.connections.engaged['end_cap'])
        np.testing.assert_array_equal(self.s.data.xfrc_applied[self.s.model.body('end_cap').id],0)

    def test_scraper_button_and_guides_resist_pulling(self):
        lifts=[]
        for pressed in (False,True):
            self.s.reset_case('scraper_remove')
            def load(s):
                if pressed:self.press('scraper_release_button')
                self.force('scraper',[0,0,5],(-.10,0,0))
            self.run_load(.12,load)
            lifts.append(self.s.connections.metrics['scraper']['lift_m'])
        self.assertLess(lifts[0],.003)
        self.assertGreater(lifts[1],.02)

    def test_lid_requires_physical_opening_then_seal_pull(self):
        gaps=[]
        for opened in (False,True):
            self.s.reset_case('water_tank_lid_remove')
            if opened:
                self.run_load(.08,lambda s:self.press('tank_lid_latch',.14))
                self.run_load(.1)
            self.run_load(.06,lambda s:self.force('water_tank_lid',[0,0,12]))
            gaps.append(self.s.connections.metrics['water_tank_lid']['seal_gap_m'])
        self.assertLess(gaps[0],.004)
        self.assertGreater(gaps[1],.015)

    def test_tank_weight_and_free_vertical_extraction(self):
        lifts=[]
        for load in (15,45):
            self.s.reset_case('water_tank_remove')
            self.run_load(.12,lambda s:self.force('water_tank',[0,0,load],(0,0,.052)))
            lifts.append(self.s.connections.metrics['water_tank']['lift_m'])
        self.assertAlmostEqual(self.s.model.body('water_tank').mass[0],2.62)
        self.assertLess(lifts[0],.001)
        self.assertGreater(lifts[1],.01)

    def test_detent_stores_and_returns_energy_without_creating_work(self):
        x=np.linspace(0,.004,2001)
        f=np.array([detent_force(t,.004,8) for t in x])
        self.assertAlmostEqual(float(np.trapezoid(f,x)),0,places=9)
        self.assertLess(float(np.trapezoid(f[:1001],x[:1001])),0)
        self.assertAlmostEqual(max(abs(f)),8,places=5)

    def test_internal_wrench_conserves_linear_and_angular_momentum(self):
        self.s.reset_case('end_cap_remove');s=self.s
        s.data.xfrc_applied[:]=0
        a=s.data.body('end_cap').xpos.copy();b=s.data.body('roller').xpos.copy()
        s.connections.pair('end_cap','roller',a,b,np.array([2,3,4]))
        force=np.zeros(3);torque=np.zeros(3)
        for name in ('end_cap','roller'):
            bid=s.model.body(name).id;w=s.data.xfrc_applied[bid]
            force+=w[:3];torque+=w[3:]+np.cross(s.data.xipos[bid],w[:3])
        np.testing.assert_allclose(force,0,atol=1e-12)
        np.testing.assert_allclose(torque,0,atol=1e-12)

    def test_symmetric_lid_reduction_preserves_four_point_wrench(self):
        s=self.s;s.reset_case('water_tank_lid_remove')
        pose=s.pose('water_tank_lid');pose[:3]+=[.001,-.002,.0005];pose[3:]=[.9998,.01,.014,0]
        s.set_pose_for_preview('water_tank_lid',pose)
        v=s._joint('water_tank_lid')[1];s.data.qvel[v:v+6]=[.01,.02,.03,.1,.2,.3]
        mujoco.mj_forward(s.model,s.data)
        c=s.connections;c.velocities={};s.data.xfrc_applied[:]=0;c.peak_force=0
        for x in (-.055,.055):
            for y in (-.09,.09):
                c.spring_point('water_tank_lid','water_tank',[x,y,0],[x,y,.165],1250,.5)
        reference=s.data.xfrc_applied.copy();peak=c.peak_force
        s.data.xfrc_applied[:]=0;c.peak_force=0;c.velocities={};c.lid_catch(5000,2)
        np.testing.assert_allclose(s.data.xfrc_applied,reference,atol=1e-11)
        self.assertAlmostEqual(c.peak_force,peak,places=10)

    def test_short_drop_is_not_accepted_as_controlled_placement(self):
        # Declared handling history isolates the landing-quality detector;
        # the falling motion and impact themselves are fully simulated.
        self.s.reset_case('end_cap_install')
        self.s._place('end_cap',[-.42,-.21,.47,1,0,0,0])
        self.s.max_grasp_duration['end_cap']=.2
        self.s.move(seconds=.25)
        self.assertIn('dropped_target',self.s.quality_failures)
        self.assertFalse(self.s.success)

    def test_cap_side_loading_increases_axial_drag(self):
        forces=[]
        for offset in (0,.001):
            self.cap_fixture()
            p=self.s.target_pose('end_cap');p[0]-=.006;p[1]+=offset
            self.s._place('end_cap',p)
            self.s.data.qvel[self.s._joint('end_cap')[1]]=-.01
            mujoco.mj_forward(self.s.model,self.s.data)
            self.s.data.xfrc_applied[:]=0;self.s.data.qfrc_applied[:]=0
            self.s.connections.apply()
            forces.append(float(self.s.data.xfrc_applied[self.s.model.body('end_cap').id,0]))
        self.assertGreater(forces[1],forces[0]+1.)


if __name__=='__main__':unittest.main()
