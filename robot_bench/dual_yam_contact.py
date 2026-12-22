"""Versioned, force-driven YAM maintenance tasks; the v1 evaluator stays frozen."""
from __future__ import annotations

import json
import math

import mujoco
import numpy as np

from robot_bench.contact_dynamics import CONFIG, Connections, contact_scene_xml, load_config
from robot_bench.dual_yam import ARMS, CASES, HOME, PARTS, DualYamTask
from robot_bench.task import ASSET_DIR, AssemblyError, VacuumTask


class ContactDualYamTask(DualYamTask):
    def __init__(self, config_path=CONFIG, config=None):
        self.config = load_config(config_path) if config is None else config
        self.asset_dir = ASSET_DIR.parent / 'maintenance_vacuum'
        self.manifest = json.loads((self.asset_dir / 'manifest.json').read_text())
        self.parts = self.manifest['parts']
        self.movable = tuple(n for n,p in self.parts.items() if not p['fixed'])
        self.model = mujoco.MjModel.from_xml_string(contact_scene_xml(self.config))
        self.data = mujoco.MjData(self.model)
        self.scratch = mujoco.MjData(self.model)
        self.arm_q = {s: np.array([int(self.model.joint(f'{s}_joint{i}').qposadr[0]) for i in range(1,7)]) for s in ARMS}
        self.arm_v = {s: np.array([int(self.model.joint(f'{s}_joint{i}').dofadr[0]) for i in range(1,7)]) for s in ARMS}
        self.arm_u = {s: np.array([self.model.actuator(f'{s}_joint{i}').id for i in range(1,7)]) for s in ARMS}
        self._pad_pairs=[tuple(f'{a}_{f}_pad' for f in ('left','right')) for a in ARMS]
        pads={name for pair in self._pad_pairs for name in pair}
        self._geom_meta=[]
        for gid in range(self.model.ngeom):
            name=self.model.geom(gid).name
            body=self.model.body(int(self.model.geom_bodyid[gid])).name
            part={'tank_lid_latch':'water_tank_lid','scraper_release_button':'scraper'}.get(body,body)
            self._geom_meta.append((part if part in PARTS else None,name if name in pads else None,
                                    body in ('world','chassis','station') or name=='workbench'))
        self.case = None
        self.frame_hook = None
        self.connections = Connections(self,self.config)
        self._clear_metrics()
        self.reset()

    def _clear_metrics(self):
        self.ever_removed = False
        self.success_since = None
        self.success = False
        self.trace = []
        self.quality_failures = set()
        self.grasp_duration = dict.fromkeys(PARTS,0.)
        self.max_grasp_duration = dict.fromkeys(PARTS,0.)
        self.unsupported = dict.fromkeys(PARTS,0.)
        self.contact_state = {}
        self.maximum_tank_tilt = 0.
        self._penetration_duration = 0.
        self._incoming_target_vz = 0.

    def reset(self, mode='assembled'):
        if mode != 'assembled':
            raise ValueError('Use reset_case for declared contact-v2 initial conditions')
        self.case = None
        self.connections.reset()
        self._clear_metrics()
        mujoco.mj_resetData(self.model,self.data)
        for side in ARMS:
            self.data.qpos[self.arm_q[side]] = HOME
            self.data.ctrl[self.arm_u[side]] = HOME
            for finger in ('left_finger','right_finger'):
                self.data.joint(f'{side}_{finger}').qpos[0] = .035
            self.data.ctrl[self.model.actuator(f'{side}_gripper').id] = .035
        mujoco.mj_forward(self.model,self.data)
        return self.observation()

    def _place(self,name,pose):
        # Reset-only helper; carry children according to the declared assembly,
        # not the old weld bit, which is permanently disabled in v2.
        VacuumTask.set_pose_for_preview(self,name,pose,carry_children=False)
        child = {'roller':'end_cap','water_tank':'water_tank_lid'}.get(name)
        if child:
            VacuumTask.set_pose_for_preview(self,child,self.target_pose(child),carry_children=False)

    def reset_case(self,case):
        if case not in CASES: raise ValueError(f'Unknown case: {case}')
        self.reset()
        part,operation = case.rsplit('_',1)
        if part in ('end_cap','scraper') or (part=='roller' and operation=='install'):
            self.connections.engaged['roller'] = False
            self.connections.roller_catch = False
            self._place('roller',[-.22,-.29,.428,1,0,0,0])
        if part=='water_tank_lid' or (part=='water_tank' and operation=='install'):
            self._place('water_tank',[.10,-.20,.402,1,0,0,0])
        if operation=='install':
            poses={'roller':[-.22,-.29,.428,1,0,0,0], 'end_cap':[-.42,-.21,.422,1,0,0,0],
                   'scraper':[-.20,-.24,.414,1,0,0,0], 'water_tank':[.10,-.20,.402,1,0,0,0],
                   'water_tank_lid':[.30,-.18,.455,1,0,0,0]}
            if part in self.connections.engaged: self.connections.engaged[part]=False
            if part=='scraper': self.connections.scraper_catch=False
            self._place(part,poses[part])
        mujoco.mj_forward(self.model,self.data)
        for _ in range(round(.5/self.model.opt.timestep)):
            self.physics_step(score=False)
        self.data.time=0
        self.case=case
        self._clear_metrics()
        self.connections.peak_force=0.
        self._record()
        return self.observation()

    def release(self,name):
        raise AssemblyError('contact-v2 has no release event: hold the physical button/clip and extract through contacts')

    def latch(self,name):
        raise AssemblyError('contact-v2 has no latch event: align, insert and physically close the catch')

    def mounted(self,name):
        self._check_name(name)
        aligned = self.alignment(name)
        seated = aligned['position_error_m'] < .003 and aligned['orientation_error_rad'] < math.radians(8)
        c=self.connections
        if name=='roller': return bool(seated and c.roller_catch and c.engaged[name])
        if name=='scraper': return bool(seated and c.scraper_catch and c.engaged[name])
        if name=='end_cap':
            # A circular axle permits spin; only its axial alignment matters.
            axis=np.dot(self.data.body(name).xmat.reshape(3,3)[:,0],self.data.body('roller').xmat.reshape(3,3)[:,0])
            return bool(aligned['position_error_m']<.0015 and axis>math.cos(math.radians(8)) and c.engaged[name]
                        and abs(c.metrics.get(name,{}).get('axial_extraction_m',0))<.0015)
        if name=='water_tank': return bool(seated)
        return bool(seated and c.engaged[name] and self.data.joint('tank_lid_latch').qpos[0]<self.config[name]['latch_closed_rad'])

    def removed(self,name):
        c=self.connections
        if name=='end_cap':
            m=c.metrics.get(name,{})
            return bool(not c.engaged[name] and m.get('axial_extraction_m',0)>.025)
        if name=='roller' and (c.roller_catch or c.engaged[name]): return False
        if name=='scraper' and (c.scraper_catch or c.engaged[name]): return False
        if name=='water_tank_lid' and c.engaged[name]: return False
        return VacuumTask.removed(self,name)

    def physics_step(self,score=True,external_load=None):
        # Split-step computes fresh contact/velocity data before passive forces.
        if score and self.case:
            target=self.case.rsplit('_',1)[0]
            self._incoming_target_vz=float(self.data.qvel[self._joint(target)[1]+2])
        mujoco.mj_step1(self.model,self.data)
        self.data.xfrc_applied[:]=0
        self.data.qfrc_applied[:]=0
        self.connections.apply()
        if external_load is not None: external_load(self)
        mujoco.mj_step2(self.model,self.data)
        if score and self.case: self._quality()

    def _quality(self):
        dt=self.model.opt.timestep
        state={n:{'pads':set(),'support':False,'normal_force_n':0.} for n in PARTS}
        for i,c in enumerate(self.data.contact):
            meta=(self._geom_meta[c.geom1],self._geom_meta[c.geom2])
            if meta[0][0] is None and meta[1][0] is None:continue
            force=np.zeros(6); mujoco.mj_contactForce(self.model,self.data,i,force)
            if force[0]<.15: continue
            for j,(part,_,_) in enumerate(meta):
                if part is None: continue
                other=1-j
                state[part]['normal_force_n']+=float(force[0])
                if meta[other][1]:
                    state[part]['pads'].add(meta[other][1])
                if meta[other][2]:
                    state[part]['support']=True
        for part,contacts in state.items():
            grasp=any(all(pad in contacts['pads'] for pad in pair) for pair in self._pad_pairs)
            contacts['grasped']=grasp
            self.grasp_duration[part]=self.grasp_duration[part]+dt if grasp else 0.
            self.max_grasp_duration[part]=max(self.max_grasp_duration[part],self.grasp_duration[part])
            contacts['pads']=sorted(contacts['pads'])
        self.contact_state=state
        tank=self.data.body('water_tank').xmat.reshape(3,3)
        tilt=math.degrees(math.acos(np.clip(tank[2,2],-1,1)))
        self.maximum_tank_tilt=max(self.maximum_tank_tilt,tilt)
        if self.case.startswith('water_tank') and tilt>self.config['quality']['maximum_tank_tilt_deg']:
            self.quality_failures.add('tank_tilt')
        part=self.case.rsplit('_',1)[0]
        if (self.max_grasp_duration[part]>.06 and not state[part]['grasped'] and state[part]['support']
                and self.unsupported[part]>.015 and self._incoming_target_vz<-.2):
            self.quality_failures.add('dropped_target')
        if self.max_grasp_duration[part]>.06 and not state[part]['grasped'] and not state[part]['support'] and not self.mounted(part):
            self.unsupported[part]+=dt
            if self.unsupported[part]>self.config['quality']['maximum_unsupported_flight_s']:
                self.quality_failures.add('dropped_target')
        else: self.unsupported[part]=0.
        if self.connections.peak_force>self.config['quality']['maximum_coupling_force_n']:
            self.quality_failures.add('connection_overload')
        penetration=max((-c.dist for c in self.data.contact),default=0.)
        self._penetration_duration=self._penetration_duration+dt if penetration>self.config['quality']['maximum_penetration_m'] else 0.
        if self._penetration_duration>.02: self.quality_failures.add('excessive_penetration')

    def _record(self):
        if self.case:
            part,op=self.case.rsplit('_',1)
            self.ever_removed |= self.removed(part)
            a=self.alignment(part)
            evidence=self.max_grasp_duration[part]>=self.config['quality']['grasp_evidence_s']
            if part=='end_cap': evidence |= self.max_grasp_duration['roller']>=self.config['quality']['grasp_evidence_s']
            if op=='remove':
                controlled=self.contact_state.get(part,{}).get('grasped',False) or self.contact_state.get(part,{}).get('support',False)
                goal=self.removed(part) and self.pose(part)[2]>.395 and a['linear_speed_m_s']<.08 and controlled and evidence
            else:
                goal=self.mounted(part) and a['linear_speed_m_s']<.02 and a['angular_speed_rad_s']<.1 and evidence
                goal &= not self.contact_state.get(part,{}).get('grasped',False)
            healthy=np.isfinite(self.data.qpos).all() and not self.data.warning.number.sum() and not self.quality_failures
            if goal and healthy:
                if self.success_since is None: self.success_since=self.data.time
                self.success=self.data.time-self.success_since>=self.config['quality']['hold_s']
            else:
                self.success_since=None
                self.success=False
        self.trace.append((float(self.data.time),self.data.qpos.copy(),self.data.ctrl.copy(),self.data.eq_active.copy()))

    def move(self,left=None,right=None,left_gripper=None,right_gripper=None,seconds=1.):
        seconds=float(seconds)
        if not math.isfinite(seconds) or not .02<=seconds<=6: raise ValueError('seconds must be between .02 and 6')
        initial=self.data.ctrl.copy(); target=initial.copy()
        for s,q,grip in zip(ARMS,(left,right),(left_gripper,right_gripper)):
            if q is not None:
                q=np.asarray(q,dtype=float); limits=self.model.actuator_ctrlrange[self.arm_u[s]]
                if q.shape!=(6,) or not np.isfinite(q).all() or np.any(q<limits[:,0]) or np.any(q>limits[:,1]):
                    raise ValueError('Expected six finite joint targets within limits')
                if np.max(abs(q-initial[self.arm_u[s]]))/seconds>1.5: raise ValueError('Command exceeds 1.5 rad/s')
                target[self.arm_u[s]]=q
            if grip is not None:
                if not math.isfinite(grip) or not -.005<=grip<=.0475: raise ValueError('Invalid gripper target')
                target[self.model.actuator(f'{s}_gripper').id]=grip
        for i in range(round(seconds/self.model.opt.timestep)):
            self.data.ctrl[:]=initial+(target-initial)*min(1.,(i+1)*self.model.opt.timestep/seconds)
            self.physics_step()
            if self.frame_hook is not None: self.frame_hook()
            if i%50==0: self._record()
        self._record()
        return self.observation()

    def step(self,steps=1):
        for _ in range(steps): self.physics_step()
        self._record()
        return self.observation()

    def observation(self):
        obs=super().observation()
        obs.update({'dynamics_version':self.config['version'],'connections':self.connections.metrics,
                    'quality_failures':sorted(self.quality_failures),'max_tank_tilt_deg':self.maximum_tank_tilt,
                    'contact_support':self.contact_state,'peak_coupling_force_n':self.connections.peak_force,
                    'scraper_button_travel_m':float(self.data.joint('scraper_release_button').qpos[0]),
                    'parameter_status':self.config['calibration']})
        return obs
