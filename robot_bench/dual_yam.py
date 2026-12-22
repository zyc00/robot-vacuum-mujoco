"""Two contact-driven YAM arms on the maintenance bench.

The authoritative physics state lives here, outside the solver workspace.
IK uses a scratch MjData. Only motor controls modify the live rollout.
"""
from __future__ import annotations

import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_bench.task import ASSET_DIR, AssemblyError, VacuumTask

ROOT = Path(__file__).resolve().parents[1]
YAM = ROOT / 'assets/robots/i2rt_yam/yam_linear_4310.xml'
ARMS = ('left', 'right')
PARTS = ('roller', 'end_cap', 'scraper', 'water_tank', 'water_tank_lid')
CASES = tuple(f'{p}_{op}' for p in PARTS for op in ('remove', 'install'))
HOME = np.array([0., 1.047, 1.047, 0., 0., 0.])


def _absolute_assets(root, directory):
    compiler = root.find('compiler')
    for asset in root.find('asset'):
        if 'file' not in asset.attrib:
            continue
        filename = asset.get('file')
        if asset.tag == 'mesh' and 'name' not in asset.attrib:
            asset.set('name', Path(filename).stem)
        folder = compiler.get('meshdir' if asset.tag == 'mesh' else 'texturedir', '')
        asset.set('file', str((directory / folder / filename).resolve()))
    compiler.attrib.pop('meshdir', None)
    compiler.attrib.pop('texturedir', None)


def scene_xml():
    source = ASSET_DIR.parent / 'maintenance_vacuum/mjcf/scene.xml'
    root = ET.parse(source).getroot()
    _absolute_assets(root, source.parent)
    root.set('model', 'dual_yam_vacuum_maintenance')
    root.find('option').set('timestep', '0.002')
    root.find('size').set('memory', '256M')
    # Existing benchmark defaults must not silently alter robot contacts.
    for side, x in zip(ARMS, (-.305, .305)):
        arm = ET.parse(YAM).getroot()
        _absolute_assets(arm, YAM.parent)
        references = {'name', 'class', 'childclass', 'mesh', 'material', 'joint',
                      'joint1', 'joint2', 'body', 'body1', 'body2', 'site',
                      'site1', 'site2', 'tendon', 'texture', 'target'}
        for el in arm.iter():
            for key in references.intersection(el.attrib):
                el.set(key, side + '_' + el.get(key))
        base = arm.find('worldbody/body')
        base.set('pos', f'{x} -.38 .403')
        base.set('quat', '.7071067812 0 0 .7071067812')
        # Explicit robot collision defaults, independent of the vacuum defaults.
        collision = arm.find(f".//default[@class='{side}_collision']/geom")
        collision.set('friction', '1 .005 .0001')
        collision.set('solref', '.01 1')
        collision.set('solimp', '.9 .95 .001')
        ET.SubElement(root.find('worldbody'), 'geom', name=f'{side}_mount_plate', type='box',
                      pos=f'{x} -.38 .4015', size='.06 .05 .0015', rgba='.12 .13 .14 1')
        for tag in ('default', 'asset', 'worldbody', 'contact', 'equality', 'actuator'):
            node = arm.find(tag)
            if node is None:
                continue
            dest = root.find(tag)
            if dest is None:
                dest = ET.SubElement(root, tag)
            for child in node:
                dest.append(copy.deepcopy(child))
    return ET.tostring(root, encoding='unicode')


class DualYamTask(VacuumTask):
    def __init__(self):
        import json
        self.asset_dir = ASSET_DIR.parent / 'maintenance_vacuum'
        self.manifest = json.loads((self.asset_dir / 'manifest.json').read_text())
        self.parts = self.manifest['parts']
        self.movable = tuple(n for n, p in self.parts.items() if not p['fixed'])
        self.model = mujoco.MjModel.from_xml_string(scene_xml())
        self.data = mujoco.MjData(self.model)
        self.scratch = mujoco.MjData(self.model)
        self.arm_q = {s: np.array([int(self.model.joint(f'{s}_joint{i}').qposadr[0])
                                  for i in range(1, 7)]) for s in ARMS}
        self.arm_v = {s: np.array([int(self.model.joint(f'{s}_joint{i}').dofadr[0])
                                  for i in range(1, 7)]) for s in ARMS}
        self.arm_u = {s: np.array([self.model.actuator(f'{s}_joint{i}').id
                                  for i in range(1, 7)]) for s in ARMS}
        self.case = None
        self.ever_removed = False
        self.success_since = None
        self.success = False
        self.trace = []
        self.frame_hook = None
        self.reset()

    def reset(self, mode='assembled'):
        super().reset(mode)
        for s in ARMS:
            self.data.qpos[self.arm_q[s]] = HOME
            self.data.ctrl[self.arm_u[s]] = HOME
            for finger in ('left_finger', 'right_finger'):
                self.data.qpos[int(self.model.joint(f'{s}_{finger}').qposadr[0])] = .035
            self.data.ctrl[self.model.actuator(f'{s}_gripper').id] = .035
        mujoco.mj_forward(self.model, self.data)
        return self.observation()

    def reset_case(self, case):
        if case not in CASES:
            raise ValueError(f'Unknown case: {case}')
        self.case = None
        self.reset()
        part, operation = case.rsplit('_', 1)
        # These are declared episode initial conditions, never solver actions.
        # Parent parts are set on the workbench for focused cap/lid cases.
        if part in ('end_cap', 'scraper'):
            self.data.eq_active[self.model.equality('mount_roller').id] = 0
            self.set_pose_for_preview('roller', [-.22, -.29, .428, 1, 0, 0, 0])
        if part == 'water_tank_lid':
            self.data.eq_active[self.model.equality('mount_water_tank').id] = 0
            self.set_pose_for_preview('water_tank', [.10, -.20, .402, 1, 0, 0, 0])
        if operation == 'install':
            self.data.eq_active[self.model.equality(f'mount_{part}').id] = 0
            poses = {
                'roller': [-.22, -.29, .428, 1, 0, 0, 0],
                'end_cap': [-.42, -.21, .422, 1, 0, 0, 0],
                'scraper': [-.20, -.24, .414, 1, 0, 0, 0],
                'water_tank': [.10, -.20, .402, 1, 0, 0, 0],
                'water_tank_lid': [.30, -.18, .455, 1, 0, 0, 0],
            }
            self.set_pose_for_preview(part, poses[part])
        mujoco.mj_forward(self.model, self.data)
        # Let gravity settle the declared reset, before starting the scored clock.
        for _ in range(250):
            mujoco.mj_step(self.model, self.data)
        self.data.time = 0
        self.case = case
        self.ever_removed = False
        self.success_since = None
        self.success = False
        self.trace = []
        self._record()
        return self.observation()

    def _record(self):
        if self.case:
            part, operation = self.case.rsplit('_', 1)
            self.ever_removed |= self.removed(part)
            if operation == 'remove':
                goal = self.removed(part) and self.pose(part)[2] > .39
                # A falling or thrown part is not a successful extraction.
                goal &= self.alignment(part)['linear_speed_m_s'] < .10
            else:
                alignment = self.alignment(part)
                goal = (self.mounted(part) and alignment['position_error_m'] < .003
                        and alignment['orientation_error_rad'] < math.radians(6)
                        and alignment['linear_speed_m_s'] < .02)
                if part == 'water_tank_lid':
                    goal &= abs(self.data.joint('tank_lid_latch').qpos[0]) < .10
            healthy = np.isfinite(self.data.qpos).all() and not self.data.warning.number.sum()
            if goal and healthy:
                if self.success_since is None:
                    self.success_since = self.data.time
                if self.data.time - self.success_since >= .5:
                    self.success = True
            else:
                self.success_since = None
        self.trace.append((float(self.data.time), self.data.qpos.copy(),
                           self.data.ctrl.copy(), self.data.eq_active.copy()))

    def move(self, left=None, right=None, left_gripper=None, right_gripper=None, seconds=1.):
        seconds = float(seconds)
        if not math.isfinite(seconds) or not .02 <= seconds <= 6:
            raise ValueError('seconds must be between .02 and 6')
        initial = self.data.ctrl.copy()
        target = initial.copy()
        for s, q, grip in zip(ARMS, (left, right), (left_gripper, right_gripper)):
            if q is not None:
                q = np.asarray(q, dtype=float)
                limits = self.model.actuator_ctrlrange[self.arm_u[s]]
                if q.shape != (6,) or not np.isfinite(q).all() or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
                    raise ValueError('Expected six finite joint targets within joint limits')
                if np.max(abs(q - initial[self.arm_u[s]])) / seconds > 1.5:
                    raise ValueError('Command exceeds 1.5 rad/s; increase seconds or split move')
                target[self.arm_u[s]] = q
            if grip is not None:
                if not math.isfinite(grip) or not -.005 <= grip <= .0475:
                    raise ValueError('Gripper rail target must be in [-.005, .0475] metres')
                target[self.model.actuator(f'{s}_gripper').id] = grip
        steps = round(seconds / self.model.opt.timestep)
        for i in range(steps):
            self.data.ctrl[:] = initial + (target - initial) * min(1., (i + 1) / steps)
            mujoco.mj_step(self.model, self.data)
            if self.frame_hook is not None:
                self.frame_hook()
            if i % 25 == 0:
                self._record()
        self._record()
        return self.observation()

    def ik(self, arm, position, quaternion=None, seed=None):
        if arm not in ARMS:
            raise ValueError('arm must be left or right')
        position = np.asarray(position, dtype=float)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError('position must be finite xyz')
        desired = None
        if quaternion is not None:
            quaternion = np.asarray(quaternion, dtype=float)
            if quaternion.shape != (4,) or not np.isfinite(quaternion).all() or np.linalg.norm(quaternion) < 1e-8:
                raise ValueError('quaternion must be nonzero finite wxyz')
            desired = quaternion / np.linalg.norm(quaternion)
        d, m = self.scratch, self.model
        mujoco.mj_copyData(d, m, self.data)
        idx, dofs = self.arm_q[arm], self.arm_v[arm]
        if seed is not None:
            seed = np.asarray(seed, dtype=float)
            if seed.shape != (6,) or not np.isfinite(seed).all():
                raise ValueError('seed must be six finite angles')
            d.qpos[idx] = seed
        lo, hi = m.actuator_ctrlrange[self.arm_u[arm]].T
        site = m.site(f'{arm}_grasp_site').id
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        err_r = np.zeros(3)
        for _ in range(180):
            mujoco.mj_forward(m, d)
            err_p = position - d.site_xpos[site]
            if desired is not None:
                current = np.empty(4)
                mujoco.mju_mat2Quat(current, d.site_xmat[site])
                # World-frame rotational velocity error.
                inv = current * np.array([1, -1, -1, -1])
                diff = np.empty(4)
                mujoco.mju_mulQuat(diff, desired, inv)
                mujoco.mju_quat2Vel(err_r, diff, 1.)
            mujoco.mj_jacSite(m, d, jp, jr, site)
            J = np.vstack([jp[:, dofs], .25 * jr[:, dofs]]) if desired is not None else jp[:, dofs]
            error = np.r_[err_p, .25 * err_r] if desired is not None else err_p
            if np.linalg.norm(error) < 1e-5:
                break
            delta = J.T @ np.linalg.solve(J @ J.T + np.eye(len(error)) * 1e-4, error)
            d.qpos[idx] = np.clip(d.qpos[idx] + np.clip(delta, -.12, .12), lo + 1e-5, hi - 1e-5)
        mujoco.mj_forward(m, d)
        return {'joints': d.qpos[idx].tolist(),
                'position_error_m': float(np.linalg.norm(position - d.site_xpos[site])),
                'orientation_error_rad': float(np.linalg.norm(err_r)),
                'note': 'Kinematics only; check contacts and actual tracking after move.'}

    def observation(self):
        obs = super().observation()
        obs['case'] = self.case
        obs['success'] = self.success
        obs['arms'] = {}
        for s in ARMS:
            site = self.data.site(f'{s}_grasp_site')
            quat = np.empty(4)
            mujoco.mju_mat2Quat(quat, site.xmat)
            obs['arms'][s] = {'joints': self.data.qpos[self.arm_q[s]].tolist(),
                              'command': self.data.ctrl[self.arm_u[s]].tolist(),
                              'tcp_position': site.xpos.tolist(), 'tcp_quaternion': quat.tolist(),
                              'gripper': float(self.data.joint(f'{s}_left_finger').qpos[0])}
        obs['sites'] = {self.model.site(i).name: self.data.site_xpos[i].tolist()
                        for i in range(self.model.nsite) if self.model.site(i).name}
        obs['button_travel_m'] = float(self.data.joint('roller_release_button').qpos[0])
        obs['warnings'] = int(self.data.warning.number.sum())
        contacts = []
        for contact_index, c in enumerate(self.data.contact):
            a, b = (self.model.body(int(self.model.geom_bodyid[g])).name for g in (c.geom1, c.geom2))
            if any(n.startswith(('left_', 'right_')) for n in (a, b)):
                force = np.empty(6)
                mujoco.mj_contactForce(self.model, self.data, contact_index, force)
                contacts.append({'body1': a, 'body2': b, 'distance_m': float(c.dist),
                                 'normal_force_n': float(force[0])})
        obs['robot_contacts'] = contacts
        return obs
