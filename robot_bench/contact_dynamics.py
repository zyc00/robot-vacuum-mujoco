"""Task-specific passive connection reductions for the maintenance benchmark.

All parts remain six-DoF rigid bodies. Local springs, detent potentials and
regularized Coulomb friction act in equal/opposite pairs. Grasping stays native
MuJoCo contact; no grasp weld, pose writes, or policy-triggered release exists.
Parameters are hypotheses pending force/displacement measurements.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_bench.dual_yam import ROOT, scene_xml

CONFIG = ROOT / 'configs/contact_dynamics_v2.json'


def cross3(a, b):
    """Fixed-size cross product without NumPy's axis/broadcast dispatch."""
    return np.array([a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]])


def load_config(path=CONFIG):
    return json.loads(Path(path).read_text())


def contact_scene_xml(config):
    root = ET.fromstring(scene_xml())
    root.set('model', 'dual_yam_contact_v2')
    root.find('option').set('timestep', str(config['timestep_s']))
    for weld in root.findall('equality/weld'):
        if weld.get('name', '').startswith('mount_'):
            weld.set('active', 'false')
    # Pressable scraper tab: one compliant mode instead of a deformable clip mesh.
    scraper = root.find(".//body[@name='scraper']")
    tab = ET.SubElement(scraper, 'body', name='scraper_release_button')
    ET.SubElement(tab, 'joint', name='scraper_release_button', type='slide',
                  axis='0 0 -1', range='0 .003', stiffness='900', damping='.8',
                  solreflimit='.002 1', solimplimit='.99 .999 .0001')
    ET.SubElement(tab, 'inertial', pos='-.117 0 .0105', mass='.005', diaginertia='1e-7 1e-7 1e-7')
    for name in ('scraper__release_tab', 'col_scraper_2'):
        geom = scraper.find(f"geom[@name='{name}']")
        scraper.remove(geom)
        tab.append(geom)
    ET.SubElement(tab, 'site', name='press_scraper_release_button', pos='-.117 0 .012', size='.002', group='4')
    button = root.find(".//joint[@name='roller_release_button']")
    button.set('stiffness', str(config['button']['stiffness_n_m']))
    button.set('damping', str(config['button']['damping_ns_m']))
    button.set('solreflimit', '.002 1')
    button.set('solimplimit', '.99 .999 .0001')
    latch = root.find(".//joint[@name='tank_lid_latch']")
    latch.set('stiffness', '0')
    latch.set('damping', '.0008')
    # Water contributes rigid load and CoM; no claim of CFD or slosh simulation.
    tank = root.find(".//body[@name='water_tank']/inertial")
    dry, water = float(tank.get('mass')), config['water_tank']['water_mass_kg']
    dry_z, wet_z = .0825, config['water_tank']['water_com_height_m']
    total = dry + water
    z = (dry * dry_z + water * wet_z) / total
    inertia = np.fromstring(tank.get('diaginertia'), sep=' ')
    inertia += water / 12 * np.array([.229**2+.10**2, .139**2+.10**2, .139**2+.229**2])
    inertia[:2] += dry*(dry_z-z)**2 + water*(wet_z-z)**2
    tank.set('mass', str(total)); tank.set('pos', f'0 0 {z}')
    tank.set('diaginertia', ' '.join(map(str, inertia)))
    # Explicit pair friction prevents the high gripper default from silently
    # overriding a wet roller's smaller coefficient (MuJoCo max-mixing rule).
    contact = root.find('contact')
    all_geoms = list(root.iter('geom'))
    parts = [g.get('name') for g in all_geoms if g.get('name', '').startswith('col_')]
    pads = [f'{arm}_{finger}_pad' for arm in ('left', 'right') for finger in ('left', 'right')]
    for pad in pads:
        for geom in parts:
            if not any(geom.startswith('col_'+p+'_') for p in ('roller', 'end_cap', 'scraper', 'water_tank', 'water_tank_lid')):
                continue
            key = 'pad_roller_friction' if geom.startswith('col_roller_') else 'pad_plastic_friction'
            slide, spin, roll = config['contact'][key]
            ET.SubElement(contact, 'pair', geom1=pad, geom2=geom, condim='6',
                          friction=f'{slide} {slide} {spin} {roll} {roll}', solref='.006 1', solimp='.9 .95 .001')
    for geom in parts:
        if geom.startswith(('col_roller_', 'col_end_cap_', 'col_scraper_', 'col_water_tank')):
            slide, spin, roll = config['contact']['table_friction']
            ET.SubElement(contact, 'pair', geom1='workbench', geom2=geom, condim='6',
                          friction=f'{slide} {slide} {spin} {roll} {roll}', solref='.006 1')
    return ET.tostring(root, encoding='unicode')


def detent_force(displacement, stroke, peak):
    """Derivative of a finite, two-well potential; zero outside engagement.

    U = peak*stroke/(2*pi)*(1-cos(2*pi*x/stroke)). Pull and insertion both
    cross the same finite energy barrier; this is not an attractive weld.
    """
    if 0 < displacement < stroke:
        return -peak * math.sin(2*math.pi*displacement/stroke)
    return 0.


def deadzone(x, clearance):
    return np.sign(x) * np.maximum(np.abs(x)-clearance, 0.)


class Connections:
    def __init__(self, task, config):
        self.task, self.m, self.d, self.c = task, task.model, task.data, config
        self.ids = {n: self.m.body(n).id for n in ('roller','end_cap','chassis','scraper','water_tank','water_tank_lid','station')}
        self.reset()

    def reset(self):
        self.engaged = dict.fromkeys(('roller','end_cap','scraper','water_tank_lid'), True)
        self.roller_catch = self.scraper_catch = True
        self.metrics = {}
        self.peak_force = 0.
        self.velocities = {}

    def point(self, name, local):
        bid = self.ids[name]
        r = self.d.xmat[bid].reshape(3,3)
        point = self.d.xpos[bid] + r @ np.asarray(local)
        if name not in self.velocities:
            velocity = np.zeros(6)
            mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, bid, velocity, 0)
            self.velocities[name] = velocity
        velocity = self.velocities[name]
        vel = velocity[3:] + cross3(velocity[:3], point-self.d.xipos[bid])
        return point, vel

    def pair(self, child, parent, child_point, parent_point, force):
        """Apply a world force at both material points, including moment arms."""
        norm = float(np.linalg.norm(force))
        self.peak_force = max(self.peak_force, norm)
        # The reference frame rotates with the parent. Its reaction torque
        # includes (child_point-parent_point) x -force; use the same world
        # application point so this internal interaction conserves momentum.
        for name, point, f in ((child, child_point, force), (parent, child_point, -force)):
            bid = self.ids[name]
            self.d.xfrc_applied[bid, :3] += f
            self.d.xfrc_applied[bid, 3:] += cross3(point-self.d.xipos[bid], f)

    def relative(self, child, parent, child_local, parent_local):
        a, va = self.point(child, child_local)
        b, vb = self.point(parent, parent_local)
        r = self.d.xmat[self.ids[parent]].reshape(3,3)
        return a, b, r, r.T@(a-b), r.T@(va-vb-cross3(self.velocities[parent][:3],a-b))

    def spring_point(self, child, parent, clocal, plocal, k, damping, clearance=0.):
        a,b,r,e,v = self.relative(child,parent,clocal,plocal)
        force = -np.asarray(k)*deadzone(e,clearance)-np.asarray(damping)*v
        self.pair(child,parent,a,b,r@force)
        return e

    def lid_catch(self, stiffness, damping):
        """Exact sum of four symmetric point springs, evaluated as one wrench."""
        a,b,r,e,v=self.relative('water_tank_lid','water_tank',[0,0,0],[0,0,.165])
        ra=self.d.xmat[self.ids['water_tank_lid']].reshape(3,3)
        wa=self.velocities['water_tank_lid'][:3]
        wb=self.velocities['water_tank'][:3]
        force=r@(-stiffness*e-damping*v)
        u,w=ra[:,0],ra[:,1]
        ax2,ay2=.055**2,.09**2
        moment=stiffness*(ax2*cross3(u,r[:,0])+ay2*cross3(w,r[:,1]))
        omega=wa-wb
        moment-=damping*((ax2+ay2)*omega-ax2*u*np.dot(u,omega)-ay2*w*np.dot(w,omega))
        previous_peak=self.peak_force
        self.pair('water_tank_lid','water_tank',a,b,force)
        self.d.xfrc_applied[self.ids['water_tank_lid'],3:]+=moment
        self.d.xfrc_applied[self.ids['water_tank'],3:]-=moment
        # Preserve the same per-point overload diagnostic as the explicit sum.
        corner=np.array([[-.055,-.09,0],[-.055,.09,0],[.055,-.09,0],[.055,.09,0]])
        offsets=corner@ra.T
        drift=np.column_stack((omega[1]*offsets[:,2]-omega[2]*offsets[:,1],
                               omega[2]*offsets[:,0]-omega[0]*offsets[:,2],
                               omega[0]*offsets[:,1]-omega[1]*offsets[:,0]))
        point_force=(force-stiffness*(corner@(ra-r).T)-damping*drift)/4
        self.peak_force=max(previous_peak,float(np.linalg.norm(point_force,axis=1).max()))

    def apply(self):
        # The caller clears applied forces once per substep, before test loads.
        self.metrics = {}
        self.velocities = {}
        self.roller()
        self.cap()
        self.scraper()
        self.lid()
        self.tank()

    def roller(self):
        c = self.c['roller']
        a,b,r,e,v = self.relative('roller','chassis',[-.13,0,0],[-.13,-.065,.066])
        pressed = self.d.joint('roller_release_button').qpos[0] >= self.c['button']['travel_m']
        if self.roller_catch and pressed and e[2] > c['catch_clearance_m']:
            self.roller_catch = False
        if not self.roller_catch and np.linalg.norm(e) < .0015 and not pressed:
            self.roller_catch = True
        if self.roller_catch:
            # Retracted hook frees the near end, but the drive-side socket remains.
            k = np.array([0 if pressed else c['catch_stiffness_n_m'], c['catch_stiffness_n_m'], 0 if pressed else c['catch_stiffness_n_m']])
            damp = c['catch_damping_ns_m']*(k>0)
            self.pair('roller','chassis',a,b,r@(-k*e-damp*v))
        a,b,r,e2,v = self.relative('roller','chassis',[.13,0,0],[.13,-.065,.066])
        overlap = c['socket_depth_m']+e2[0]
        socket = self.engaged['roller']
        if socket and overlap <= 0:
            self.engaged['roller'] = socket = False
        if not socket and 0 < overlap < c['socket_depth_m'] and np.linalg.norm(e2[1:]) < .002:
            self.engaged['roller'] = socket = True
        if socket:
            force = -c['socket_stiffness_n_m']*deadzone(e2,c['socket_clearance_m'])
            force[0] = -c['socket_friction_n']*np.tanh(v[0]/.002) - 8000*max(e2[0]-.001,0)
            force[1:] -= c['socket_damping_ns_m']*v[1:]
            self.pair('roller','chassis',a,b,r@force)
        self.metrics['roller'] = {'button_held':bool(pressed),'catch_engaged':self.roller_catch,'socket_engaged':socket,'near_end_lift_m':float(e[2]),'socket_overlap_m':float(overlap)}

    def cap(self):
        c = self.c['end_cap']
        a,b,r,e,v = self.relative('end_cap','roller',[0,0,0],[-.139,0,0])
        extraction = -e[0]
        radial = float(np.linalg.norm(e[1:]))
        if self.engaged['end_cap'] and extraction >= c['engagement_m']:
            self.engaged['end_cap'] = False
        aligned = np.dot(self.d.xmat[self.ids['end_cap']].reshape(3,3)[:,0],r[:,0]) > math.cos(math.radians(10))
        if not self.engaged['end_cap'] and c['engagement_m']-.002 < extraction < c['engagement_m'] and radial < .0015 and aligned:
            self.engaged['end_cap'] = True
        active = self.engaged['end_cap']
        normal_load = 0.
        if active:
            force = -c['radial_stiffness_n_m']*deadzone(e,c['radial_clearance_m']) - c['radial_damping_ns_m']*v
            # Separated bearings preserve tilt resistance. Side load raises the
            # axial friction budget, so a cocked shaft is harder to extract.
            depth = max(.002, c['engagement_m']-max(extraction,0))
            a2,b2,r2,e2,v2=self.relative('end_cap','roller',[depth,0,0],[-.139+depth-extraction,0,0])
            force2=-c['radial_stiffness_n_m']*deadzone(e2,c['radial_clearance_m'])-.5*v2
            force2[0]=0.
            normal_load=float(np.linalg.norm(force[1:])+np.linalg.norm(force2[1:]))
            f_out = detent_force(extraction,c['detent_stroke_m'],c['detent_peak_n'])
            friction=c['sliding_friction_n']+c['bearing_sliding_coefficient']*normal_load
            f_out -= friction*np.tanh(-v[0]/.002)
            force[0] = -f_out - 8000*max(-extraction-.0003,0)
            self.pair('end_cap','roller',a,b,r@force)
            self.pair('end_cap','roller',a2,b2,r2@force2)
        self.metrics['end_cap'] = {'engaged':active,'axial_extraction_m':float(extraction),'radial_offset_m':radial,
                                   'bearing_normal_load_n':normal_load}

    def scraper(self):
        c = self.c['scraper']
        a,b,r,e,v = self.relative('scraper','chassis',[-.117,0,0],[-.117,-.033,.073])
        pressed = self.d.joint('scraper_release_button').qpos[0] >= self.c['button']['travel_m']
        if self.scraper_catch and pressed and e[2] > c['catch_clearance_m']:
            self.scraper_catch = False
        if not self.scraper_catch and np.linalg.norm(e) < .0015 and not pressed:
            self.scraper_catch = True
        if self.scraper_catch and not pressed:
            self.pair('scraper','chassis',a,b,r@(-c['catch_stiffness_n_m']*e-1.5*v))
        center = self.relative('scraper','chassis',[0,0,0],[0,-.033,.073])[3]
        end_lifts = [self.relative('scraper','chassis',[x,0,0],[x,-.033,.073])[3][2] for x in (-.09,.09)]
        if self.engaged['scraper'] and min(end_lifts) > c['guide_stroke_m']:
            self.engaged['scraper'] = False
        if not self.engaged['scraper'] and 0 < center[2] < c['guide_stroke_m'] and np.linalg.norm(center[:2]) < .0015:
            self.engaged['scraper'] = True
        if self.engaged['scraper']:
            for x in (-.09,.09):
                a,b,r,e,v = self.relative('scraper','chassis',[x,0,0],[x,-.033,.073])
                force = -c['guide_stiffness_n_m']*deadzone(e,c['guide_clearance_m'])-1.0*v
                force[2] = -.5*c['sliding_friction_n']*np.tanh(v[2]/.002)
                self.pair('scraper','chassis',a,b,r@force)
        self.metrics['scraper'] = {'button_held':bool(pressed),'catch_engaged':self.scraper_catch,'guide_engaged':self.engaged['scraper'],'lift_m':float(center[2])}

    def lid(self):
        c = self.c['water_tank_lid']
        theta = float(self.d.joint('tank_lid_latch').qpos[0])
        dof = int(self.m.joint('tank_lid_latch').dofadr[0])
        self.d.qfrc_applied[dof] += -c['latch_peak_torque_nm']*math.sin(2*math.pi*theta/c['latch_open_rest_rad'])
        a,b,r,e,v = self.relative('water_tank_lid','water_tank',[0,0,0],[0,0,.165])
        if theta >= c['latch_open_rad']:
            self.engaged['water_tank_lid'] = False
        lid_rotation = self.d.xmat[self.ids['water_tank_lid']].reshape(3,3)
        aligned = (np.trace(r.T@lid_rotation)-1)/2 > math.cos(math.radians(6))
        if theta < c['latch_closed_rad'] and np.linalg.norm(e) < .0015 and aligned:
            self.engaged['water_tank_lid'] = True
        closed = self.engaged['water_tank_lid']
        if closed:
            self.lid_catch(c['catch_stiffness_n_m'],c['catch_damping_ns_m'])
        elif np.linalg.norm(e[:2]) < .003 and -.001 < e[2] < c['seal_stroke_m']:
            force = detent_force(e[2],c['seal_stroke_m'],c['seal_peak_n'])-c['seal_friction_n']*np.tanh(v[2]/.002)
            self.pair('water_tank_lid','water_tank',a,b,r@np.array([0,0,force]))
        self.metrics['water_tank_lid'] = {'catch_engaged':closed,'latch_angle_rad':theta,'seal_gap_m':float(e[2])}

    def tank(self):
        c = self.c['water_tank']
        a,b,r,e,v = self.relative('water_tank','station',[0,0,0],[.08,0,.145])
        seated = np.linalg.norm(e[:2]) < .003 and -.001 < e[2] < c['seal_stroke_m']
        if seated:
            force = -c['seal_friction_n']*np.tanh(v[2]/.002)
            self.pair('water_tank','station',a,b,r@np.array([0,0,force]))
        self.metrics['water_tank'] = {'seal_contact':bool(seated),'lift_m':float(e[2]),'water_mass_kg':c['water_mass_kg']}
