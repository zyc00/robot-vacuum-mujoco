"""Physics asset + guarded assembly-state interface; no robot/controller included.

release()/latch() represent tool/latch events, not robot actions. A controller
must move a free part through contacts, then request latch when aligned.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets" / "modular_vacuum"


class AssemblyError(ValueError):
    """A requested tool event violates geometry or task ordering."""


class VacuumTask:
    def __init__(self, asset_dir=ASSET_DIR):
        self.asset_dir = Path(asset_dir)
        self.manifest = json.loads((self.asset_dir / "manifest.json").read_text())
        self.parts = self.manifest["parts"]
        self.model = mujoco.MjModel.from_xml_path(str(self.asset_dir / "mjcf" / "scene.xml"))
        self.data = mujoco.MjData(self.model)
        self.movable = tuple(n for n, p in self.parts.items() if not p["fixed"])
        self.reset()

    def _check_name(self, name):
        if name not in self.movable:
            raise AssemblyError(f"Not a detachable part: {name}")

    def _joint(self, name):
        self._check_name(name)
        joint = self.model.joint(f"joint_{name}")
        return int(joint.qposadr[0]), int(joint.dofadr[0])

    def target_pose(self, name):
        self._check_name(name)
        p = self.parts[name]
        parent = self.data.body(p.get("mount_parent", "chassis"))
        local = np.array(p["mount_pose_parent"], dtype=float)
        pos, quat = np.empty(3), np.empty(4)
        mujoco.mju_mulPose(pos, quat, parent.xpos, parent.xquat, local[:3], local[3:])
        return np.concatenate([pos, quat])

    def pose(self, name):
        q, _ = self._joint(name)
        return self.data.qpos[q:q+7].copy()

    def mounted(self, name):
        self._check_name(name)
        return bool(self.data.eq_active[self.model.equality(f"mount_{name}").id])

    def removed(self, name):
        """The whole part has cleared the service opening vertically or laterally.

        Bounding-box separation is conservative and does not count a merely
        unlatched part still sitting inside its slot as removed.
        """
        if self.mounted(name):
            return False
        p = self.parts[name]
        pose = self.pose(name)
        target = self.target_pose(name)
        low, high = np.array(p["bounds_local_m"])
        # Rotation-aware world AABB of all eight local corners.
        corners = np.array([[x,y,z] for x in (low[0],high[0])
                            for y in (low[1],high[1]) for z in (low[2],high[2])])
        rot = np.empty(9)
        mujoco.mju_quat2Mat(rot, pose[3:])
        current = corners @ rot.reshape(3,3).T + pose[:3]
        mujoco.mju_quat2Mat(rot, target[3:])
        target_corners = corners @ rot.reshape(3,3).T + target[:3]
        target_low, target_high = target_corners.min(axis=0), target_corners.max(axis=0)
        # Removal must clear both the original footprint and extraction stroke.
        gap = 0.01
        vertical = current[:,2].min() > target_high[2] + max(gap, p["clearance_m"]-(high[2]-low[2]))
        lateral = any(current[:,i].min() > target_high[i]+gap or
                      current[:,i].max() < target_low[i]-gap for i in (0,1))
        return bool(vertical or lateral)

    def reset(self, mode="assembled"):
        if mode not in ("assembled", "disassembled"):
            raise ValueError("mode must be assembled or disassembled")
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        if mode == "disassembled":
            for name in self.movable:
                self.data.eq_active[self.model.equality(f"mount_{name}").id] = 0
                self.set_pose_for_preview(name, self.parts[name]["tray_pose_world"], forward=False)
        mujoco.mj_forward(self.model, self.data)
        return self.observation()

    def release(self, name):
        """Abstract completed screwdriver/latch operation; never moves a part."""
        self._check_name(name)
        if not self.mounted(name):
            raise AssemblyError(f"{name} is already released")
        blocked = [n for n in self.parts[name]["remove_after"] if not self.removed(n)]
        if blocked:
            raise AssemblyError(f"Clear these parts first: {', '.join(blocked)}")
        for button in self.parts[name].get("release_buttons", []):
            q = int(self.model.joint(button["joint"]).qposadr[0])
            if self.data.qpos[q] < button["minimum_travel_m"]:
                raise AssemblyError(f"Press {button['joint']} at least {button['minimum_travel_m']} m first")
        for latch in self.parts[name].get('release_latches',[]):
            q=int(self.model.joint(latch['joint']).qposadr[0])
            if self.data.qpos[q]<latch['minimum_angle_rad']:
                raise AssemblyError(f"Open {latch['joint']} to at least {latch['minimum_angle_rad']} rad first")
        self.data.eq_active[self.model.equality(f"mount_{name}").id] = 0
        mujoco.mj_forward(self.model, self.data)

    def alignment(self, name):
        pose, goal = self.pose(name), self.target_pose(name)
        position_error = float(np.linalg.norm(pose[:3]-goal[:3]))
        dot = np.clip(abs(np.dot(pose[3:], goal[3:])), 0, 1)
        orientation_error = float(2*math.acos(dot))
        _, v = self._joint(name)
        linear_speed = float(np.linalg.norm(self.data.qvel[v:v+3]))
        angular_speed = float(np.linalg.norm(self.data.qvel[v+3:v+6]))
        return {"position_error_m": position_error,
                "orientation_error_rad": orientation_error,
                "linear_speed_m_s": linear_speed, "angular_speed_rad_s": angular_speed}

    def latch(self, name):
        """Activate a soft weld only within pose/speed tolerances. No teleport."""
        self._check_name(name)
        if self.mounted(name):
            raise AssemblyError(f"{name} is already mounted")
        p = self.parts[name]
        blocked = [n for n in p["install_after"] if not self.mounted(n)]
        if blocked:
            raise AssemblyError(f"Install these parts first: {', '.join(blocked)}")
        obstructing = [n for n in p.get("install_requires_removed", []) if not self.removed(n)]
        if obstructing:
            raise AssemblyError(f"Keep these parts clear: {', '.join(obstructing)}")
        for latch in p.get('close_latches',[]):
            q=int(self.model.joint(latch['joint']).qposadr[0])
            if abs(self.data.qpos[q])>latch['maximum_angle_rad']:
                raise AssemblyError(f"Close {latch['joint']} before securing {name}")
        a = self.alignment(name)
        limits = [("position_error_m", "latch_position_tolerance_m"),
                  ("orientation_error_rad", "latch_orientation_tolerance_rad"),
                  ("linear_speed_m_s", "latch_speed_tolerance_m_s"),
                  ("angular_speed_rad_s", "latch_angular_speed_tolerance_rad_s")]
        for key, limit in limits:
            if a[key] > self.manifest[limit]:
                raise AssemblyError(f"{name}: {key}={a[key]:.5g} exceeds {self.manifest[limit]:.5g}")
        mujoco.mj_forward(self.model, self.data)
        bid = self.model.body(name).id
        subtree={bid}
        for body in range(1,self.model.nbody):
            if self.model.body_parentid[body] in subtree:subtree.add(body)
        tol = self.manifest["latch_penetration_tolerance_m"]
        for contact in self.data.contact:
            if subtree.intersection((self.model.geom_bodyid[contact.geom1], self.model.geom_bodyid[contact.geom2])) and contact.dist < -tol:
                raise AssemblyError(f"{name}: collision penetration {-contact.dist:.5g} m exceeds {tol}")
        self.data.eq_active[self.model.equality(f"mount_{name}").id] = 1
        mujoco.mj_forward(self.model, self.data)

    def set_pose_for_preview(self, name, pose, *, forward=True, carry_children=True):
        """Kinematic reset/debug helper. NOT a policy action or successful rollout."""
        q, v = self._joint(name)
        pose = np.asarray(pose, dtype=float).copy()
        if pose.shape != (7,) or not np.isfinite(pose).all():
            raise ValueError("pose must be 7 finite values: xyz + wxyz")
        norm = np.linalg.norm(pose[3:])
        if norm < 1e-12:
            raise ValueError("Quaternion cannot be zero")
        pose[3:] /= norm
        self.data.qpos[q:q+7] = pose
        self.data.qvel[v:v+6] = 0
        self.data.qacc_warmstart[v:v+6] = 0
        children = [n for n in self.movable if self.parts[n].get("mount_parent") == name and self.mounted(n)] if carry_children else []
        if forward or children:
            mujoco.mj_forward(self.model, self.data)
        for child in children:
            self.set_pose_for_preview(child, self.target_pose(child), forward=forward)

    def step(self, steps=1):
        for _ in range(steps):
            mujoco.mj_step(self.model, self.data)
        return self.observation()

    def observation(self):
        state = {}
        for name in self.movable:
            state[name] = {"pose": self.pose(name).tolist(),
                           "mounted": self.mounted(name), "removed": self.removed(name),
                           **self.alignment(name)}
        latches={}
        for latch in self.manifest.get('latches',[]):
            q=int(self.model.joint(latch['name']).qposadr[0]);angle=float(self.data.qpos[q])
            latches[latch['name']]={'angle_rad':angle,'closed':abs(angle)<=latch['closed_angle_rad'],
                                   'released':angle>=latch['release_angle_rad']}
        return {"time": self.data.time, "parts": state, "latches":latches,
                "assembly_complete": all(p["mounted"] and p["position_error_m"] < .003 and
                                         p["orientation_error_rad"] < math.radians(6)
                                         for p in state.values()) and all(l['closed'] for l in latches.values()),
                "disassembly_complete": all(p["removed"] for p in state.values())}


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["assembled", "disassembled"], default="assembled")
    parser.add_argument("--steps", type=int, default=500)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--asset", choices=["modular_vacuum", "maintenance_vacuum"], default="maintenance_vacuum")
    args = parser.parse_args()
    task = VacuumTask(ASSET_DIR.parent / args.asset)
    task.reset(args.mode)
    if args.viewer:
        import time
        import mujoco.viewer
        with mujoco.viewer.launch_passive(task.model, task.data) as viewer:
            viewer.opt.geomgroup[3] = 0
            viewer.opt.sitegroup[4] = 0
            viewer.cam.lookat[:] = [0, 0, .55] if args.asset == "maintenance_vacuum" else [0, 0, .47]
            viewer.cam.distance = 1.7 if args.asset == "maintenance_vacuum" else 1.25
            viewer.cam.azimuth = 90 if args.asset == "maintenance_vacuum" else 125
            viewer.cam.elevation = -38
            while viewer.is_running():
                start = time.monotonic()
                mujoco.mj_step(task.model, task.data)
                viewer.sync()
                time.sleep(max(0, task.model.opt.timestep-(time.monotonic()-start)))
    else:
        state = task.step(args.steps)
        print(json.dumps(state, indent=2))


if __name__ == "__main__":
    main()
