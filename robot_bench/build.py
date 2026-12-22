"""Build original, millimetre-based CAD and metre-based MuJoCo assets.

Run from the repository root: .venv/bin/python -m robot_bench.build
This is a service-training prop, not a reconstruction of a commercial device.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
import xml.etree.ElementTree as ET

import cadquery as cq
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "assets" / "modular_vacuum"
TABLE_Z = 0.4
COLORS = {
    "shell": (0.78, 0.82, 0.84, 1),
    "frame": (0.21, 0.27, 0.31, 1),
    "dark": (0.06, 0.08, 0.10, 1),
    "rubber": (0.13, 0.16, 0.18, 1),
    "blue": (0.12, 0.52, 0.72, 1),
    "gold": (0.95, 0.62, 0.18, 1),
    "green": (0.23, 0.61, 0.46, 1),
    "metal": (0.57, 0.63, 0.68, 1),
    "mop": (0.64, 0.81, 0.82, 1),
}


def box(x, y, z, at=(0, 0, 0), radius=0):
    s = cq.Workplane("XY").rect(x, y).extrude(z)
    if radius:
        s = s.edges("|Z").fillet(radius)
    return s.translate(at)


def cylinder(r, h, at=(0, 0, 0), axis="z"):
    s = cq.Workplane("XY").circle(r).extrude(h)
    if axis == "x":
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)
    return s.translate(at)


def handle(width=32, depth=10, height=10, at=(0, 0, 0)):
    """Raised pinch tab with flat parallel grasp faces (not a hinged handle)."""
    return box(width, depth, height, at, radius=2)


def proxy(kind, size, pos=(0, 0, 0), euler=None):
    """Collision dimensions and position in mm; box sizes are half extents."""
    d = {"type": kind, "size": [v / 1000 for v in size],
         "pos": [v / 1000 for v in pos]}
    if euler is not None:
        d["euler"] = euler
    return d


@dataclass
class Part:
    name: str
    label: str
    pose_mm: tuple
    mass: float
    grasp_mm: tuple
    clearance_mm: float = 65
    visuals: list = field(default_factory=list)
    collision: list = field(default_factory=list)
    fixed: bool = False

    def add(self, name, shape, color):
        if not shape.val().isValid():
            raise ValueError(f"Invalid CAD: {self.name}/{name}")
        self.visuals.append((name, shape, color))
        return self


def make_parts():
    parts = []
    chassis = Part("chassis", "底盘 / fixed chassis", (0, 0, 0), 1.8, (0, 0, 0))
    shell = cylinder(175, 82).cut(cylinder(168, 80, (0, 0, 8)))
    for x in (-125, 125):
        shell = shell.cut(box(32, 68, 10, (x, 0, -1), radius=2))
    shell = shell.cut(box(64, 18, 24, (0, 173, 36)))
    screw_xy = [(-103, 113), (103, 113), (-103, -113), (103, -113)]
    for x, y in screw_xy:
        shell = shell.union(cylinder(7, 74, (x, y, 8)))
        shell = shell.cut(cylinder(2.5, 22, (x, y, 62)))
    chassis.add("shell", shell, "frame")
    front_window = cylinder(175, 24, (0, 0, 36)).cut(cylinder(172, 26, (0, 0, 35)))
    front_window = front_window.intersect(box(64, 20, 24, (0, 173, 36)))
    chassis.add("front_window", front_window, "dark")
    chassis.add("sensor", box(54, 18, 24, (0, 150, 38), 3), "dark")
    chassis.add("sensor_lens", box(34, 1.2, 10, (0, 159, 45), 0.4), "blue")
    chassis.collision.append(proxy("box", (96, 136, 4), (0, 0, 4)))
    for y in (-150, 150):
        chassis.collision.append(proxy("box", (40, 10, 4), (0, y, 4)))
    for x in (-113, 113):
        for y in (-70, 70):
            chassis.collision.append(proxy("box", (27, 25, 4), (x, y, 4)))
    # Segment the hollow shell. A single convex mesh would fill its interior.
    for i in range(48):
        a = i * 2 * math.pi / 48
        chassis.collision.append(proxy(
            "box", (171.5 * math.tan(math.pi / 48), 3, 37),
            (171.5 * math.cos(a), 171.5 * math.sin(a), 45),
            (0, 0, a + math.pi / 2)))
    for x, y in screw_xy:
        # Split bosses around the shaft bore, preserving the insertion path.
        for dx, dy, sx, sy in [(4.8, 0, 1.8, 4), (-4.8, 0, 1.8, 4),
                               (0, 4.8, 2.8, 1.8), (0, -4.8, 2.8, 1.8)]:
            chassis.collision.append(proxy("box", (sx, sy, 37), (x+dx, y+dy, 45)))
    chassis.collision.append(proxy("box", (27, 9, 12), (0, 150, 50)))
    parts.append(chassis)

    for side, x in [("left", -125), ("right", 125)]:
        p = Part(f"wheel_{side}", f"{side} wheel / 轮组", (x, 0, 0), 0.28, (0, 0, 64))
        p.add("tire", cylinder(30, 22, (-11, 0, 30), "x"), "rubber")
        p.add("hub", cylinder(13, 24, (-12, 0, 30), "x"), "metal")
        p.add("bridge", box(26, 50, 8, (0, 0, 49), 2), "gold")
        p.add("grip", handle(22, 10, 11, (0, 0, 57)), "gold")
        p.collision = [proxy("cylinder", (30, 11), (0, 0, 30), (0, math.pi/2, 0)),
                       proxy("box", (13, 25, 4), (0, 0, 53)),
                       proxy("box", (11, 5, 5.5), (0, 0, 62.5))]
        parts.append(p)

    p = Part("battery", "电池盒 / battery cartridge", (0, -24, 12), 0.55, (0, 0, 39))
    p.add("case", box(82, 49, 32, radius=3), "green")
    p.add("grip", handle(32, 10, 12, (0, 0, 32)), "dark")
    for x in (-20, 0, 20):
        p.add(f"contact_{x}", box(8, 2, 8, (x, 24, 8)), "gold")
    p.collision = [proxy("box", (41, 24.5, 16), (0, 0, 16)),
                   proxy("box", (16, 5, 6), (0, 0, 38))]
    parts.append(p)

    p = Part("fan", "风机模块 / suction fan", (58, 60, 12), 0.22, (0, 0, 42))
    p.add("case", cylinder(26, 34), "metal")
    p.add("cap", cylinder(24, 2, (0, 0, 34)), "dark")
    p.add("grip", handle(26, 10, 11, (0, 0, 36)), "blue")
    for i in range(8):
        a = 2*math.pi*i/8
        p.add(f"vent_{i}", cylinder(2, 0.8, (18*math.cos(a), 18*math.sin(a), 36)), "metal")
    p.collision = [proxy("cylinder", (26, 18), (0, 0, 18)),
                   proxy("box", (13, 5, 5.5), (0, 0, 41.5))]
    parts.append(p)

    p = Part("dustbin", "尘盒 / dust bin", (-44, 60, 12), 0.24, (0, 0, 49))
    bin_shape = box(76, 59, 43, radius=4).cut(box(68, 51, 42, (0, 0, 4), 2))
    p.add("bin", bin_shape, "blue")
    p.add("bridge", box(36, 59, 4, (0, 0, 39), 1), "blue")
    p.add("grip", handle(30, 10, 11, (0, 0, 43)), "dark")
    for i in range(7):
        p.add(f"filter_{i}", box(3, 2, 24, (-24+i*8, 29, 10)), "shell")
    p.collision = [proxy("box", (38, 29.5, 2), (0, 0, 2)),
                   proxy("box", (2, 29.5, 19.5), (-36, 0, 23.5)),
                   proxy("box", (2, 29.5, 19.5), (36, 0, 23.5)),
                   proxy("box", (34, 2, 19.5), (0, -27.5, 23.5)),
                   proxy("box", (34, 2, 19.5), (0, 27.5, 23.5)),
                   proxy("box", (18, 29.5, 2), (0, 0, 41)),
                   proxy("box", (15, 5, 5.5), (0, 0, 48.5))]
    parts.append(p)

    for name, y, color, label in [("main_brush", -89, "gold", "主刷盒 / brush cartridge"),
                                  ("mop_roller", -131, "mop", "滚筒拖布 / mop cartridge")]:
        p = Part(name, label, (0, y, 12), 0.18 if name == "main_brush" else 0.24,
                 (0, 0, 40))
        # A rigid cartridge: the roller is not independently actuated in v1.
        frame = box(154, 6, 33, (0, 11, 0), 1)
        for x in (-74, 74):
            frame = frame.union(box(6, 27, 33, (x, 0, 0), 1))
        frame = frame.union(box(36, 25, 4, (0, 0, 29), 1))
        p.add("frame", frame, "frame")
        p.add("roller", cylinder(12, 144, (-72, 0, 15), "x"), color)
        p.add("grip", handle(30, 10, 12, (0, 0, 33)), "gold" if name == "main_brush" else "blue")
        p.collision = [proxy("cylinder", (12, 72), (0, 0, 15), (0, math.pi/2, 0)),
                       proxy("box", (77, 3, 16.5), (0, 11, 16.5)),
                       proxy("box", (3, 13.5, 16.5), (-74, 0, 16.5)),
                       proxy("box", (3, 13.5, 16.5), (74, 0, 16.5)),
                       proxy("box", (18, 12.5, 2), (0, 0, 31)),
                       proxy("box", (15, 5, 6), (0, 0, 39))]
        parts.append(p)

    p = Part("top_cover", "上盖 / service cover", (0, 0, 82), 0.35, (0, 20, 10), 120)
    lid = cylinder(175, 5).edges().fillet(1)
    for x, y in screw_xy:
        lid = lid.cut(cylinder(2.8, 7, (x, y, -1)))
    p.add("lid", lid, "shell")
    p.add("inset", cylinder(103, 0.6, (0, 0, 5)), "dark")
    p.add("grip", handle(40, 12, 7.4, (0, 20, 5.6)), "blue")
    p.add("button", cylinder(6, 1, (0, 72, 5.6)), "blue")
    # Separate convex sectors keep the four real screw holes open in collision.
    # The collision disk is divided into tiles; omit any tile touching a bore.
    # CAD visual stays smooth; collision holes are intentionally enlarged.
    cell = 10
    rows = {}
    for y in range(-165, 166, cell):
        row = []
        for x in range(-165, 166, cell):
            if math.hypot(abs(x)+cell/2, abs(y)+cell/2) > 175:
                continue
            if any(abs(x-sx) < cell/2+3.2 and abs(y-sy) < cell/2+3.2 for sx,sy in screw_xy):
                continue
            row.append(x)
        # Merge adjacent tiles into row strips, then equal strips across rows.
        runs = []
        for x in row:
            if runs and x == runs[-1][1] + cell:
                runs[-1] = (runs[-1][0], x)
            else:
                runs.append((x, x))
        for run in runs:
            rows.setdefault(run, []).append(y)
    for (x0, x1), ys in rows.items():
        bands = []
        for y in ys:
            if bands and y == bands[-1][1] + cell:
                bands[-1] = (bands[-1][0], y)
            else:
                bands.append((y, y))
        for y0, y1 in bands:
            p.collision.append(proxy("box", ((x1-x0+cell)/2, (y1-y0+cell)/2, 2.5),
                                     ((x0+x1)/2, (y0+y1)/2, 2.5)))
    p.collision.append(proxy("box", (20, 6, 3.7), (0, 20, 9.3)))
    parts.append(p)

    for i, (x, y) in enumerate(screw_xy):
        p = Part(f"screw_{i+1}", f"紧固件 {i+1} / fastener", (x, y, 87), 0.004,
                 (0, 0, 2), 30)
        screw = cylinder(2, 14, (0, 0, -14)).union(cylinder(4.5, 3))
        screw = screw.cut(box(6, 1.3, 1.4, (0, 0, 1.8)))
        screw = screw.cut(box(1.3, 6, 1.4, (0, 0, 1.8)))
        p.add("fastener", screw, "metal")
        p.collision = [proxy("cylinder", (2, 7), (0, 0, -7)),
                       proxy("cylinder", (4.5, 1.5), (0, 0, 1.5))]
        parts.append(p)
    add_module_seats(chassis, parts)
    return parts


def add_module_seats(chassis, parts):
    """Physical floors and guide rails, with 1 mm nominal radial/side clearance."""
    footprint = {"battery": (82, 49), "dustbin": (76, 59),
                 "main_brush": (154, 28), "mop_roller": (154, 28)}
    for p in parts:
        x, y, _ = p.pose_mm
        if p.name in footprint:
            w, d = footprint[p.name]
            seat = box(w+8, d+8, 4, (x, y, 8), 1)
            rails = box(w+8, d+8, 8, (x, y, 12), 1).cut(box(w+2, d+2, 10, (x, y, 11)))
            chassis.add(f"seat_{p.name}", seat.union(rails), "metal")
            chassis.collision.append(proxy("box", ((w+8)/2, (d+8)/2, 2), (x, y, 10)))
            for sign in (-1, 1):
                chassis.collision.append(proxy("box", (1.5, (d+8)/2, 4),
                                                (x+sign*(w/2+2.5), y, 16)))
                chassis.collision.append(proxy("box", ((w+2)/2, 1.5, 4),
                                                (x, y+sign*(d/2+2.5), 16)))
        elif p.name == "fan":
            seat = cylinder(30, 12, (x, y, 8)).cut(cylinder(27, 10, (x, y, 12)))
            chassis.add("seat_fan", seat, "metal")
            chassis.collision.append(proxy("cylinder", (27, 2), (x, y, 10)))
            for i in range(24):
                a = i*2*math.pi/24
                chassis.collision.append(proxy("box", (28.5*math.tan(math.pi/24), 1.3, 4),
                                                (x+28.5*math.cos(a), y+28.5*math.sin(a), 16),
                                                (0, 0, a+math.pi/2)))
        elif p.name.startswith("wheel"):
            rails = box(34, 68, 14, (x,y,8), 1).cut(box(28,62,16,(x,y,7)))
            chassis.add(f"seat_{p.name}", rails, "metal")
            for sign in (-1,1):
                chassis.collision.append(proxy("box", (1.5,34,7), (x+sign*15.5,y,15)))
                chassis.collision.append(proxy("box", (14,1.5,7), (x,y+sign*32.5,15)))


def fmt(values):
    return " ".join(f"{float(v):.9g}" for v in values)


def create_manifest_and_cad(parts, out=OUT, metadata=None, part_overrides=None):
    out = Path(out)
    for d in ("cad", "meshes", "mjcf", "preview"):
        (out / d).mkdir(parents=True, exist_ok=True)
    assembly = cq.Assembly(name="modular_vacuum")
    glb = trimesh.Scene()
    meta = {"schema_version": 1, "name": "Modular Vacuum v1",
            "design": "Original top-service manipulation prop; not ECOVACS CAD",
            "cad_units": "mm", "mesh_units": "m", "simulation_units": "SI",
            "frame": "+X right, +Y front, +Z up; chassis origin on bottom plane",
            "chassis_world_pose": [0, 0, TABLE_Z, 1, 0, 0, 0],
            "quaternion_order": "wxyz", "table_height_m": TABLE_Z,
            "latch_position_tolerance_m": 0.003,
            "latch_orientation_tolerance_rad": math.radians(6),
            "latch_speed_tolerance_m_s": 0.02,
            "latch_angular_speed_tolerance_rad_s": 0.2,
            "latch_penetration_tolerance_m": 0.0002,
            "parts": {}}
    meta.update(metadata or {})
    internal = [p.name for p in parts if not p.fixed and p.name not in ("chassis", "top_cover") and not p.name.startswith("screw")]
    for index, p in enumerate(parts):
        sub = cq.Assembly(name=p.name)
        meshes = []
        visual_info = []
        for component, shape, color in p.visuals:
            sub.add(shape, name=component, color=cq.Color(*COLORS[color]))
            vertices, faces = shape.val().tessellate(0.12, 0.15)
            mesh = trimesh.Trimesh(vertices=np.array([v.toTuple() for v in vertices])*0.001,
                                   faces=np.array(faces), process=True)
            mesh.update_faces(mesh.nondegenerate_faces())
            mesh.remove_unreferenced_vertices()
            if not mesh.is_watertight or not mesh.is_winding_consistent:
                raise ValueError(f"Invalid mesh topology: {p.name}/{component}")
            mesh.visual.vertex_colors = np.array(COLORS[color])*255
            mesh_name = f"{p.name}__{component}"
            (out / "meshes" / f"{mesh_name}.obj").write_text(trimesh.exchange.obj.export_obj(mesh))
            transform = np.eye(4)
            transform[:3, 3] = np.array(p.pose_mm)*0.001
            glb.add_geometry(mesh, node_name=mesh_name, geom_name=mesh_name, transform=transform)
            visual_info.append({"mesh": mesh_name, "color": color})
            meshes.append(mesh)
        sub.export(str(out / "cad" / f"{p.name}.step"))
        assembly.add(sub, name=p.name, loc=cq.Location(cq.Vector(*p.pose_mm)))
        combined = trimesh.util.concatenate(meshes)
        combined.export(out / "meshes" / f"{p.name}.stl")
        bounds = combined.bounds
        extents = bounds[1] - bounds[0]
        # Deliberately documented approximate mass/inertia, not manufacturer data.
        com = bounds.mean(axis=0)
        inertia = p.mass / 12 * np.array([extents[1]**2+extents[2]**2,
                                        extents[0]**2+extents[2]**2,
                                        extents[0]**2+extents[1]**2])
        tray_index = max(0, index-1)
        tray_x = -0.46 if tray_index < 6 else 0.46
        tray_y = -0.31 + (tray_index % 6) * 0.125
        if p.name == "top_cover":
            tray_x, tray_y = 0.46, 0.20
        if p.name.startswith("screw"):
            tray_x = 0.40 + (int(p.name[-1])-1)*0.04
            tray_y = -0.19
        # Keep roller modules away from the large cover parking area.
        if p.name == "mop_roller":
            tray_x, tray_y = 0.46, -0.34
        tray_pose = [tray_x, tray_y, TABLE_Z + 0.002 - bounds[0,2], 1, 0, 0, 0]
        if p.name.startswith("screw"):
            # Store slender screws on their side rather than balancing on tips.
            tray_pose = [tray_x, tray_y, TABLE_Z+0.0055, math.sqrt(.5), 0, math.sqrt(.5), 0]
        d = {"label": p.label, "fixed": p.fixed or p.name == "chassis", "mass_kg": p.mass,
             "inertia_model": "uniform bounding box approximation",
             "com_m": com.tolist(), "diaginertia_kg_m2": inertia.tolist(),
             "assembled_pose": [*(np.array(p.pose_mm)*0.001).tolist(), 1, 0, 0, 0],
             "grasp_pose_local": [*(np.array(p.grasp_mm)*0.001).tolist(), 1, 0, 0, 0],
             "grasp_approach_local": [0, 0, -1], "gripper_closing_axis_local": [1, 0, 0],
             "tool": "screwdriver_or_suction" if p.name.startswith("screw") else "parallel_jaw",
             "extraction_axis_chassis": [0, 0, 1],
             "clearance_m": p.clearance_mm*0.001,
             "bounds_local_m": bounds.tolist(), "visuals": visual_info,
             "collision": p.collision,
             "tray_pose_world": tray_pose}
        if d["fixed"]:
            d.update(remove_after=[], install_after=[])
        elif p.name.startswith("screw"):
            d.update(remove_after=[], install_after=["top_cover"])
        elif p.name == "top_cover":
            d.update(remove_after=[f"screw_{i}" for i in range(1, 5)], install_after=internal)
        else:
            d.update(remove_after=["top_cover"], install_after=[], install_requires_removed=["top_cover"])
        d.update((part_overrides or {}).get(p.name, {}))
        meta["parts"][p.name] = d
    for name, p in meta["parts"].items():
        if not p["fixed"]:
            parent = p.setdefault("mount_parent", "chassis")
            # Builders use parallel local frames; runtime composes full SE(3).
            p["mount_pose_parent"] = [*(np.array(p["assembled_pose"][:3])-
                                        meta["parts"][parent]["assembled_pose"][:3]), 1, 0, 0, 0]
    # Spring buttons are articulated details, not detachable service modules.
    # Include their rest shape in CAD/GLB; MJCF creates the actual sliding body.
    for button in meta.get("buttons", []):
        shape=box(6,12,5,(0,0,-2.5))
        name=button["name"]
        position=np.array(meta["parts"][button["parent"]]["assembled_pose"][:3])+button["pos_local"]
        cq.exporters.export(shape,str(out/"cad"/f"{name}.step"))
        assembly.add(shape,name=name,color=cq.Color(*COLORS["blue"]),
                     loc=cq.Location(cq.Vector(*(position*1000))))
        vertices,faces=shape.val().tessellate(.12,.15)
        mesh=trimesh.Trimesh(vertices=np.array([v.toTuple() for v in vertices])*.001,faces=faces,process=True)
        mesh.visual.vertex_colors=np.array(COLORS["blue"])*255
        transform=np.eye(4);transform[:3,3]=position
        glb.add_geometry(mesh,node_name=name,geom_name=name,transform=transform)
    for latch in meta.get("latches", []):
        name=latch['name']
        flap=cq.Workplane('YZ').center(0,-22).rect(43,49).extrude(3.3).edges('|X').fillet(4).translate((-.5,0,0))
        opening=cq.Workplane('YZ').center(0,-33.5).rect(26,6.5).extrude(5).edges('|X').fillet(2.4).translate((-1,0,0))
        shape=flap.cut(opening)
        cq.exporters.export(shape,str(out/'cad'/f'{name}.step'))
        position=np.array(meta['parts'][latch['parent']]['assembled_pose'][:3])+latch['pos_local']
        assembly.add(shape,name=name,color=cq.Color(*COLORS['dark']),loc=cq.Location(cq.Vector(*(position*1000))))
        vertices,faces=shape.val().tessellate(.12,.15)
        mesh=trimesh.Trimesh(vertices=np.array([v.toTuple() for v in vertices])*.001,faces=faces,process=True)
        if not mesh.is_watertight:raise ValueError(f'Invalid latch CAD: {name}')
        (out/'meshes'/f'{name}.obj').write_text(trimesh.exchange.obj.export_obj(mesh))
        mesh.visual.vertex_colors=np.array(COLORS['dark'])*255
        transform=np.eye(4);transform[:3,3]=position
        glb.add_geometry(mesh,node_name=name,geom_name=name,transform=transform)
    assembly.export(str(out / "cad" / "assembly.step"))
    glb.export(str(out / "assembly.glb"))
    (out / "manifest.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False)+"\n")
    return meta


def write_mjcf(meta, out=OUT):
    root = ET.Element("mujoco", model="modular_vacuum_assembly")
    ET.SubElement(root, "compiler", angle="radian", meshdir="../meshes", autolimits="true")
    ET.SubElement(root, "option", timestep="0.002", integrator="implicitfast", solver="Newton",
                  iterations="60", gravity="0 0 -9.81", cone="elliptic")
    ET.SubElement(root, "size", memory="128M")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1600", offheight="1200")
    ET.SubElement(visual, "quality", shadowsize="4096", offsamples="4")
    ET.SubElement(visual, "headlight", ambient="0.4 0.4 0.4", diffuse="0.6 0.6 0.6")
    ET.SubElement(visual, "map", znear="0.01", zfar="15")
    defaults = ET.SubElement(root, "default")
    ET.SubElement(defaults, "geom", friction="0.8 0.02 0.002", solref="0.008 1", solimp="0.95 0.99 0.001")
    v = ET.SubElement(defaults, "default", {"class": "visual"})
    ET.SubElement(v, "geom", type="mesh", contype="0", conaffinity="0", group="2", density="0")
    c = ET.SubElement(defaults, "default", {"class": "collision"})
    ET.SubElement(c, "geom", group="3", rgba="0.9 0.15 0.1 0.2", density="0")
    assets = ET.SubElement(root, "asset")
    for name, rgba in COLORS.items():
        ET.SubElement(assets, "material", name=name, rgba=fmt(rgba),
                      specular="0.3", shininess="0.35")
    for p in meta["parts"].values():
        for v in p["visuals"]:
            ET.SubElement(assets, "mesh", name=v["mesh"], file=v["mesh"]+".obj")
    for latch in meta.get('latches',[]):
        ET.SubElement(assets,'mesh',name=latch['name'],file=latch['name']+'.obj')
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1", diffuse="0.8 0.8 0.8", directional="true")
    ET.SubElement(world, "light", pos="1 1 1.6", dir="-1 -1 -1", diffuse="0.5 0.5 0.5")
    ET.SubElement(world, "geom", name="floor", type="plane", size="3 3 0.05", rgba="0.10 0.13 0.17 1")
    ET.SubElement(world, "geom", name="workbench", type="box", size="0.72 0.53 0.03",
                  pos=f"0 0 {TABLE_Z-0.03}", rgba="0.30 0.37 0.42 1")
    for name in ("wheel_left", "wheel_right"):
        if name in meta["parts"] and not meta["parts"][name]["fixed"]:
            x, y, _ = meta["parts"][name]["tray_pose_world"][:3]
            for sign in (-1,1):
                ET.SubElement(world, "geom", name=f"rest_{name}_{sign}", type="box",
                              size="0.016 0.003 0.005", pos=fmt((x,y+sign*.025,TABLE_Z+.005)),
                              rgba="0.16 0.22 0.26 1")
    for name, p in meta["parts"].items():
        pose = np.array(p["assembled_pose"][:3]) + [0, 0, TABLE_Z]
        body = ET.SubElement(world, "body", name=name, pos=fmt(pose))
        if not p["fixed"]:
            ET.SubElement(body, "freejoint", name=f"joint_{name}")
        ET.SubElement(body, "inertial", pos=fmt(p["com_m"]), mass=str(p["mass_kg"]),
                      diaginertia=fmt(p["diaginertia_kg_m2"]))
        for v in p["visuals"]:
            ET.SubElement(body, "geom", name=v["mesh"], mesh=v["mesh"], material=v["color"],
                          **{"class": "visual"})
        for i, g in enumerate(p["collision"]):
            attrs = {k: fmt(value) if isinstance(value, (list, tuple)) else value for k, value in g.items()}
            ET.SubElement(body, "geom", name=f"col_{name}_{i}", **{"class": "collision"}, **attrs)
        if not p["fixed"]:
            ET.SubElement(body, "site", name=f"grasp_{name}", pos=fmt(p["grasp_pose_local"][:3]),
                          size="0.003", rgba="1 0.55 0.1 1", group="4")
        # Attach target sites to their actual mating parent, including loose subassemblies.
        for child, cp in meta["parts"].items():
            if not cp["fixed"] and cp.get("mount_parent", "chassis") == name:
                ET.SubElement(body, "site", name=f"target_{child}", pos=fmt(cp["mount_pose_parent"][:3]),
                              type="sphere", size="0.002", rgba="0.2 0.9 0.5 0.7", group="4")
        for button in meta.get("buttons", []):
            if button["parent"] != name:
                continue
            bb = ET.SubElement(body, "body", name=button["name"], pos=fmt(button["pos_local"]))
            ET.SubElement(bb, "joint", name=button["name"], type="slide", axis="0 0 -1",
                          range="0 0.004", stiffness="100", damping="1", springref="0")
            ET.SubElement(bb, "geom", name=button["name"], type="box", size="0.003 0.006 0.0025",
                          rgba="0.1 0.55 0.9 1", mass="0.003")
            ET.SubElement(bb, "site", name=f"press_{button['name']}", pos="0 0 0.0025",
                          size="0.002", group="4", rgba="1 0.5 0.1 1")
        for latch in meta.get('latches',[]):
            if latch['parent']!=name:continue
            bb=ET.SubElement(body,'body',name=latch['name'],pos=fmt(latch['pos_local']))
            ET.SubElement(bb,'joint',name=latch['name'],type='hinge',axis=fmt(latch['axis']),
                          range=fmt(latch['range_rad']),stiffness=str(latch['stiffness_nm_rad']),
                          damping=str(latch['damping_nms_rad']),springref='0')
            mass=latch['mass_kg'];x,y,z=.0033,.043,.049
            inertia=mass/12*np.array([y*y+z*z,x*x+z*z,x*x+y*y])
            ET.SubElement(bb,'inertial',pos='.00115 0 -.022',mass=str(mass),diaginertia=fmt(inertia))
            ET.SubElement(bb,'geom',name=latch['name']+'_coarse',mesh=latch['name'],material='dark',**{'class':'visual'})
            for i,g in enumerate(latch['collision']):
                attrs={k:fmt(value) if isinstance(value,(list,tuple)) else value for k,value in g.items()}
                ET.SubElement(bb,'geom',name=f'col_{latch["name"]}_{i}',**{'class':'collision'},**attrs)
            ET.SubElement(bb,'site',name='pull_'+latch['name'],pos='.003 0 -.041',size='.002',group='4',rgba='1 .5 .1 1')
    equality = ET.SubElement(root, "equality")
    for name, p in meta["parts"].items():
        if not p["fixed"]:
            ET.SubElement(equality, "weld", name=f"mount_{name}", body1=name, body2=p.get("mount_parent", "chassis"),
                          active="true", solref="0.004 1", solimp="0.999 0.999 0.001", torquescale="1")
    # Stop adjacent fixed surfaces from numerically fighting their own mounting weld.
    # No body-pair exclusions: released parts must still collide with the chassis.
    ET.indent(root)
    ET.ElementTree(root).write(Path(out) / "mjcf" / "scene.xml", encoding="unicode")


def main():
    parts = make_parts()
    meta = create_manifest_and_cad(parts)
    write_mjcf(meta)
    print(f"Built {len(parts)} rigid parts ({len(parts)-1} detachable) in {OUT}")


if __name__ == "__main__":
    main()
