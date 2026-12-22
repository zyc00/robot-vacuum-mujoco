"""Render actual MuJoCo geometry and a labelled kinematic assembly illustration.

The exploded view and animation are illustrations, not controller rollouts.
"""
from __future__ import annotations

import argparse
import os
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .task import ASSET_DIR, VacuumTask


def font(size, bold=False):
    path = "/usr/share/fonts/truetype/dejavu/DejaVuSans" + ("-Bold" if bold else "") + ".ttf"
    return ImageFont.truetype(path, size)


def render(task, renderer, *, lookat=(0, 0, .48), distance=.8, elevation=-42, azimuth=125):
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = lookat
    camera.distance = distance
    camera.azimuth = azimuth
    camera.elevation = elevation
    opt = mujoco.MjvOption()
    opt.geomgroup[3] = 0
    opt.sitegroup[4] = 0
    renderer.update_scene(task.data, camera=camera, scene_option=opt)
    return Image.fromarray(renderer.render())


def exploded_pose(task, name, scale=1):
    pose = task.target_pose(name)
    delta = {
        "wheel_left": (-.09, 0, .07), "wheel_right": (.09, 0, .07),
        "battery": (0, -.015, .115), "fan": (.015, .02, .11),
        "dustbin": (-.015, .02, .11), "main_brush": (0, -.06, .08),
        "mop_roller": (0, -.105, .04), "top_cover": (0, 0, .30),
    }.get(name, (0, 0, .35))
    pose[:3] += np.array(delta)*scale
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--animate", action="store_true")
    args = parser.parse_args()
    out = ASSET_DIR / "preview"
    out.mkdir(exist_ok=True)
    task = VacuumTask()
    with mujoco.Renderer(task.model, height=800, width=1000) as renderer:
        task.reset()
        assembled = render(task, renderer, distance=.72)
        assembled.save(out / "assembled.png")
        # Lift only the cover and fasteners beyond the camera for a clear service view.
        for n in ("top_cover", "screw_1", "screw_2", "screw_3", "screw_4"):
            pose = task.target_pose(n)
            pose[0] = 3
            task.set_pose_for_preview(n, pose)
        opened = render(task, renderer, distance=.72, elevation=-62)
        opened.save(out / "open.png")
        task.reset()
        for n in task.movable:
            task.set_pose_for_preview(n, exploded_pose(task, n))
        exploded = render(task, renderer, lookat=(0, 0, .64), distance=1.15, elevation=-27)
        exploded.save(out / "exploded.png")
        task.reset("disassembled")
        render(task, renderer, lookat=(0, 0, .42), distance=1.55, elevation=-65).save(out / "parts_layout.png")
    sheet = Image.new("RGB", (1800, 1090), "#0d1822")
    draw = ImageDraw.Draw(sheet)
    draw.text((45, 28), "MODULAR VACUUM / ASSEMBLY ASSET", font=font(34, True), fill="#edf4f5")
    draw.text((45, 79), "13 rigid parts   |   12 removable   |   350 mm body   |   MuJoCo + STEP", font=font(20), fill="#97b9c8")
    panels = [(assembled, "01  ASSEMBLED"), (opened, "02  SERVICE VIEW"), (exploded, "03  EXPLODED VIEW")]
    for i, (img, title) in enumerate(panels):
        x = 30 + 590*i
        draw.text((x+10, 140), title, font=font(22, True), fill="#f0b95e")
        resized = img.resize((580, 464), Image.Resampling.LANCZOS)
        sheet.paste(resized, (x, 180))
    draw.line((45, 680, 1755, 680), fill="#315064", width=2)
    labels = [
        ("REMOVE", "4 fasteners  >  top cover  >  7 internal modules"),
        ("INSTALL", "7 internal modules  >  top cover  >  4 fasteners"),
        ("MODULES", "2 wheels / battery / fan / dust bin / main brush / mop roller"),
        ("AGENT HOOKS", "Grasp sites / target poses / free bodies / guarded mount events"),
    ]
    for i, (head, body) in enumerate(labels):
        y = 716+i*58
        draw.text((45,y), head, font=font(18, True), fill="#68c1cf")
        draw.text((250,y-2), body, font=font(22), fill="#e3edf1")
    draw.text((45, 990), "Original training design. Top-service layout; simplified latches; approximate inertias.",
              font=font(19), fill="#9ab0bb")
    draw.text((45, 1025), "Exploded views are kinematic illustrations, not robot execution or a faithful T90 Pro reconstruction.",
              font=font(17), fill="#9ab0bb")
    sheet.save(out / "overview.png")
    if args.animate:
        frames = []
        task.reset()
        with mujoco.Renderer(task.model, height=600, width=800) as renderer:
            for t in np.concatenate([np.zeros(10), np.linspace(0,1,45), np.ones(15), np.linspace(1,0,45), np.zeros(10)]):
                t = t*t*(3-2*t)
                for n in task.movable:
                    task.set_pose_for_preview(n, exploded_pose(task, n, t), forward=False)
                mujoco.mj_forward(task.model, task.data)
                img = render(task, renderer, lookat=(0,0,.63), distance=1.12, elevation=-30)
                d = ImageDraw.Draw(img)
                d.rectangle((0,0,800,65), fill="#0d1822")
                d.text((22,12), "ASSEMBLY EXPLORER", font=font(21,True), fill="#e3edf1")
                d.text((22,39), "Kinematic illustration / no robot controller", font=font(13), fill="#91b6c7")
                frames.append(img)
        frames[0].save(out / "assembly.gif", save_all=True, append_images=frames[1:], duration=50, loop=0, optimize=False)
    print(f"Previews: {out}")


if __name__ == "__main__":
    main()
