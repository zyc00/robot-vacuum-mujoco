"""Small remote viewer: actual MuJoCo/EGL frames, isolated state per browser tab."""
from __future__ import annotations

import argparse
import asyncio
import io
import json
import math
import os
from pathlib import Path
import secrets
import time

os.environ.setdefault("MUJOCO_GL", "egl")

from aiohttp import web
import mujoco
from PIL import Image

from .task import ASSET_DIR, VacuumTask


PRESETS = {
    "all": ((.02, .04, .55), 1.7, 90, -38),
    "robot": ((-.25, -.05, .48), .72, 90, -65),
    "roller": ((-.27, -.06, .55), .95, 105, -37),
    "tank": ((.35, .10, .65), 1.12, 75, -33),
}


class View:
    def __init__(self):
        self.task = VacuumTask(ASSET_DIR.parent / "maintenance_vacuum")
        self.camera = mujoco.MjvCamera()
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = 0
        self.option.sitegroup[4] = 0
        self.renderer = mujoco.Renderer(self.task.model, height=720, width=1200)
        self.paused = False
        self.mode = "assembled"
        self.last = time.monotonic()
        self.preset("all")

    def preset(self, name):
        lookat, distance, azimuth, elevation = PRESETS[name]
        self.camera.lookat[:] = lookat
        self.camera.distance = distance
        self.camera.azimuth = azimuth
        self.camera.elevation = elevation

    def command(self, command):
        action = command.get("action")
        if action == "camera":
            values = [float(command.get(n, 0)) for n in ("dx", "dy", "zoom", "pan")]
            if not all(math.isfinite(v) and abs(v) <= 2000 for v in values):
                raise ValueError("Invalid camera movement")
            dx, dy, zoom, pan = values
            if pan:
                angle = math.radians(self.camera.azimuth)
                scale = self.camera.distance / 720
                self.camera.lookat[0] += math.sin(angle) * dx * scale
                self.camera.lookat[1] -= math.cos(angle) * dx * scale
                self.camera.lookat[2] += dy * scale
            else:
                self.camera.azimuth = (self.camera.azimuth - dx * .3) % 360
                self.camera.elevation = max(-89, min(10, self.camera.elevation - dy * .3))
            self.camera.distance = max(.2, min(4, self.camera.distance * math.exp(max(-1, min(1, zoom * .001)))))
        elif action == "preset":
            self.preset(command["name"])
        elif action == "pause":
            if self.mode not in ("exploded","tank_open"):
                self.paused = not self.paused
        elif action == "mode":
            mode = command["name"]
            if mode not in ("assembled", "disassembled", "exploded", "tank_open"):
                raise ValueError("Unknown scene mode")
            self.mode = mode
            self.task.reset("disassembled" if mode == "disassembled" else "assembled")
            self.paused = mode in ("exploded","tank_open")
            if mode == "exploded":
                # Pure geometry inspection. No physics stepping or policy claim.
                pose = self.task.target_pose("roller"); pose[2] += .16
                self.task.set_pose_for_preview("roller", pose)
                pose = self.task.pose("end_cap"); pose[0] -= .065
                self.task.set_pose_for_preview("end_cap", pose)
                pose = self.task.target_pose("scraper"); pose[2] += .08; pose[1] += .04
                self.task.set_pose_for_preview("scraper", pose)
                pose = self.task.target_pose("water_tank"); pose[2] += .22
                self.task.set_pose_for_preview("water_tank", pose)
            elif mode=='tank_open':
                self.task.release('water_tank')
                pose=self.task.target_pose('water_tank');pose[2]+=.22
                self.task.set_pose_for_preview('water_tank',pose)
                q=int(self.task.model.joint('tank_lid_latch').qposadr[0])
                self.task.data.qpos[q]=1.05
                self.task.release('water_tank_lid')
                pose=self.task.target_pose('water_tank_lid');pose[2]+=.11
                self.task.set_pose_for_preview('water_tank_lid',pose)
                self.preset('tank');self.camera.lookat[2]=.87;self.camera.distance=.78;self.camera.azimuth=135
            self.last = time.monotonic()
        elif action == "sites":
            self.option.sitegroup[4] = not self.option.sitegroup[4]
        else:
            raise ValueError("Unknown command")

    def frame(self):
        now = time.monotonic()
        if not self.paused:
            steps = max(1, min(100, round((now - self.last) / self.task.model.opt.timestep)))
            mujoco.mj_step(self.task.model, self.task.data, nstep=steps)
        self.last = now
        self.renderer.update_scene(self.task.data, camera=self.camera, scene_option=self.option)
        buf = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(buf, format="JPEG", quality=85)
        return buf.getvalue()

    def status(self):
        return {"time": round(self.task.data.time, 2), "mode": self.mode,
                "paused": self.paused, "sites": bool(self.option.sitegroup[4]),
                "parts": {name: self.task.mounted(name) for name in self.task.movable}}


def make_app(token):
    app = web.Application(client_max_size=4096)
    root = "/" + token
    active = set()

    async def index(request):
        return web.FileResponse(Path(__file__).with_name("web_viewer.html"), headers={
            "Cache-Control": "no-store", "Referrer-Policy": "no-referrer"})

    async def gallery(request):
        return web.FileResponse(Path(__file__).with_name("render_gallery.html"), headers={
            "Cache-Control": "no-store", "Referrer-Policy": "no-referrer"})

    async def render_image(request):
        name = request.match_info["name"]
        if name not in ("hero", "roller", "exploded", "tank", "tank_open", "hero_before", "roller_before"):
            raise web.HTTPNotFound()
        extension = request.match_info["extension"]
        path = ASSET_DIR.parent / "maintenance_vacuum" / "appearance" / "renders" / (name + "." + extension)
        if not path.is_file():
            raise web.HTTPNotFound(text="Render has not been generated yet.")
        return web.FileResponse(path, headers={"Cache-Control": "no-cache"})

    async def socket(request):
        if len(active) >= 4:
            raise web.HTTPServiceUnavailable(text="Close another viewer tab first.")
        ws = web.WebSocketResponse(max_msg_size=4096, heartbeat=30)
        await ws.prepare(request)
        active.add(ws)
        view = None
        try:
            view = View()
            async for message in ws:
                if message.type != web.WSMsgType.TEXT:
                    continue
                try:
                    command = json.loads(message.data)
                    if not isinstance(command, dict):
                        raise ValueError("Expected an object")
                    if command.get("action") == "frame":
                        # One requested frame at a time avoids a slow-link backlog.
                        await asyncio.sleep(max(0, .05 - (time.monotonic() - view.last)))
                        await ws.send_bytes(view.frame())
                    else:
                        view.command(command)
                    await ws.send_json(view.status())
                except (ValueError, KeyError, TypeError, OverflowError) as exc:
                    await ws.send_json({"error": str(exc)})
        finally:
            active.discard(ws)
            if view is not None:
                view.renderer.close()
        return ws

    async def close_sockets(app):
        await asyncio.gather(*(ws.close() for ws in tuple(active)))

    app.router.add_get(root + "/", index)
    app.router.add_get(root + "/ws", socket)
    app.router.add_get(root + "/gallery/", gallery)
    app.router.add_get(root + "/renders/{name}.{extension:png|webp}", render_image)
    app.on_shutdown.append(close_sockets)
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--token-file", type=Path, default=Path(".cache/viewer-token"))
    args = parser.parse_args()
    args.token_file.parent.mkdir(parents=True, exist_ok=True)
    if not args.token_file.exists():
        args.token_file.write_text(secrets.token_urlsafe(24))
        args.token_file.chmod(0o600)
    token = args.token_file.read_text().strip()
    if not token or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for c in token):
        raise ValueError("Invalid viewer token")
    print(f"MuJoCo viewer ready: http://{args.host}:{args.port}/{token}/", flush=True)
    web.run_app(make_app(token), host=args.host, port=args.port, access_log=None)


if __name__ == "__main__":
    main()
