"""Private localhost evaluator; the solver only receives a JSON action API."""
from __future__ import annotations

import argparse
import base64
import hashlib
import io
import json
from pathlib import Path
import secrets
import time

from aiohttp import web
import mujoco
import numpy as np
from PIL import Image

from robot_bench.dual_yam import ARMS, CASES, ROOT, DualYamTask


class Evaluation:
    def __init__(self, output):
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.task = DualYamTask()
        self.renderer = None
        self.episode = 0
        self.active = False
        self.actions = []
        self.results = []
        self.start = time.time()
        self.fingerprint = self.hash_sources()

    @staticmethod
    def hash_sources():
        paths = [ROOT / 'robot_bench' / f for f in ('dual_yam.py', 'yam_server.py', 'task.py')]
        paths += list((ROOT / 'assets/maintenance_vacuum').rglob('*'))
        paths += list((ROOT / 'assets/robots/i2rt_yam').rglob('*'))
        return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sorted(paths) if p.is_file()}

    def finish(self):
        if not self.active:
            return {'error': 'No active episode'}
        s = self.task
        folder = self.output / f'{self.episode:03d}_{s.case}'
        folder.mkdir(exist_ok=True)
        trace = s.trace
        np.savez_compressed(folder / 'trajectory.npz', time=np.array([r[0] for r in trace]),
                            qpos=np.array([r[1] for r in trace]), ctrl=np.array([r[2] for r in trace]),
                            eq_active=np.array([r[3] for r in trace]))
        result = {'episode': self.episode, 'case': s.case, 'success': bool(s.success),
                  'simulation_seconds': float(s.data.time), 'actions': len(self.actions),
                  'warnings': int(s.data.warning.number.sum()), 'final': s.observation()}
        (folder / 'result.json').write_text(json.dumps(result, indent=2))
        (folder / 'actions.json').write_text(json.dumps(self.actions, indent=2))
        self.results.append({k: v for k, v in result.items() if k != 'final'})
        (self.output / 'results.json').write_text(json.dumps(self.results, indent=2))
        self.active = False
        return result

    def render(self, view='overview'):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.task.model, height=720, width=960)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [0, 0, .56]
        camera.distance, camera.azimuth, camera.elevation = 1.75, 115, -35
        if view == 'front':
            camera.azimuth = -90
        elif view == 'top':
            camera.azimuth, camera.elevation, camera.distance = 90, -89, 1.55
        elif view == 'roller':
            camera.lookat[:] = [-.25, -.10, .5]
            camera.distance, camera.azimuth, camera.elevation = .85, -100, -45
        elif view == 'tank':
            camera.lookat[:] = [.3, .05, .62]
            camera.distance, camera.azimuth, camera.elevation = 1.0, 30, -30
        elif view != 'overview':
            raise ValueError('Unknown camera')
        opt = mujoco.MjvOption()
        opt.geomgroup[3] = 0
        opt.sitegroup[4] = 0
        self.renderer.update_scene(self.task.data, camera=camera, scene_option=opt)
        stream = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(stream, format='PNG')
        return base64.b64encode(stream.getvalue()).decode()

    def command(self, message):
        command = message.pop('command')
        s = self.task
        if command == 'info':
            return {'cases': CASES, 'arms': ARMS, 'units': 'metres, radians, wxyz',
                    'joint_limits': s.model.actuator_ctrlrange[s.arm_u['left']].tolist(),
                    'gripper_limits': [-.005, .0475], 'max_joint_command_speed': 1.5,
                    'state_observation': 'privileged simulation state; not vision-only',
                    'contact_grasp': True, 'grasp_welds': False,
                    'part_specifications': s.parts, 'max_episode_seconds': 180}
        if command == 'reset':
            if self.active:
                self.finish()
            if self.episode >= 80:
                raise ValueError('80 episode development budget exhausted')
            self.episode += 1
            self.actions = []
            result = s.reset_case(**message)
            self.active = True
            return result
        if command == 'observe':
            return s.observation()
        if command == 'ik':
            return s.ik(**message)
        if command == 'render':
            return {'png_base64': self.render(**message)}
        if command == 'finish':
            return self.finish()
        if not self.active:
            raise ValueError('Reset an episode before issuing actions')
        if s.data.time >= 180:
            raise ValueError('Episode simulation time exhausted; finish or reset')
        self.actions.append({'time': float(s.data.time), 'command': command, **message})
        if command == 'move':
            return s.move(**message)
        if command in ('release', 'latch'):
            getattr(s, command)(**message)
            s._record()
            return s.observation()
        raise ValueError('Allowed actions are move, release, latch')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--port', type=int, default=8876)
    args = p.parse_args()
    evaluation = Evaluation(args.output)
    token = secrets.token_urlsafe(24)
    connection = {'url': f'http://127.0.0.1:{args.port}/{token}/api'}
    (args.output / 'connection.json').write_text(json.dumps(connection))
    (args.output / 'connection.json').chmod(0o600)
    (args.output / 'source_hashes.json').write_text(json.dumps(evaluation.fingerprint, indent=2))
    async def handle(request):
        try:
            message = await request.json()
            result = evaluation.command(message)
            return web.json_response({'ok': True, 'result': result})
        except (ValueError, TypeError, KeyError) as exc:
            return web.json_response({'ok': False, 'error': str(exc)}, status=400)
    app = web.Application(client_max_size=64 * 1024)
    app.router.add_post(f'/{token}/api', handle)
    web.run_app(app, host='127.0.0.1', port=args.port, print=lambda _: print('Evaluator listening on localhost', flush=True))


if __name__ == '__main__':
    main()
