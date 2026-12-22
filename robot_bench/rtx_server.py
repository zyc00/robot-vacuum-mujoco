"""Real-time MuJoCo + RTX benchmark, with a read-only browser stream."""
from __future__ import annotations

import argparse
import asyncio
import base64
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import io
import json
from pathlib import Path
import secrets
import time

from aiohttp import web
import numpy as np
from PIL import Image

from robot_bench.dual_yam import ROOT
from robot_bench.rtx_renderer import RTXRenderer
from robot_bench.yam_server import Evaluation


class LiveEvaluation(Evaluation):
    def __init__(self, output, width=1280, height=720):
        super().__init__(output)
        self.renderer = RTXRenderer(self.task, self.output / 'rtx', width, height)
        self.task.reset_case('roller_remove')
        self.jpeg = b''
        self.frame_id = 0
        self.frame_times = deque(maxlen=180)
        self.last_status = {}
        self.requested_view = 'overview'
        self.current_view = 'overview'
        self.busy = False
        self.clock_origin = 0
        self.sim_origin = 0
        self.next_render_time = 0
        self.task.frame_hook = self.on_step
        print('RTX scene warming up...', flush=True)
        for _ in range(60):
            self.publish_frame()

    @staticmethod
    def hash_sources():
        import hashlib
        sources = Evaluation.hash_sources()
        for name in ('rtx_server.py', 'rtx_renderer.py', 'rtx_scene.py'):
            path = ROOT / 'robot_bench' / name
            sources[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
        return sources

    def publish_frame(self):
        begin = time.perf_counter()
        if self.requested_view != self.current_view:
            self.renderer.set_view(self.requested_view)
            self.current_view = self.requested_view
        pixels = self.renderer.render()
        stream = io.BytesIO()
        Image.fromarray(pixels[..., :3]).save(stream, format='JPEG', quality=90)
        self.jpeg = stream.getvalue()
        self.frame_id += 1
        self.frame_times.append(time.perf_counter() - begin)
        self.last_status = {'frame': self.frame_id, 'simulation_time': self.task.data.time,
                            'case': self.task.case, 'success': self.task.success,
                            'physics_hz': 500, 'target_stream_fps': 30,
                            'render_encode_ms': 1000*self.frame_times[-1],
                            'render_encode_p95_ms': float(np.percentile(self.frame_times, 95)*1000),
                            'view': self.current_view, 'renderer': 'Omniverse RTX RealTimePathTracing',
                            'busy': self.busy, 'frame_generation': False,
                            'state_mode': 'advancing' if self.busy else 'paused between actions'}

    def on_step(self):
        if self.task.data.time + 1e-9 < self.next_render_time:
            return
        self.publish_frame()
        self.next_render_time += 1/30
        deadline = self.clock_origin + self.task.data.time - self.sim_origin
        delay = deadline - time.perf_counter()
        if delay > 0:
            time.sleep(delay)

    def render(self, view='overview'):
        self.renderer.set_view(view)
        for _ in range(6):
            pixels = self.renderer.render()
        self.renderer.set_view(self.current_view)
        stream = io.BytesIO()
        Image.fromarray(pixels).save(stream, format='PNG')
        return base64.b64encode(stream.getvalue()).decode()

    def command(self, message):
        action = message.get('command')
        self.busy = action == 'move'
        if self.busy:
            self.clock_origin = time.perf_counter()
            self.sim_origin = self.task.data.time
            self.next_render_time = self.task.data.time + 1/30
        try:
            result = super().command(message)
            if action == 'info':
                result.update({'renderer': 'NVIDIA ovrtx RealTimePathTracing',
                               'realtime_actions': True, 'physics_hz': 500,
                               'render_resolution': [1280, 720], 'target_stream_fps': 30})
            return result
        finally:
            self.busy = False


async def serve(args):
    executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='physics-rtx')
    loop = asyncio.get_running_loop()
    evaluation = await loop.run_in_executor(executor, LiveEvaluation, args.output, args.width, args.height)
    lock = asyncio.Lock()
    api_token, view_token = secrets.token_urlsafe(24), secrets.token_urlsafe(18)
    connection = {'url': f'http://127.0.0.1:{args.port}/{api_token}/api'}
    viewer = {'url': f'http://127.0.0.1:{args.port}/{view_token}/', 'path': f'/{view_token}/'}
    (args.output / 'connection.json').write_text(json.dumps(connection))
    (args.output / 'connection.json').chmod(0o600)
    (args.output / 'viewer.json').write_text(json.dumps(viewer))
    (args.output / 'source_hashes.json').write_text(json.dumps(evaluation.fingerprint, indent=2))

    async def api(request):
        try:
            message = await request.json()
            async with lock:
                result = await loop.run_in_executor(executor, evaluation.command, message)
            return web.json_response({'ok': True, 'result': result})
        except (ValueError, TypeError, KeyError) as exc:
            return web.json_response({'ok': False, 'error': str(exc)}, status=400)

    async def index(request):
        return web.Response(text=(ROOT / 'robot_bench/rtx_viewer.html').read_text(), content_type='text/html')

    async def status(request):
        return web.json_response(evaluation.last_status)

    async def snapshot(request):
        return web.Response(body=evaluation.jpeg, content_type='image/jpeg', headers={'Cache-Control': 'no-store'})

    async def websocket(request):
        ws = web.WebSocketResponse(heartbeat=20, max_msg_size=4096)
        await ws.prepare(request)
        async def stream():
            last = -1
            while not ws.closed:
                if last != evaluation.frame_id:
                    last = evaluation.frame_id
                    await ws.send_json(evaluation.last_status)
                    await ws.send_bytes(evaluation.jpeg)
                await asyncio.sleep(1/30)
        sender = asyncio.create_task(stream())
        try:
            async for message in ws:
                if message.type == web.WSMsgType.TEXT:
                    try:
                        payload = json.loads(message.data)
                        if payload.get('view') in ('overview', 'front', 'top', 'roller', 'tank'):
                            evaluation.requested_view = payload['view']
                        if 'ping' in payload:
                            await ws.send_json({'pong': payload['ping']})
                    except (ValueError, TypeError):
                        pass
        finally:
            sender.cancel()
        return ws

    async def idle_render():
        while True:
            start = time.perf_counter()
            if not lock.locked():
                async with lock:
                    await loop.run_in_executor(executor, evaluation.publish_frame)
            await asyncio.sleep(max(.001, 1/30-(time.perf_counter()-start)))

    app = web.Application(client_max_size=64*1024)
    app.router.add_post(f'/{api_token}/api', api)
    app.router.add_get(f'/{view_token}/', index)
    app.router.add_get(f'/{view_token}/ws', websocket)
    app.router.add_get(f'/{view_token}/status', status)
    app.router.add_get(f'/{view_token}/snapshot.jpg', snapshot)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, '127.0.0.1', args.port).start()
    task = asyncio.create_task(idle_render())
    print(f'Ready: RTX browser viewer on localhost:{args.port}; connection files in {args.output}', flush=True)
    try:
        await asyncio.Future()
    finally:
        task.cancel()
        await runner.cleanup()
        await loop.run_in_executor(executor, evaluation.renderer.close)
        executor.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / '.cache/yam-rtx-evaluation')
    parser.add_argument('--port', type=int, default=8877)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    asyncio.run(serve(args))


if __name__ == '__main__':
    main()
