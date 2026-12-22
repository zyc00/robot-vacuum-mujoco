"""Measure actual RTX + MuJoCo throughput, without synthetic frame generation."""
import argparse
import json
from pathlib import Path
import time

import mujoco
import numpy as np
from PIL import Image

from robot_bench.dual_yam import DualYamTask, ROOT
from robot_bench.rtx_renderer import RTXRenderer


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--frames', type=int, default=180)
    p.add_argument('--width', type=int, default=1280)
    p.add_argument('--height', type=int, default=720)
    p.add_argument('--output', type=Path, default=ROOT / '.cache/rtx')
    args = p.parse_args()
    task = DualYamTask()
    task.reset_case('roller_remove')
    renderer = RTXRenderer(task, args.output, args.width, args.height)
    print('Warming up RTX scene...', flush=True)
    for _ in range(90):
        pixels = renderer.render()
    Image.fromarray(pixels).save(args.output / 'overview.png')
    times, physics_times = [], []
    start = time.perf_counter()
    for frame in range(args.frames):
        tick = time.perf_counter()
        for side, sign in [('left', 1), ('right', -1)]:
            task.data.ctrl[task.arm_u[side][0]] = sign * .15 * np.sin(frame / 40.)
        for _ in range(round((frame+1)*500/30)-round(frame*500/30)):
            mujoco.mj_step(task.model, task.data)
        physics_times.append(time.perf_counter()-tick)
        pixels = renderer.render()
        times.append(time.perf_counter()-tick)
        if frame % 60 == 0:
            print(f'frame {frame}: {1/times[-1]:.1f} fps', flush=True)
    elapsed = time.perf_counter()-start
    Image.fromarray(pixels).save(args.output / 'moving.png')
    report = {'renderer': 'NVIDIA ovrtx RealTimePathTracing', 'resolution': [args.width, args.height],
              'frames': args.frames, 'warmup_frames': 90, 'elapsed_seconds': elapsed,
              'mean_fps': args.frames/elapsed, 'frame_ms_p50': float(np.median(times)*1000),
              'frame_ms_p95': float(np.percentile(times,95)*1000),
              'physics_ms_p50': float(np.median(physics_times)*1000),
              'simulated_seconds': args.frames/30, 'real_time_factor': (args.frames/30)/elapsed,
              'frame_generation': False, 'physics_hz': 500, 'target_render_hz': 30,
              'physics_warnings': int(task.data.warning.number.sum()),
              'measurement': 'Dynamic two-arm motion, rendering and CPU RGB readback; excludes browser encoding/network.'}
    (args.output / 'performance.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
    task.reset_case('water_tank_lid_remove')
    renderer.set_view('tank')
    renderer.camera = __import__('robot_bench.rtx_scene', fromlist=['camera_matrix']).camera_matrix((.8, -1., 1.), (.1, -.2, .5))
    for _ in range(45):
        pixels=renderer.render()
    Image.fromarray(pixels).save(args.output / 'tank.png')
    renderer.close()


if __name__ == '__main__':
    main()
