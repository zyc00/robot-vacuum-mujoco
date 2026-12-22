"""Render an independently replayed action log as an RTX video.

All part motion is re-simulated from motor actions. This is labelled replay,
not a live policy run and not a kinematic animation used to claim success.
"""
import argparse
import json
from pathlib import Path
import subprocess

from PIL import Image

from robot_bench.dual_yam import DualYamTask
from robot_bench.rtx_renderer import RTXRenderer
from robot_bench.rtx_scene import camera_matrix


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('episode', type=Path)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--view', choices=['overview', 'front', 'top', 'roller', 'tank'], default='overview')
    args = p.parse_args()
    expected = json.loads((args.episode / 'result.json').read_text())
    actions = json.loads((args.episode / 'actions.json').read_text())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    task = DualYamTask()
    task.reset_case(expected['case'])
    renderer = RTXRenderer(task, args.output.parent / 'runtime', 1280, 720)
    renderer.set_view(args.view)
    # Elevated task cameras keep wrist housings from occluding table contacts.
    if args.view == 'roller':
        renderer.camera = camera_matrix((-.25, -.48, 1.4), (-.25, -.26, .43))
    elif args.view == 'tank':
        renderer.camera = camera_matrix((.27, -.42, 1.45), (.27, -.19, .47))
    for _ in range(60):
        renderer.render()
    video = subprocess.Popen(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo',
                               '-pixel_format', 'rgb24', '-video_size', '1280x720',
                               '-framerate', '30', '-i', '-', '-an', '-c:v', 'libx264',
                               '-preset', 'fast', '-crf', '20', '-pix_fmt', 'yuv420p',
                               '-movflags', '+faststart', str(args.output)], stdin=subprocess.PIPE)
    next_frame = 0.
    frame_count = 0
    def frame():
        nonlocal next_frame, frame_count
        if task.data.time + 1e-9 < next_frame:
            return
        rgb = renderer.render()[..., :3]
        video.stdin.write(rgb.tobytes())
        frame_count += 1
        next_frame += 1/30
    task.frame_hook = frame
    for action in actions:
        values = {k: v for k, v in action.items() if k not in ('time', 'command')}
        try:
            if action['command'] == 'move':
                task.move(**values)
            elif action['command'] in ('release', 'latch'):
                getattr(task, action['command'])(**values)
                task._record()
        except (ValueError, TypeError, KeyError):
            pass
    rgb = renderer.render()[..., :3]
    Image.fromarray(rgb).save(args.output.with_suffix('.png'))
    for _ in range(30):
        video.stdin.write(rgb.tobytes())
    video.stdin.close()
    if video.wait() != 0:
        raise RuntimeError('Video encoder failed')
    renderer.close()
    result = {'case': expected['case'], 'source_episode': expected['episode'],
              'recorded_success': expected['success'], 'replay_success': bool(task.success),
              'frames': frame_count, 'simulation_seconds': task.data.time,
              'kind': 'RTX rendering of an independent physics/action replay, plus 1 s final still'}
    args.output.with_suffix('.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
