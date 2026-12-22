"""Render one or all recorded YAM episodes with independently replayed physics.

Per-task cameras stay fixed. Recorded controls, dynamics and timing are preserved.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw

from robot_bench.dual_yam import ROOT, DualYamTask
from robot_bench.rtx_renderer import RTXRenderer
from robot_bench.rtx_scene import camera_matrix


def render_episode(task, renderer, episode, output, cameras, args):
    expected = json.loads((episode / 'result.json').read_text())
    action_bytes = (episode / 'actions.json').read_bytes()
    actions = json.loads(action_bytes)
    output.parent.mkdir(parents=True, exist_ok=True)
    task.frame_hook = None
    task.reset_case(expected['case'])
    camera = cameras['cases'][expected['case']]
    if args.view:
        renderer.set_view(args.view)
        camera = {'legacy_view': args.view}
    else:
        renderer.camera = camera_matrix(camera['eye'], camera['target'])
    for _ in range(60):
        rgb = renderer.render()[..., :3]
    temporary = output.with_name(output.stem + '.partial.mp4')
    video = subprocess.Popen([
        'ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pixel_format', 'rgb24',
        '-video_size', f'{args.width}x{args.height}', '-framerate', str(args.fps),
        '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'fast', '-crf', '18',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(temporary),
    ], stdin=subprocess.PIPE)
    initial_frames, final_frames = round(.6 * args.fps), args.fps
    next_frame, frame_count, poster_saved = 0., 0, False
    review_times = [expected['simulation_seconds'] * f for f in (0., .25, .5, .75)]
    review_images = []

    def frame():
        nonlocal next_frame, frame_count, poster_saved
        if task.data.time + 1e-9 < next_frame:
            return
        pixels = renderer.render()[..., :3]
        video.stdin.write(pixels.tobytes())
        frame_count += 1
        next_frame += 1 / args.fps
        if not poster_saved and task.data.time >= .45 * expected['simulation_seconds']:
            Image.fromarray(pixels).save(output.with_suffix('.webp'), quality=92)
            poster_saved = True
        if review_times and task.data.time + 1e-9 >= review_times[0]:
            review_images.append((float(task.data.time), Image.fromarray(pixels)))
            review_times.pop(0)

    try:
        for _ in range(initial_frames):
            video.stdin.write(rgb.tobytes())
        task.frame_hook = frame
        for action in actions:
            values = {k: v for k, v in action.items() if k not in ('time', 'command')}
            try:
                if action['command'] == 'move':
                    task.move(**values)
                elif action['command'] in ('release', 'latch'):
                    getattr(task, action['command'])(**values)
                    task._record()
                else:
                    raise RuntimeError(f"Unknown recorded action: {action['command']}")
            except (ValueError, TypeError, KeyError):
                # The original log includes fixture requests rejected by guards.
                pass
        rgb = renderer.render()[..., :3]
        for _ in range(final_frames):
            video.stdin.write(rgb.tobytes())
    finally:
        task.frame_hook = None
        video.stdin.close()
        encoder_status = video.wait()
    if encoder_status:
        raise RuntimeError('Video encoder failed')
    errors = [float(np.max(np.abs(np.array(state['pose']) - task.pose(name))))
              for name, state in expected['final']['parts'].items()]
    if bool(task.success) != expected['success'] or max(errors) > 1e-6:
        raise RuntimeError('Replay diverged from recorded outcome or final poses')
    temporary.replace(output)
    if not poster_saved:
        Image.fromarray(rgb).save(output.with_suffix('.webp'), quality=92)
    if args.review_dir:
        review_images.append((float(task.data.time), Image.fromarray(rgb)))
        sheet = Image.new('RGB', (640 * 3, 392 * 2), '#151c1c')
        draw = ImageDraw.Draw(sheet)
        for index, (seconds, picture) in enumerate(review_images):
            x, y = (index % 3) * 640, (index // 3) * 392
            picture.thumbnail((640, 360))
            sheet.paste(picture, (x, y + 32))
            draw.text((x + 10, y + 8), f"{expected['case']} | {seconds:.2f}s", fill='white')
        args.review_dir.mkdir(parents=True, exist_ok=True)
        sheet.save(args.review_dir / (expected['case'] + '.jpg'), quality=92)
    result = {
        'case': expected['case'], 'source_episode': expected['episode'],
        'recorded_success': expected['success'], 'replay_success': bool(task.success),
        'max_final_part_pose_error': max(errors), 'frames': frame_count,
        'simulation_seconds': float(task.data.time), 'resolution': [args.width, args.height],
        'fps': args.fps, 'total_video_frames': initial_frames + frame_count + final_frames,
        'duration_seconds': (initial_frames + frame_count + final_frames) / args.fps,
        'initial_hold_seconds': initial_frames / args.fps, 'final_hold_seconds': 1.,
        'actions_sha256': hashlib.sha256(action_bytes).hexdigest(),
        'camera': camera, 'camera_motion': 'fixed', 'playback_speed': 1.,
        'video': output.name, 'poster': output.with_suffix('.webp').name,
        'kind': 'RTX rendering of an independent motor-action physics replay',
    }
    output.with_suffix('.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result), flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('episode', type=Path, nargs='?')
    p.add_argument('--run', type=Path, help='Published run with final_results.json and episodes/')
    p.add_argument('--output', type=Path, help='Single-episode MP4 output')
    p.add_argument('--output-dir', type=Path)
    p.add_argument('--camera-config', type=Path, default=ROOT / 'configs/yam_replay_cameras.json')
    p.add_argument('--view', choices=['overview', 'front', 'top', 'roller', 'tank'])
    p.add_argument('--width', type=int, default=1920)
    p.add_argument('--height', type=int, default=1080)
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--review-dir', type=Path)
    args = p.parse_args()
    if bool(args.episode) == bool(args.run):
        p.error('Specify either one episode or --run')
    if min(args.width, args.height, args.fps) <= 0 or args.width % 2 or args.height % 2:
        p.error('Positive FPS and positive even image dimensions are required')
    cameras = json.loads(args.camera_config.read_text())
    if args.run:
        if not args.output_dir:
            p.error('--run requires --output-dir')
        hashes = json.loads((args.run / 'source_hashes.json').read_text())
        changed = [name for name, digest in hashes.items()
                   if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest]
        if changed:
            p.error(f'Evaluated sources changed: {changed}')
        records = json.loads((args.run / 'final_results.json').read_text())
        jobs = [(args.run / 'episodes' / f"{r['episode']:03d}_{r['case']}",
                 args.output_dir / (r['case'] + '.mp4')) for r in records]
    else:
        if not args.output:
            p.error('Single episode requires --output')
        jobs = [(args.episode, args.output)]
    task = DualYamTask()
    renderer = RTXRenderer(task, ROOT / '.cache/yam-video-runtime', args.width, args.height)
    try:
        results = [render_episode(task, renderer, episode, output, cameras, args)
                   for episode, output in jobs]
    finally:
        renderer.close()
    if args.run:
        (args.output_dir / 'manifest.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
