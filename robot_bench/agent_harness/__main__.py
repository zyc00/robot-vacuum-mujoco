"""Run isolated Codex model comparisons against frozen contact-v2 physics."""
import argparse
import asyncio
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

from .config import ROOT, load_plan, private_output
from .codex import (boundary, executable, init_workspace, preflight, probe,
                    provider_environment, routing_settings, saved_auth_required, save)


def doctor(plan):
    """Offline checks only: never starts a model request."""
    if not sys.platform.startswith('linux'):
        raise ValueError('This isolation backend requires Linux (including WSL2) and bubblewrap')
    for name in ('bwrap', 'git'):
        if not shutil.which(name):
            raise ValueError(f'Missing executable: {name}')
    binary = executable(plan['codex'])
    help_text = subprocess.check_output([binary, 'exec', '--help'], text=True, timeout=20)
    required = ('--model', '--ignore-rules', '--ephemeral', '--no-subagents', '--sandbox', '--json')
    missing = [flag for flag in required if flag not in help_text]
    if missing:
        raise ValueError('Installed Codex CLI lacks required flags: ' + ', '.join(missing))
    for package in ('mujoco', 'numpy', 'scipy', 'aiohttp', 'PIL', *(['ovrtx', 'pxr'] if plan['renderer'] == 'rtx' else [])):
        if importlib.util.find_spec(package) is None:
            raise ValueError(f'Missing Python package: {package}; see docs/codex_model_harness.md')
    provider_environment(plan)
    routing = routing_settings(plan)
    if routing.get('model_catalog_json') and not Path(routing['model_catalog_json']).expanduser().is_file():
        raise ValueError('Configured model_catalog_json file does not exist')
    auth = saved_auth_required(plan)
    (ROOT / '.cache').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='harness-doctor-', dir=ROOT / '.cache') as temporary:
        directory = Path(temporary)
        workspace, runtime = directory / 'solver', directory / 'runtime'
        init_workspace(workspace)
        checks = preflight(workspace, runtime, executable(plan['solver_python']), auth=auth)
        # Check that the CLI executable itself is visible inside the boundary.
        subprocess.run(boundary(workspace, runtime, auth=auth, session=True) + [binary, '--version'],
                       check=True, capture_output=True, timeout=20)
    from .runner import host_fingerprint
    fingerprint = host_fingerprint(plan)
    return {'ok': True, 'model_requests': 0, 'cli_version': fingerprint['cli_version'],
            'renderer': plan['renderer'], 'render_device_tested': False,
            'physics_files': len(fingerprint['physics_sources']), 'isolation': checks,
            'model_config': 'inherited model routing only' if plan['inherit_codex_model_config'] and not plan['provider'] else 'explicit',
            'next_step': 'run --smoke tests rendering and the selected model; doctor does not establish model availability'}


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    subs = result.add_subparsers(dest='action', required=True)
    for action in ('doctor', 'probe', 'run'):
        p = subs.add_parser(action, help={'doctor': 'Offline dependency and isolation checks (no model request)',
                                        'probe': 'Make a small availability request to each selected model',
                                        'run': 'Develop, freeze, evaluate and independently replay'}[action])
        p.add_argument('--config', type=Path)
        p.add_argument('--model', action='append', help='Exact Codex model; repeat for a comparison')
        p.add_argument('--renderer', choices=('rtx', 'egl'))
        p.add_argument('--smoke', action='store_true', help='One case, 120 development seconds, three resets')
        if action != 'doctor':
            p.add_argument('--output', type=Path, help='New directory inside repository .cache/')
            p.add_argument('--dry-run', action='store_true', help='Print resolved plan without checking or invoking a model')
        if action == 'run':
            p.add_argument('--resume', action='store_true', help='Continue unstarted jobs only; require identical configuration and sources')
    p = subs.add_parser('report', help='Rebuild aggregate reports from saved typed results; no model calls')
    p.add_argument('runs', type=Path, nargs='+', help='Run directories containing results.json')
    p.add_argument('--output', type=Path, required=True, help='Report directory under .cache/')
    return result


async def main_async(args):
    from .runner import run_matrix, write_report
    if args.action == 'report':
        rows = []
        for path in args.runs:
            rows.extend(json.loads((private_output(path) / 'results.json').read_text()))
        output = private_output(args.output)
        output.mkdir(mode=0o700, parents=True, exist_ok=True)
        write_report(output, rows)
        print(f'Report: {output / "comparison.md"}')
        return 0
    plan = load_plan(args.config, args.model, args.smoke)
    if args.renderer:
        plan['renderer'] = args.renderer
    if getattr(args, 'dry_run', False):
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    checks = doctor(plan)
    print(json.dumps(checks, ensure_ascii=False), flush=True)
    if args.action == 'doctor':
        return 0
    output = private_output(args.output or ROOT / '.cache' / f'harness-{time.strftime("%Y%m%d-%H%M%S")}-{os.getpid()}')
    if args.action == 'probe':
        output.mkdir(mode=0o700, parents=True, exist_ok=False)
        rows = []
        for index, model in enumerate(plan['models'], 1):
            row = await probe(model, plan, output / f'model_{index:02d}')
            rows.append(row)
            print(json.dumps(row), flush=True)
        save(output / 'probes.json', rows)
        return 0 if all(row['availability'] == 'accepted' for row in rows) else 1
    rows = await run_matrix(plan, output, resume=args.resume)
    print(f'Report: {output / "comparison.md"}', flush=True)
    # A completed 0/10 is a valid experiment. Infrastructure/model failures are not.
    return 0 if all(row['status'] == 'complete' for row in rows) else 1


def main():
    os.environ.setdefault('MUJOCO_GL', 'egl')
    args = parser().parse_args()
    try:
        return asyncio.run(main_async(args))
    except KeyboardInterrupt:
        print('Interrupted; existing artifacts are preserved. Use --resume to continue unstarted jobs.', file=sys.stderr)
        return 130
    except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(f'Harness error ({type(error).__name__}): {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
