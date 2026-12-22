"""One model session -> frozen submission -> single final trial per case."""
import asyncio
import fcntl
from importlib.metadata import version
import json
from pathlib import Path
import platform
import shutil
import subprocess
import time

from . import VERSION
from .config import ROOT, digest
from .codex import (boundary, command, event_metadata, executable, execute,
                    init_workspace, preflight, probe, provider_environment, routing_settings,
                    saved_auth_required, save, sha)
from .service import Service


def prompts(plan):
    # Historical launcher remains byte-for-byte unchanged for archived runs.
    from scripts.run_contact_agent import PROMPT, TASK
    seconds = plan['budgets']['development_seconds']
    episodes = plan['budgets']['development_episodes']
    prompt = PROMPT.replace('Try all ten cases.', 'Try these assigned cases: ' + ', '.join(plan['cases']) + '.')
    start = prompt.index('You have up to 80 development episodes')
    end = prompt.index('Do not ask', start)
    prompt = prompt[:start] + f'You have at most {episodes} development episodes and {seconds} wall-clock seconds, enforced by the host. Leave time to save controller.py. ' + prompt[end:]
    prompt = prompt.replace('ten-case evaluation', 'assigned-case evaluation')
    prompt = prompt.replace('Save rendered screenshots and write REPORT.md.',
                            'Save rendered screenshots and runtime outputs under scratch/, and write REPORT.md.')
    task = TASK.replace('PYTHON_PATH', executable(plan['solver_python'])).replace('up to 80 development resets', f'up to {episodes} development resets')
    task = task.replace('The final frozen controller will be run once per case', 'The final frozen controller will be run once per assigned case')
    task = task.replace("c.render('view.png'", "c.render('scratch/view.png'")
    task += '\nAssigned cases for this run: ' + ', '.join(plan['cases']) + '.\n'
    task += f'Host-enforced development wall time: {seconds} seconds. Final timeout: {plan["budgets"]["final_case_seconds"]} seconds per case.\n'
    task += 'Keep policy code, helpers and input data inside this workspace but outside scratch/. The final evaluator freezes all regular files except scratch/, .git, __pycache__ and connection.json. Symlinks are not accepted.\n'
    task += 'Use the existing scratch/ directory for screenshots, logs and other runtime outputs. It starts empty and writable in each final case; submitted files outside it are read-only.\n'
    if plan['renderer'] == 'egl':
        task = task.replace('RTX RGB', 'MuJoCo EGL RGB').replace('RTX', 'MuJoCo EGL')
    return prompt, task


def snapshot(workspace, destination):
    destination.mkdir(exist_ok=False)
    hashes = {}
    for file in sorted(workspace.rglob('*')):
        relative = file.relative_to(workspace)
        if relative.parts[0] == 'scratch' or any(p in ('.git', '__pycache__') for p in relative.parts) or str(relative) == 'connection.json':
            continue
        if file.is_symlink():
            raise ValueError('Submitted workspace contains a symlink')
        if not file.is_file():
            continue
        target = destination / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(file, target)
        hashes[str(relative)] = sha(target)
    if 'controller.py' not in hashes:
        raise FileNotFoundError('No controller.py submitted')
    save(destination.parent / 'frozen_policy.json', hashes)
    return hashes


def verify_hashes(base, hashes):
    if any(not (base / f).is_file() or sha(base / f) != h for f, h in hashes.items()):
        raise RuntimeError('Frozen source/submission hash changed')


def host_fingerprint(plan):
    from robot_bench.contact_server import ContactEvaluation
    import mujoco
    import numpy
    cli = subprocess.check_output([executable(plan['codex']), '--version'], text=True).strip()
    probe_env = subprocess.run([executable(plan['solver_python']), '-c',
                               'import json,sys,numpy,scipy; print(json.dumps(dict(python=sys.version,numpy=numpy.__version__,scipy=scipy.__version__)))'],
                              check=True, capture_output=True, text=True, timeout=20)
    prompt, task = prompts(plan)
    harness = {str(f.relative_to(ROOT)): sha(f) for f in sorted((ROOT / 'robot_bench/agent_harness').glob('*.py'))}
    for name in ('scripts/run_contact_agent.py', 'scripts/yam_client.py', 'robot_bench/contact_replay.py'):
        harness[name] = sha(ROOT / name)
    routing = routing_settings(plan)
    catalog = routing.get('model_catalog_json')
    packages = ['mujoco', 'numpy', 'scipy', 'aiohttp', 'Pillow']
    if plan['renderer'] == 'rtx':
        packages += ['ovrtx', 'ovstage', 'usd-core']
    gpu = None
    if shutil.which('nvidia-smi'):
        try:
            gpu = subprocess.check_output(['nvidia-smi', '--query-gpu=name,driver_version', '--format=csv,noheader'],
                                          text=True, stderr=subprocess.DEVNULL, timeout=10).strip().splitlines()
        except subprocess.SubprocessError:
            pass
    return {'harness_version': VERSION, 'cli_version': cli, 'mujoco': mujoco.__version__,
            'numpy': numpy.__version__, 'solver_environment': json.loads(probe_env.stdout),
            'host_packages': {name: version(name) for name in packages},
            'host_platform': platform.platform(), 'gpu_and_driver': gpu,
            'physics_sources': ContactEvaluation.hash_sources(), 'harness_sources': harness,
            'prompt_sha256': digest(prompt), 'task_sha256': digest(task),
            'cases': plan['cases'], 'budgets': plan['budgets'], 'renderer': plan['renderer'],
            'provider': plan['provider'],
            'model_routing_sha256': digest(routing),
            'model_catalog_sha256': sha(Path(catalog).expanduser()) if catalog else None,
            'initial_state': 'fixed deterministic case reset; repetitions are fresh coding sessions',
            'observation': 'privileged state + IK + RGB',
            'model_selection': 'explicit --model; no host fallback; backend identity not independently observable'}


async def final_sweep(plan, directory, policy, hashes):
    python = executable(plan['solver_python'])
    rows = []
    async with Service(directory / 'evaluation', plan, final=True) as server:
        for case in plan['cases']:
            server.assign(case)
            work = directory / 'workers' / case / 'solver'
            shutil.copytree(policy, work)
            (work / 'scratch').mkdir()
            save(work / 'connection.json', server.connection)
            runtime = work.parent / 'runtime'
            preflight(work, runtime, python)
            readonly = [work / f for f in hashes]
            args = boundary(work, runtime, readonly=readonly) + [python, 'controller.py', '--case', case]
            baseline, rejected = len(server.evaluation.results), len(server.rejections)
            status = await execute(args, work.parent, plan['budgets']['final_case_seconds'])
            # Disallow further agent calls before collecting/finalizing this case.
            server.case = None
            empty = not server.case_reset
            if empty:
                await server.host({'command': 'reset', 'case': case})
            closed = await server.host({'command': 'finish'})
            fresh = server.evaluation.results[baseline:]
            if len(fresh) != 1 or fresh[0]['case'] != case:
                raise RuntimeError('Expected exactly one final episode per case')
            verify_hashes(policy, hashes)
            verify_hashes(work, hashes)
            row = fresh[0] | status | {'host_initialized_empty_episode': empty,
                                     'host_closed_unfinished_episode': 'episode' in closed,
                                     'gateway_rejections': len(server.rejections) - rejected}
            row['accepted_success'] = bool(row['success'] and status['returncode'] == 0 and not status['timed_out'] and not row['gateway_rejections'])
            rows.append(row)
            save(directory / 'final_results.json', rows)
    from robot_bench.contact_replay import replay_episode, verify_sources
    from robot_bench.dual_yam_contact import ContactDualYamTask
    evaluation = directory / 'evaluation'
    verify_sources(evaluation)
    task = ContactDualYamTask()
    checked = [replay_episode(evaluation / f'{r["episode"]:03d}_{r["case"]}', task) for r in rows]
    save(directory / 'replay_verification.json', {'all_outcomes_match': all(r['verified'] for r in checked), 'episodes': checked})
    return rows


async def run_job(plan, model, directory, fingerprint):
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    base = {'requested_model': model['model'], 'reasoning_effort': model.get('reasoning_effort'),
            'resolved_backend_model': None, 'protocol_id': digest(fingerprint),
            'selected_cases': plan['cases'], 'score': None, 'status': 'starting'}
    save(directory / 'status.json', base)
    try:
        availability = await probe(model, plan, directory / 'probe')
        base['probe'] = availability
        if availability['availability'] != 'accepted':
            base['status'] = availability['availability']
            return base
        workspace, runtime = directory / 'development/solver', directory / 'development/runtime'
        init_workspace(workspace)
        (workspace / 'scratch').mkdir()
        prompt, task = prompts(plan)
        (workspace / 'TASK.md').write_text(task)
        shutil.copy2(ROOT / 'scripts/yam_client.py', workspace / 'yam_client.py')
        (directory / 'prompt.txt').write_text(prompt)
        auth = saved_auth_required(plan)
        isolation = preflight(workspace, runtime, executable(plan['solver_python']), auth=auth)
        save(directory / 'isolation.json', isolation)
        async with Service(directory / 'development/evaluation', plan) as server:
            save(workspace / 'connection.json', server.connection)
            readonly = [workspace / 'TASK.md', workspace / 'yam_client.py']
            args = boundary(workspace, runtime, auth=auth, session=True, readonly=readonly) + command(executable(plan['codex']), model, workspace, runtime, plan)
            base['status'] = 'developing'
            save(directory / 'status.json', base)
            server.deadline = time.monotonic() + plan['budgets']['development_seconds']
            status = await execute(args, directory / 'development', plan['budgets']['development_seconds'], prompt, provider_environment(plan))
            # Finish the last actual attempt without fabricating any development resets.
            await server.host({'command': 'finish'})
            base['development_episodes'] = len(server.evaluation.results)
            base['development'] = status | event_metadata(directory / 'development')
        if not status['timed_out'] and (status['returncode'] != 0 or not base['development']['turn_completed']):
            base['status'] = base['development']['error_category'] or 'development_error'
            return base
        if not (workspace / 'controller.py').is_file():
            base['status'] = 'no_submission'
            return base
        policy = directory / 'policy'
        hashes = snapshot(workspace, policy)
        verify_hashes(ROOT, fingerprint['physics_sources'])
        base['status'] = 'evaluating'
        save(directory / 'status.json', base)
        rows = await final_sweep(plan, directory / 'final', policy, hashes)
        verify_hashes(ROOT, fingerprint['physics_sources'])
        dev_hashes = json.loads((directory / 'development/evaluation/source_hashes.json').read_text())
        final_hashes = json.loads((directory / 'final/evaluation/source_hashes.json').read_text())
        if dev_hashes != final_hashes:
            raise RuntimeError('Development/final physics differ')
        base.update(status='complete', score=sum(r['accepted_success'] for r in rows), total=len(rows),
                    results=rows, replay_verified=True, policy_unchanged=True,
                    development_budget_expired=status['timed_out'])
        return base
    except asyncio.CancelledError:
        base['status'] = 'interrupted'
        raise
    except Exception as error:
        # Keep traceback private; summaries carry categories, not model/tool text.
        import traceback
        log = directory / 'infrastructure.private.log'
        log.write_text(traceback.format_exc())
        log.chmod(0o600)
        base.update(status='infrastructure_error', error_type=type(error).__name__)
        return base
    finally:
        save(directory / 'status.json', base)
        save(directory / 'result.json', base)


def comparison(results):
    groups = {}
    for row in results:
        key = (row['protocol_id'], row['requested_model'], row.get('reasoning_effort'))
        group = groups.setdefault(key, {'protocol_id': key[0], 'model': key[1], 'reasoning_effort': key[2],
                                        'runs': 0, 'completed': 0, 'statuses': {}, 'scores': [], 'case_passes': {}})
        group['runs'] += 1
        group['statuses'][row['status']] = group['statuses'].get(row['status'], 0) + 1
        if row['status'] == 'complete':
            group['completed'] += 1
            group['scores'].append(row['score'])
            group['total_cases'] = row['total']
            for case in row['results']:
                group['case_passes'][case['case']] = group['case_passes'].get(case['case'], 0) + int(case['accepted_success'])
    return list(groups.values())


def write_report(output, results):
    groups = comparison(results)
    save(output / 'comparison.json', groups)
    lines = ['# Codex harness model comparison', '',
             'Compare only rows with the same protocol ID. Scores are fixed-reset task counts, not randomized robot success rates.', '',
             '| Requested model | Effort | Complete / runs | Scores | Statuses | Protocol |',
             '|---|---|---:|---|---|---|']
    for row in groups:
        scores = ', '.join(f'{n}/{row["total_cases"]}' for n in row['scores']) or '—'
        lines.append(f'| {row["model"]} | {row["reasoning_effort"] or "model default"} | {row["completed"]}/{row["runs"]} | {scores} | {json.dumps(row["statuses"])} | {row["protocol_id"][:12]} |')
    lines += ['', 'Model/auth/runtime errors and missing submissions have no task score. Development timeouts are recorded; a saved submission still receives the fixed final sweep.',
              '', 'Raw Codex events, reasoning, stderr and connection/auth data remain private. Explicit model selection is recorded; backend model identity is not independently observable.', '']
    (output / 'comparison.md').write_text('\n'.join(lines))


async def run_matrix(plan, output, resume=False):
    output.parent.mkdir(parents=True, exist_ok=True)
    lock_path = output.with_name(output.name + '.lock')
    with lock_path.open('a') as lock:
        lock_path.chmod(0o600)
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('Another harness process is already using this output directory') from None
        return await _run_matrix(plan, output, resume)


async def _run_matrix(plan, output, resume):
    fingerprint = host_fingerprint(plan)
    if output.exists():
        if not resume:
            raise ValueError('Output exists; choose a new directory or use --resume')
        previous = json.loads((output / 'manifest.json').read_text())
        if previous['plan'] != plan or previous['fingerprint'] != fingerprint:
            raise ValueError('Cannot resume with changed plan, environment, harness or physics')
    else:
        output.mkdir(mode=0o700, parents=True)
        save(output / 'manifest.json', {'plan': plan, 'fingerprint': fingerprint,
                                      'protocol_id': digest(fingerprint), 'created_at': time.time()})
    results = []
    for number, model in enumerate(plan['models'], 1):
        for repetition in range(1, plan['repetitions'] + 1):
            job = output / f'model_{number:02d}_repeat_{repetition:02d}'
            result_path = job / 'result.json'
            if result_path.exists():
                result = json.loads(result_path.read_text())
            elif job.exists():
                # Preserve interrupted files. A fresh directory is required to retry.
                result = {'requested_model': model['model'], 'reasoning_effort': model.get('reasoning_effort'),
                          'protocol_id': digest(fingerprint), 'status': 'interrupted', 'score': None}
                save(result_path, result)
            else:
                print(json.dumps({'job': job.name, 'model': model['model'], 'state': 'starting'}), flush=True)
                result = await run_job(plan, model, job, fingerprint)
            results.append(result)
            save(output / 'results.json', results)
            write_report(output, results)
            print(json.dumps({'job': job.name, 'model': model['model'], 'state': result['status'], 'score': result.get('score')}), flush=True)
    return results
