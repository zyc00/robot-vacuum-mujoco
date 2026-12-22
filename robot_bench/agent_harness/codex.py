"""Fresh Codex CLI sessions and an externally enforced filesystem boundary."""
import asyncio
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid

from .config import ROOT


def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    temporary.chmod(0o600)
    temporary.replace(path)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def executable(value):
    if value == 'current':
        return sys.executable
    found = shutil.which(value)
    if not found:
        raise ValueError(f'Executable unavailable: {value}')
    # Preserve virtualenv symlink paths: resolving them changes site-packages.
    return os.path.abspath(found)


def environment(extra=None):
    result = {k: v for k, v in os.environ.items()
            if k in ('HOME', 'PATH', 'LANG', 'LC_ALL', 'TZ', 'CODEX_HOME', 'SSL_CERT_FILE', 'SSL_CERT_DIR')}
    result.update(extra or {})
    return result


def boundary(workspace, runtime, *, auth=False, session=False, readonly=()):
    workspace, runtime = Path(workspace).resolve(), Path(runtime).resolve()
    runtime.mkdir(parents=True, exist_ok=True)
    home = Path(os.environ.get('CODEX_HOME', str(Path.home() / '.codex'))).absolute()
    cmd = ['bwrap', '--ro-bind', '/', '/', '--tmpfs', str(ROOT)]
    for path in sorted(ROOT.glob('.venv*')):
        if path.is_dir() and (path / 'pyvenv.cfg').is_file():
            cmd += ['--ro-bind', str(path), str(path)]
    cmd += ['--bind', str(workspace), str(workspace), '--bind', str(runtime), str(runtime),
            '--remount-ro', str(ROOT), '--tmpfs', '/tmp', '--proc', '/proc', '--dev', '/dev',
            '--unshare-pid', '--die-with-parent', '--chdir', str(workspace)]
    for path in readonly:
        cmd += ['--ro-bind', str(path), str(path)]
    if auth or session:
        if auth and not (home / 'auth.json').is_file():
            raise ValueError('Codex saved login is missing; run codex login on this host')
        isolated = runtime / 'codex'
        isolated.mkdir(exist_ok=True)
        (isolated / 'tmp').mkdir(exist_ok=True)
        (isolated / 'installation_id').write_text(str(uuid.uuid4()))
        cmd += ['--bind', str(isolated), str(home)]
        if auth:
            (isolated / 'auth.json').touch(mode=0o600)
            cmd += ['--ro-bind', str(home / 'auth.json'), str(home / 'auth.json')]
    elif home.exists():
        cmd += ['--tmpfs', str(home)]
    if (Path.home() / '.ssh').exists():
        cmd += ['--tmpfs', str(Path.home() / '.ssh')]
    return cmd


def preflight(workspace, runtime, python, *, auth=False):
    code = f'''import json, pathlib, sys, numpy, scipy
r=pathlib.Path({str(ROOT)!r})
checks={{'benchmark_hidden':not (r/'robot_bench').exists(),'history_hidden':not (r/'experiments').exists(),'git_hidden':not (r/'.git').exists()}}
try:(pathlib.Path.home()/'.robot_bench_write_probe').write_text('probe');checks['host_readonly']=False
except OSError as e:checks['host_readonly']=e.errno==30
assert all(checks.values()),checks
checks.update(python=sys.executable,numpy=numpy.__version__,scipy=scipy.__version__,visible_processes=len([p for p in pathlib.Path('/proc').iterdir() if p.name.isdigit()]))
print(json.dumps(checks))'''
    result = subprocess.run(boundary(workspace, runtime, auth=auth) + [python, '-c', code],
                            env=environment(), capture_output=True, text=True, timeout=30)
    if result.returncode:
        (runtime / 'preflight.private.log').write_text(result.stderr)
        (runtime / 'preflight.private.log').chmod(0o600)
        raise RuntimeError('Isolation/dependency preflight failed; inspect runtime/preflight.private.log locally')
    return json.loads(result.stdout)


def command(binary, model, workspace, runtime, plan=None):
    # The mounted Codex home is fresh. Copy only model routing, never user
    # instructions, plugins, hooks, skills, project trust, history or sessions.
    settings = routing_settings(plan or {})
    catalog = settings.get('model_catalog_json')
    if catalog:
        destination = runtime / 'model_catalog.json'
        shutil.copyfile(Path(catalog).expanduser(), destination)
        settings['model_catalog_json'] = str(destination)
    target = runtime / 'codex/config.toml'
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text('\n'.join(f'{key} = {toml_value(value)}' for key, value in settings.items()) + '\n')
    target.chmod(0o600)
    args = [binary, 'exec', '--model', model['model'], '--ignore-rules',
            '--ephemeral', '--no-subagents', '--sandbox', 'workspace-write', '--json', '--color', 'never',
            '-c', 'approval_policy="never"', '-c', 'sandbox_workspace_write.network_access=true',
            '-c', 'web_search="disabled"',
            '-c', f'log_dir={json.dumps(str(runtime / "logs"))}',
            '-c', f'sqlite_home={json.dumps(str(runtime))}', '-C', str(workspace)]
    if model.get('reasoning_effort') is not None:
        args += ['-c', 'model_reasoning_effort=' + json.dumps(model['reasoning_effort'])]
    return args + ['-']


async def execute(args, directory, timeout, prompt=None, extra_env=None):
    directory.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    with (directory / 'events.private.jsonl').open('wb') as out, (directory / 'stderr.private.log').open('wb') as err:
        os.chmod(out.name, 0o600)
        os.chmod(err.name, 0o600)
        proc = await asyncio.create_subprocess_exec(*args, stdin=asyncio.subprocess.PIPE if prompt else asyncio.subprocess.DEVNULL,
                                                   stdout=out, stderr=err, env=environment(extra_env), start_new_session=True)
        timed_out = False
        try:
            await asyncio.wait_for(proc.communicate(prompt.encode() if prompt else None), timeout)
        except asyncio.TimeoutError:
            timed_out = True
        finally:
            # Also terminate background children after a nominally completed CLI.
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                await asyncio.wait_for(proc.wait(), 3)
            except asyncio.TimeoutError:
                os.killpg(proc.pid, signal.SIGKILL)
                await proc.wait()
        result = {'returncode': proc.returncode, 'timed_out': timed_out,
                  'wall_seconds': time.monotonic() - start}
    save(directory / 'exit.json', result)
    return result


def event_metadata(directory):
    """Only export typed identifiers, counts and error categories; never content."""
    result = {'thread_id': None, 'turn_completed': False, 'usage': {}, 'error_category': None}
    errors = []
    path = directory / 'events.private.jsonl'
    for line in path.read_text(errors='replace').splitlines() if path.exists() else []:
        try:
            event = json.loads(line)
        except (ValueError, TypeError):
            continue
        if not isinstance(event, dict):
            continue
        kind = event.get('type')
        if kind == 'thread.started':
            try:
                result['thread_id'] = str(uuid.UUID(event.get('thread_id', '')))
            except (ValueError, TypeError, AttributeError):
                pass
        elif kind == 'turn.completed':
            result['turn_completed'] = True
            usage = event.get('usage')
            result['usage'] = {k: v for k, v in (usage.items() if isinstance(usage, dict) else [])
                               if k in ('input_tokens', 'cached_input_tokens', 'output_tokens', 'reasoning_output_tokens')
                               and type(v) is int and v >= 0}
        elif kind in ('error', 'turn.failed'):
            errors.append(json.dumps(event).lower())
    stderr = directory / 'stderr.private.log'
    errors.append(stderr.read_text(errors='replace').lower() if stderr.exists() else '')
    joined = '\n'.join(errors)
    categories = [('model_unavailable', ('model_not_found', 'model is not supported', 'model does not exist', 'unsupported model', 'not supported when using codex', 'do not have access to')),
                  ('authentication_error', ('unauthorized', 'authentication', '401')),
                  ('rate_limited', ('rate limit', 'rate_limit', '429')),
                  ('configuration_error', ('invalid value', 'unknown variant', 'unsupported reasoning', 'invalid reasoning')),
                  ('network_error', ('connection refused', 'connection reset', 'failed to connect'))]
    if not result['turn_completed']:
        result['error_category'] = next((name for name, words in categories if any(w in joined for w in words)), 'codex_error')
    return result


def init_workspace(path):
    path.mkdir(parents=True, exist_ok=False)
    subprocess.run(['git', 'init', '-q', str(path)], check=True)


async def probe(model, plan, directory):
    workspace, runtime = directory / 'solver', directory / 'runtime'
    init_workspace(workspace)
    auth = saved_auth_required(plan)
    checks = preflight(workspace, runtime, executable(plan['solver_python']), auth=auth)
    save(directory / 'isolation.json', checks)
    args = boundary(workspace, runtime, auth=auth, session=True) + command(executable(plan['codex']), model, workspace, runtime, plan)
    status = await execute(args, directory, plan['budgets']['probe_seconds'],
                           'Return exactly READY. Do not use tools, inspect files, or modify anything.', provider_environment(plan))
    meta = event_metadata(directory)
    result = {'requested_model': model['model'], 'reasoning_effort': model.get('reasoning_effort'),
              'resolved_backend_model': None, 'availability': 'accepted' if status['returncode'] == 0 and meta['turn_completed'] else
              ('probe_timeout' if status['timed_out'] else meta['error_category']), **status, **meta}
    save(directory / 'result.json', result)
    return result


def provider_environment(plan):
    settings = routing_settings(plan)
    selected = settings.get('model_provider', 'openai')
    provider = settings.get('model_providers', {}).get(selected, {})
    keys = [provider['env_key']] if provider.get('env_key') else []
    keys += list(provider.get('env_http_headers', {}).values())
    for key in keys:
        if not os.environ.get(key):
            raise ValueError(f'Provider environment variable is missing: {key}')
    if (selected == 'openai' or provider.get('requires_openai_auth')) and os.environ.get('CODEX_API_KEY'):
        keys.append('CODEX_API_KEY')
    return {key: os.environ[key] for key in keys}


def saved_auth_required(plan):
    settings = routing_settings(plan)
    selected = settings.get('model_provider', 'openai')
    provider = settings.get('model_providers', {}).get(selected, {})
    return (selected == 'openai' or provider.get('requires_openai_auth', False)) and not os.environ.get('CODEX_API_KEY')


def routing_settings(plan):
    settings = {}
    if plan.get('inherit_codex_model_config', True) and plan.get('provider') is None:
        path = Path(os.environ.get('CODEX_HOME', str(Path.home() / '.codex'))) / 'config.toml'
        if path.exists():
            try:
                import tomllib
            except ImportError:
                import tomli as tomllib
            data = tomllib.loads(path.read_text())
            for key in ('model_provider', 'openai_base_url', 'chatgpt_base_url', 'model_catalog_json'):
                if key in data:
                    settings[key] = data[key]
            selected = settings.get('model_provider', 'openai')
            if selected in data.get('model_providers', {}):
                settings['model_providers'] = {selected: data['model_providers'][selected]}
    provider = plan.get('provider')
    if provider:
        settings = {'model_provider': 'benchmark_local',
                    'model_providers': {'benchmark_local': {'name': 'Benchmark local endpoint',
                                                          'requires_openai_auth': False, **provider}}}
    if plan.get('model_catalog_json'):
        settings['model_catalog_json'] = plan['model_catalog_json']
    return settings


def toml_value(value):
    if isinstance(value, str):
        return json.dumps(value, ensure_ascii=False)
    if type(value) is bool:
        return str(value).lower()
    if type(value) in (int, float):
        return str(value)
    if isinstance(value, list):
        return '[' + ', '.join(toml_value(v) for v in value) + ']'
    if isinstance(value, dict):
        return '{' + ', '.join(json.dumps(k) + ' = ' + toml_value(v) for k, v in value.items()) + '}'
    raise ValueError('Unsupported model routing configuration value')
