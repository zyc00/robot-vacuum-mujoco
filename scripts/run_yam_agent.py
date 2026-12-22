"""Launch a fresh Codex session with a separate Git workspace and read-only host.

The evaluator runs in the parent namespace. Bubblewrap isolates the agent's
process namespace and makes the host read-only, except for its own workspace
and runtime directory. Network is shared for Codex and localhost evaluation.
"""
from pathlib import Path
import argparse
import json
import os
import shutil
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]

PROMPT = '''You are a new coding-agent session evaluating a dual-arm YAM robot in MuJoCo.
Build a Python controller using ONLY the supplied yam_client.Client JSON API.
Read TASK.md. Attempt all ten removal/insertion cases and improve your controller
using actual robot motion, contacts, observations and rendered images. Your
workspace is separate from the read-only benchmark. Do not modify or execute the
evaluator implementation, access credentials, inspect other agent sessions,
contact other services, or modify host files. The evaluator owns state and scoring.
Never teleport objects, inject forces, change physics/geometry/success criteria,
or claim a kinematic plan is a successful rollout. No sticky gripper/weld API exists.
Use privileged state and provided scratch-state IK as needed. Arms and fingers
move through motor controls and contact only. The release/latch API checks the
benchmark's mechanical/order/alignment conditions, and does not move parts.
Write controller.py and a concise REPORT.md with the evaluator's actual outcomes
and failure modes. Save useful screenshots. Reserve time to run every case once
with your final controller and finish each episode. You have up to 80 development
episodes and approximately 20 minutes. Prioritize one genuinely successful case
before generalizing; failures are valid evidence. Do not ask the user questions.
Run the tests yourself. A final controller must support:
  python3 controller.py --case CASE_NAME
which resets that case, attempts it and calls finish. See TASK.md for API details.
'''

TASK = '''# Dual YAM maintenance benchmark

Use `from yam_client import Client; c=Client()` in this directory. No packages
are required for the client. NumPy/SciPy are available through the benchmark's
read-only `.venv/bin/python` if system Python lacks them. Do not import benchmark
implementation modules; all live interaction goes through Client.

Calls:
* `c.call('info')`: case list, joint limits, part geometry and task relations.
* `c.call('reset', case='roller_remove')`: declared episode initialization.
* `c.call('observe')`: poses (xyz+wxyz), sites, robot joints/TCP, contacts, button,
  clasp, mounts, independent success flag. This is privileged state, not vision-only.
* `c.call('ik', arm='left', position=[x,y,z], quaternion=[w,x,y,z], seed=[six angles])`:
  optional orientation/seed; returns six joint targets and errors. Kinematics only,
  no collision planning. It never moves live state. TCP is grasp_site, between pads.
* `c.call('move', left=[six], right=[six], left_gripper=.035,
  right_gripper=.035, seconds=1.0)`: all arguments optional; omitted arms hold their
  previous target. Joint targets interpolate at <=1.5 rad/s; seconds in [.02,6].
  Gripper rail target in [-.005,.0475] m; positive opens, -.005 squeezes closed.
  Do not expect commanded and actual joint angles to match under load/contact.
* `c.call('release', name='PART')` and `c.call('latch', name='PART')`:
  guarded fixture events. Roller release needs the blue button physically pressed
  >=2 mm. Lid release needs the black clasp physically opened >=0.70 rad.
  Installation requires <3 mm and <6 degree error plus low speed, proper ordering,
  and no significant penetration. Closing the lid also requires clasp <=0.10 rad.
* `c.render('view.png', view='overview')`: saved image; views overview/front/top/roller/tank.
* `c.call('finish')`: saves authoritative trajectory/actions/result outside your
  workspace. The returned success field is the only accepted success claim.

Cases are roller/end_cap/scraper/water_tank/water_tank_lid, each with suffix
_remove or _install. These are focused component cases, not one end-to-end run.
Cap and scraper cases begin with roller extracted onto the table; lid cases begin
with the tank on the table. Installation starts with the target part on the table.
Reset settles gravity first; use returned poses/sites rather than assumed poses.
Removal needs whole-part clearance, z>.39 m, speed<.10 m/s for >=.5 simulated s.
Installation needs the guarded mount plus alignment maintained for >=.5 s.
Call `move(seconds=1)` to hold and let dynamics settle before finishing.
Do not use initial-case fixture setup as evidence of accomplishing prerequisites.

The table is at z=.4 m. Arm bases are x=+/-.305,y=-.38,z=.403; face +Y.
At home the gripper approach (local TCP +Z) is horizontal +Y. A downward grasp
needs a quaternion rotating TCP +Z to world -Z. Consult observations to verify.
Default motors keep upstream force limits/gains and arm-link gravity compensation.
Payloads are not gravity-compensated; expect compliance and tracking error.
There is no control over object qpos, free-body forces, gravity or grasp welds.
Maximum episode duration is 180 simulated seconds. Up to 80 development resets.
Save failed attempts honestly. The host will independently replay your action log.
'''


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', type=Path, required=True)
    p.add_argument('--connection', type=Path, required=True)
    args = p.parse_args()
    run = args.run.resolve()
    solver, runtime = run / 'solver', run / 'runtime'
    solver.mkdir(parents=True, exist_ok=False)
    runtime.mkdir()
    (runtime / 'codex-tmp').mkdir(mode=0o700)
    (runtime / 'installation_id').write_text(str(uuid.uuid4()))
    shutil.copy(ROOT / 'scripts/yam_client.py', solver / 'yam_client.py')
    shutil.copy(args.connection, solver / 'connection.json')
    (solver / '.gitignore').write_text('connection.json\n__pycache__/\n*.png\n')
    (solver / 'TASK.md').write_text(TASK + f'\nRead-only Python: `{ROOT}/.venv/bin/python`\n')
    (run / 'prompt.txt').write_text(PROMPT)
    subprocess.run(['git', 'init', '-q', str(solver)], check=True)
    subprocess.run(['git', '-C', str(solver), 'add', 'TASK.md', 'yam_client.py', '.gitignore'], check=True)
    subprocess.run(['git', '-C', str(solver), '-c', 'user.name=Robot Benchmark',
                    '-c', 'user.email=benchmark@localhost', 'commit', '-qm', 'Isolated solver API scaffold'], check=True)
    env = {k: v for k, v in os.environ.items() if k in
           ('HOME', 'PATH', 'LANG', 'LC_ALL', 'TZ', 'CODEX_HOME', 'SSL_CERT_FILE', 'SSL_CERT_DIR')}
    cmd = ['bwrap', '--ro-bind', '/', '/', '--bind', str(solver), str(solver),
           '--bind', str(runtime), str(runtime), '--tmpfs', '/tmp', '--proc', '/proc',
           '--dev', '/dev', '--unshare-pid', '--die-with-parent', '--chdir', str(solver)]
    codex_dir = Path(env.get('CODEX_HOME', str(Path.home() / '.codex')))
    # Keep HOME/CODEX_HOME unchanged. Redirect only per-run temporary state and
    # the installation marker through filesystem mounts; auth stays read-only.
    cmd += ['--bind', str(runtime / 'codex-tmp'), str(codex_dir / 'tmp'),
            '--bind', str(runtime / 'installation_id'), str(codex_dir / 'installation_id')]
    # Hide unrelated project credentials. Codex authentication itself remains
    # available to the CLI; this is a write/process boundary, not an untrusted-
    # code secrets vault or a network isolation claim.
    for hidden in (ROOT / '.cache/gh-config', Path.home() / '.ssh'):
        if hidden.is_dir():
            cmd += ['--tmpfs', str(hidden)]
    cmd += ['/usr/bin/codex', 'exec', '--ignore-user-config', '--ignore-rules',
            '--ephemeral', '--sandbox', 'workspace-write', '--json', '--color', 'never',
            '-c', 'approval_policy="never"', '-c', 'sandbox_workspace_write.network_access=true',
            '-c', f'log_dir="{runtime}/logs"', '-c', f'sqlite_home="{runtime}"',
            '-C', str(solver), '-o', str(solver / 'final.txt'), '-']
    (run / 'launch.json').write_text(json.dumps({'command': cmd, 'start': time.time(),
                                                'isolation': 'read-only host; separate PID namespace; shared network'}, indent=2))
    with (run / 'events.private.jsonl').open('w') as out, (run / 'stderr.private.log').open('w') as err:
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=out, stderr=err, env=env, text=True)
        (run / 'pid').write_text(str(proc.pid))
        proc.communicate(PROMPT)
    (run / 'exit.json').write_text(json.dumps({'returncode': proc.returncode, 'end': time.time()}))
    print(json.dumps({'returncode': proc.returncode, 'workspace': str(solver)}))


if __name__ == '__main__':
    main()
