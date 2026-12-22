"""Fresh contact-v2 solver session with hidden benchmark/history and private logs.

The solver gets an API client and task specification, not the evaluator, assets,
old policies, or old results. Bubblewrap keeps host files read-only and creates
a separate PID namespace. Network remains shared for Codex and the local API.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import time
import uuid

ROOT=Path(__file__).resolve().parents[1]

PROMPT='''You are a fresh coding-agent session solving a dual-arm YAM maintenance
benchmark with contact-v2.0 physics. Read TASK.md, inspect the API, and write a
NEW Python controller. You have no previous controller or solution to reuse.
Use ONLY yam_client.Client for benchmark interaction. Learn and improve through
actual robot trials, observations, contacts and images. Do not import or locate
the evaluator, hidden repo, other agent sessions, credentials or old solutions;
do not contact other services or download policies. The host owns state/scoring.
Only move commands can physically act. There is NO release/latch action: press
buttons, overcome friction and align parts using gripper contacts. Never inject
forces, teleport, change physics/scoring, activate welds, or bypass the API.
Use both arms when useful. You may use privileged state and scratch-state IK.
Failures are valid results; report them accurately and investigate why.

Implement controller.py with CLI `python3 controller.py --case CASE_NAME` that
resets the requested case, attempts it, and calls finish even after a failed
attempt. Try all ten cases. Save rendered screenshots and write REPORT.md.
You have up to 80 development episodes and approximately 20 minutes. Use the
first ~15 minutes to develop and leave time to exercise every case. Do not ask
the user questions or wait for external input. The host will freeze your final
controller and run a separate ten-case evaluation; development successes do not
substitute for this final sweep. Do not include hidden reasoning in REPORT.md;
describe observable actions, evaluator results and concrete failure modes.
'''

TASK='''# Contact v2.0: fresh dual-YAM coding-agent trial

Write a new controller using `from yam_client import Client; c=Client()`.
The benchmark implementation, previous policies and evaluation logs are hidden.
Read-only Python with NumPy and SciPy: `PYTHON_PATH`.
Do not import benchmark modules. The task is state-assisted, not vision-only.

## API

- `c.call('info')`: ten cases, robot limits, geometry and mechanism parameters.
- `c.call('reset',case='roller_remove')`: start a scored, settled initial state.
- `c.call('observe')`: xyz+wxyz part poses, alignment, arm joints/TCP, sites,
  contacts, connection diagnostics, quality failures and success.
- `c.call('ik',arm='left',position=[x,y,z],quaternion=[w,x,y,z],seed=[six angles])`:
  optional orientation and seed; scratch-state calculation, no collision planner
  and no movement. TCP is grasp_site between finger pads. Check returned errors.
- `c.call('move',left=[six angles],right=[six angles],left_gripper=.035,
  right_gripper=.035,seconds=1.0)`: all arguments optional. Omitted arms hold
  targets. Targets interpolate at <=1.5 rad/s, seconds in [.02,6]. Gripper target
  is [-.005,.0475] metres, positive opens and -.005 squeezes. Load/contact can
  prevent actual joints from reaching commanded angles. Both arms can move in
  the same call. Physics advances during actions and pauses between calls.
- `c.render('view.png',view='overview')`: current RTX RGB; views
  overview/front/top/roller/tank. Inspect useful images with your image tool.
- `c.call('finish')`: save authoritative action log, trajectory and result on
  the host. Only the returned success flag is accepted as success evidence.

There is NO release/latch API in this version. No external force, free-body pose,
grasp weld, gravity or physics parameter setters are exposed. Calling unsupported
actions cannot release components. API failures are exceptions, not transitions.
Maximum episode length is 180 simulated seconds; up to 80 development resets.

## Cases and mechanics

Cases: roller, end_cap, scraper, water_tank_lid, water_tank; each has _remove and
_install. These are focused sub-tasks, not a full sequential disassembly. Cap and
scraper cases initialize the roller on the table. Lid cases initialize the tank
on the table. Installation starts with the target part loose. Initial setup is
not an agent accomplishment. Read the actual settled pose after every reset.

- Roller: a spring-return button must remain pressed while the near end clears
  the retaining hook (nominal 10 mm). The opposite drive socket then needs axial
  withdrawal. Releasing the button early lets the catch constrain it again.
- End cap: oppose a finite axial detent and sliding/bearing friction, normally
  by stabilizing the roller while pulling the cap along its axis. Side loads
  create bearing reactions and additional friction. Spin is allowed; no forced
  twisting sequence is required. Table friction alone may not hold the cap.
- Scraper: spring tab, retaining hook and two separated guides. Maintain release
  until clear, avoid cocking the long component, align both guides for insertion.
- Lid: bistable clasp, distributed catch reactions and finite seal resistance.
  Physically open the clasp, stabilize the tank and lift. Reseat and physically
  close the clasp for installation. Clasp motion is a real hinge coordinate.
- Tank: water adds 2 kg nominal mass and inertia. No mounting weld. Native walls,
  guide contacts and seating friction require secure grasp, clearance and
  alignment. Avoid tipping or dropping the load. Water slosh is not simulated.

All parts remain six-DoF bodies. Grasping relies on pad contacts and friction.
Parameters are hypotheses, not calibrated measurements of a real appliance.
Use `info` for exact nominal parameters and `observe.connections` for live state.

## Score and handling

Removal requires actual disengagement, whole-part clearance, z>.395 m, speed
<.08 m/s, stable grasp or support, and >=.12 s of prior grasp-contact evidence.
Cap tasks may use evidence of grasping the roller. Installation requires seating,
connection engagement, alignment, speed<.02 m/s, angular speed<.1 rad/s and
release of the gripper after insertion. Maintain the valid state for >=.5 s.
Drops, tank tilt>25 degrees on tank/lid cases, sustained penetration and
connection overload invalidate an episode. Success can be revoked if lost.
`move(seconds=1)` holds motor targets and lets the scene settle; it does not fix
loose parts in space. `finish` does not advance time or turn a failure into success.

Table z=.4 m. Arm bases x=+/-.305,y=-.38,z=.403, facing +Y. Home gripper TCP +Z
points horizontally +Y; a downward grasp needs a quaternion mapping TCP +Z to
world -Z. Read observations/sites to verify actual poses and contacts. Motors
use upstream gains/force limits and robot-link gravity compensation; payloads
are not gravity-compensated. Plan clearance before changing wrist orientation.

The final frozen controller will be run once per case on unchanged physics.
You may develop with retries, but do not report that as randomized generalization.
Save failed results as well as successes. Do not embed credentials in code/report.
'''


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--connection',type=Path,required=True)
    args=p.parse_args();run=args.run.resolve()
    solver=run/'solver';runtime=run/'runtime'
    solver.mkdir(parents=True,exist_ok=False);runtime.mkdir()
    codex_dir=Path(os.environ.get('CODEX_HOME',str(Path.home()/'.codex')))
    isolated_codex=runtime/'codex';isolated_codex.mkdir()
    (isolated_codex/'tmp').mkdir()
    (isolated_codex/'installation_id').write_text(str(uuid.uuid4()))
    (isolated_codex/'auth.json').touch(mode=0o600)
    shutil.copy(ROOT/'scripts/yam_client.py',solver/'yam_client.py')
    shutil.copy(args.connection,solver/'connection.json');(solver/'connection.json').chmod(0o600)
    (solver/'TASK.md').write_text(TASK.replace('PYTHON_PATH',str(ROOT/'.venv/bin/python')))
    (solver/'.gitignore').write_text('connection.json\n__pycache__/\n*.png\n')
    (run/'prompt.txt').write_text(PROMPT)
    subprocess.run(['git','init','-q',str(solver)],check=True)
    subprocess.run(['git','-C',str(solver),'add','TASK.md','yam_client.py','.gitignore'],check=True)
    subprocess.run(['git','-C',str(solver),'-c','user.name=Robot Benchmark','-c','user.email=benchmark@localhost',
                    'commit','-qm','Fresh contact-v2 solver scaffold'],check=True)
    env={k:v for k,v in os.environ.items() if k in ('HOME','PATH','LANG','LC_ALL','TZ','CODEX_HOME','SSL_CERT_FILE','SSL_CERT_DIR')}
    # The repository is replaced by an empty mount; expose only Python and this
    # run's writable solver/runtime. Preserve HOME/CODEX_HOME paths, not history.
    boundary=['bwrap','--ro-bind','/','/','--tmpfs',str(ROOT),
              '--ro-bind',str(ROOT/'.venv'),str(ROOT/'.venv'),
              '--bind',str(solver),str(solver),'--bind',str(runtime),str(runtime),
              '--remount-ro',str(ROOT),'--bind',str(isolated_codex),str(codex_dir),
              '--ro-bind',str(codex_dir/'auth.json'),str(codex_dir/'auth.json'),
              '--tmpfs','/tmp','--proc','/proc','--dev','/dev',
              '--unshare-pid','--die-with-parent','--chdir',str(solver)]
    if (Path.home()/'.ssh').is_dir():boundary+=['--tmpfs',str(Path.home()/'.ssh')]
    check=f'''import json, pathlib, numpy
r=pathlib.Path({str(ROOT)!r});result={{'evaluator_hidden':not (r/'robot_bench').exists(),'old_results_hidden':not (r/'experiments').exists(),'git_history_hidden':not (r/'.git').exists(),'numpy_available':True}}
try:(pathlib.Path.home()/'.robot_bench_write_probe').write_text('probe');result['host_write_blocked']=False
except OSError as e:result['host_write_blocked']=e.errno==30
result['visible_processes']=len([p for p in pathlib.Path('/proc').iterdir() if p.name.isdigit()])
assert all(result[k] for k in ('evaluator_hidden','old_results_hidden','git_history_hidden','host_write_blocked','numpy_available')),result
print(json.dumps(result))'''
    verified=subprocess.run(boundary+[str(ROOT/'.venv/bin/python'),'-c',check],env=env,capture_output=True,text=True,check=True)
    (run/'isolation-verification.json').write_text(verified.stdout)
    cmd=boundary+['/usr/bin/codex','exec','--ignore-user-config','--ignore-rules','--ephemeral',
        '--no-subagents','--sandbox','workspace-write','--json','--color','never',
        '-c','approval_policy="never"','-c','sandbox_workspace_write.network_access=true',
        '-c',f'log_dir="{runtime}/logs"','-c',f'sqlite_home="{runtime}"',
        '-C',str(solver),'-o',str(solver/'final.txt'),'-']
    version=subprocess.check_output(['/usr/bin/codex','--version'],text=True).strip()
    (run/'launch.json').write_text(json.dumps({'command':cmd,'start':time.time(),'cli_version':version,
        'model_selection':'CLI default; no explicit override','dynamics_version':'contact-v2.0',
        'isolation':'hidden benchmark/history; read-only host; writable solver/runtime; separate PID namespace; shared network',
        'development_episode_limit':80,'requested_development_minutes':20},indent=2))
    with (run/'events.private.jsonl').open('w') as out,(run/'stderr.private.log').open('w') as err:
        os.chmod(out.name,0o600);os.chmod(err.name,0o600)
        proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=out,stderr=err,env=env,text=True)
        (run/'pid').write_text(str(proc.pid))
        proc.communicate(PROMPT)
    (run/'exit.json').write_text(json.dumps({'returncode':proc.returncode,'end':time.time()}))
    print(json.dumps({'returncode':proc.returncode,'workspace':str(solver)}))


if __name__=='__main__':main()
