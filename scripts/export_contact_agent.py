"""Publish an allowlisted new-agent bundle, excluding credentials/private events."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import shutil
import urllib.parse

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('agent-run','development','evaluation','final-run','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args()
    rows=json.loads((a.final_run/'final_results.json').read_text())
    if len(rows)!=10 or len({r['case'] for r in rows})!=10:raise ValueError('A complete ten-case final sweep is required')
    checked=json.loads((a.evaluation/'replay_verification.json').read_text())
    if not checked['source_unchanged'] or not checked['all_outcomes_match']:raise ValueError('Replay verification failed')
    if {r['episode'] for r in checked['episodes']}!={r['episode'] for r in rows}:raise ValueError('Verification does not cover exactly the final cases')
    development_hashes=json.loads((a.development/'source_hashes.json').read_text())
    hashes=json.loads((a.evaluation/'source_hashes.json').read_text())
    if development_hashes!=hashes:raise ValueError('Dynamics changed between development and final evaluation')
    if any(hashlib.sha256((ROOT/f).read_bytes()).hexdigest()!=h for f,h in hashes.items()):raise ValueError('Source hashes changed')
    frozen=json.loads((a.final_run/'frozen_policy.json').read_text())
    for f,h in frozen['files'].items():
        if hashlib.sha256((a.final_run/'solver'/f).read_bytes()).hexdigest()!=h:raise ValueError('Frozen policy changed')
    a.output.mkdir(parents=True,exist_ok=False)
    for name in ('source_hashes.json','replay_verification.json'):shutil.copy2(a.evaluation/name,a.output/name)
    for name in ('final_results.json','frozen_policy.json','complete.json','environment.json'):shutil.copy2(a.final_run/name,a.output/name)
    if (a.final_run/'infrastructure_incident.json').exists():
        shutil.copy2(a.final_run/'infrastructure_incident.json',a.output/'infrastructure_incident.json')
    shutil.copy2(a.development/'results.json',a.output/'development_results.json')
    shutil.copy2(a.agent_run/'isolation-verification.json',a.output/'isolation_verification.json')
    shutil.copy2(a.agent_run/'prompt.txt',a.output/'solver_prompt.txt')
    policy=a.output/'solver';policy.mkdir()
    for name in ('controller.py','yam_client.py','TASK.md'):shutil.copy2(a.final_run/'solver'/name,policy/name)
    if (a.agent_run/'solver/REPORT.md').exists():
        (policy/'REPORT.md').write_text((a.agent_run/'solver/REPORT.md').read_text().rstrip()+'\n')
    # Keep the public, observable development artifacts linked by that report.
    # These are simulator screenshots/results, not model-session event logs.
    for name in ('sweep.py','sweep.log'):
        if (a.agent_run/'solver'/name).exists():shutil.copy2(a.agent_run/'solver'/name,policy/name)
    trials=a.agent_run/'solver/trials'
    if trials.is_dir():
        (policy/'trials').mkdir()
        for file in sorted(trials.iterdir()):
            if file.is_file() and file.suffix in ('.png','.json'):shutil.copy2(file,policy/'trials'/file.name)
    for row in rows:
        name=f'{row["episode"]:03d}_{row["case"]}';dest=a.output/'episodes'/name;dest.mkdir(parents=True)
        for file in ('actions.json','trajectory.npz','result.json'):shutil.copy2(a.evaluation/name/file,dest/file)
    protocol=json.loads((a.agent_run/'protocol.json').read_text())
    ended=json.loads((a.agent_run/'exit.json').read_text())
    launched=json.loads((a.agent_run/'launch.json').read_text())
    thread=None;usage=None
    # Whitelist event metadata only. Never export reasoning, commands, tokens or
    # arbitrary payload strings from the private CLI event stream.
    for line in (a.agent_run/'events.private.jsonl').read_text().splitlines():
        try:event=json.loads(line)
        except ValueError:continue
        if event.get('type')=='thread.started':thread=event.get('thread_id')
        if event.get('type')=='turn.completed':usage={k:v for k,v in event.get('usage',{}).items() if isinstance(v,(int,float))}
    dev=json.loads((a.development/'results.json').read_text())
    metadata=protocol|{'agent_thread_id':thread,'end_utc':datetime.datetime.fromtimestamp(ended['end'],datetime.timezone.utc).isoformat(),
        'wall_seconds':ended['end']-launched['start'],'agent_returncode':ended['returncode'],
        'development_episodes':len(dev),'development_successful_episodes':sum(r['success'] for r in dev),
        'final_successes':sum(r['success'] for r in rows),'final_cases':len(rows),'usage':usage,
        'harness_sources':{f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in
          ('scripts/run_contact_agent.py','scripts/evaluate_contact_agent.py','robot_bench/contact_replay.py','scripts/replay_contact.py')}}
    if metadata['harness_sources']['scripts/run_contact_agent.py']!=protocol['launcher_sha256']:raise ValueError('Launcher changed after the run began')
    (a.output/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
    table=['| Case | Final result | Observable failure / completion |','|---|---|---|']
    for row in checked['episodes']:
        table.append(f'| {row["case"]} | {"PASS" if row["replay_success"] else "FAIL"} | {row["diagnosis"]["summary_cn"]} |')
    report=f'''# Contact v2: fresh coding-agent evaluation

**{metadata['final_successes']} / 10 final cases passed.** A new isolated Codex
session wrote this controller against contact-v2.0. This is separate from the
old-controller compatibility replay and from external-load mechanism probes.

The agent ran for {metadata['wall_seconds']/60:.1f} minutes and completed
{len(dev)} development episodes. The host froze the submitted controller and
ran exactly one fresh deterministic episode for each of the ten component cases.
A gateway disallowed extra resets; none were attempted. The host made no policy edits. All final motor
action logs were independently re-simulated; success, quality flags, final part
poses, full qpos, controls and equality activation agree within the recorded
tolerances. Development successes are not counted as final successes.

An earlier host launch selected the simulator virtualenv, which lacked SciPy.
All ten invocations exited at import with zero robot actions. That infrastructure
run is excluded; the corrected harness uses the submitted `python3` entry point
and checks its dependencies before testing. See [incident record](infrastructure_incident.json).
No solver code or physics was changed. Development episodes 15–16 overlapped
during exploration; all 51 records remain visible, but the final sweep is serial.

{chr(10).join(table)}

## Protocol and limits

- Physics: contact-v2.0, 1 ms integration, unchanged across development and final
  tests. Mechanism parameters remain uncalibrated assumptions.
- Observation: privileged poses, contacts, joints, sites, connection metrics,
  scratch-state IK and 720p Omniverse RTX images; not vision-only.
- Session: {metadata['cli_version']}; CLI default model, no explicit override.
  This does not establish a model-controlled comparison with the earlier run.
- Budget requested: approximately 20 minutes and at most 80 development resets.
  Per-episode simulated time limit: 180 seconds.
- Isolation: benchmark source, assets, repository history and previous trials
  hidden; host read-only; separate PID namespace; writable solver/runtime only.
  Network remains shared for Codex and the localhost evaluator, so this is not
  a claim of adversarial network or credential isolation.
- Focused tasks use declared prerequisite placement. One deterministic final
  trial per case is not a statistical success rate or a test of randomization.
- The `dropped_target` heuristic includes prolonged ungrasped/unmounted states,
  even if a partially inserted axle still exerts modelled reactions. The cap
  insertion flag alone is not evidence of free fall; that case also failed
  seating and stability. Lid insertion visibly dropped the lid onto the table.

Authoritative data: [final results](final_results.json), [independent replay](replay_verification.json),
[development results](development_results.json), [source hashes](source_hashes.json),
[run metadata](metadata.json), [frozen policy](frozen_policy.json).
The solver's report, if present, is an agent-authored account, not the scorer.
Private CLI events, authentication and connection files are excluded.

Videos: [new-agent gallery](https://zyc00.github.io/robot-vacuum-mujoco/docs/contact_v2/agent/).
Harness setup follows [official non-interactive Codex documentation](https://learn.chatgpt.com/docs/non-interactive-mode).

Replay from the repository root:

```bash
PYTHONPATH=. .venv/bin/python scripts/replay_contact.py {a.output.relative_to(ROOT) if a.output.is_absolute() else a.output}
```
'''
    (a.output/'README.md').write_text(report)
    protected=[]
    for connection in (a.agent_run/'solver/connection.json',a.final_run/'solver/connection.json',a.evaluation/'connection.json',a.development/'connection.json'):
        url=json.loads(connection.read_text())['url'];protected.append(url)
        protected.extend(part for part in urllib.parse.urlparse(url).path.split('/') if len(part)>=20)
    for file in a.output.rglob('*'):
        if file.is_file() and file.suffix in ('.md','.py','.json','.txt','.log'):
            content=file.read_text()
            if any(secret in content for secret in protected):raise ValueError(f'Private connection data detected in {file.name}; do not publish')
    bundle={str(f.relative_to(a.output)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(a.output.rglob('*')) if f.is_file()}
    (a.output/'bundle_hashes.json').write_text(json.dumps(bundle,indent=2)+'\n')
    print(json.dumps({'output':str(a.output),'final_cases':10,'successes':metadata['final_successes'],'files':len(bundle)}))


if __name__=='__main__':main()
