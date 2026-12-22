"""Replay old motor commands against the new mechanics; not a new agent trial."""
import argparse
import hashlib
import json
from pathlib import Path
import time

from robot_bench.contact_dynamics import CONFIG
from robot_bench.dual_yam import ROOT
from robot_bench.dual_yam_contact import ContactDualYamTask


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,default=ROOT/'experiments/dual_yam_20261222')
    parser.add_argument('--output',type=Path,default=ROOT/'docs/contact_v2/legacy_action_audit.json')
    args=parser.parse_args()
    rows=json.loads((args.run/'final_results.json').read_text())
    task=ContactDualYamTask();results=[]
    for row in rows:
        task.reset_case(row['case']);rejected=[];start=time.perf_counter()
        episode=args.run/'episodes'/f"{row['episode']:03d}_{row['case']}"
        actions=json.loads((episode/'actions.json').read_text())
        for i,action in enumerate(actions):
            values={k:v for k,v in action.items() if k not in ('time','command')}
            try:
                getattr(task,action['command'])(**values)
            except (ValueError,TypeError,KeyError) as exc:
                rejected.append({'index':i,'command':action['command'],'error':str(exc)})
        task._record()
        result={'case':row['case'],'source_episode':row['episode'],'v1_success':row['success'],
                'v2_success':bool(task.success),'simulation_seconds':float(task.data.time),
                'wall_seconds':time.perf_counter()-start,'warnings':int(task.data.warning.number.sum()),
                'quality_failures':sorted(task.quality_failures),'rejected_actions':rejected,
                'final_connections':task.connections.metrics,'peak_coupling_force_n':task.connections.peak_force,
                'max_tank_tilt_deg':task.maximum_tank_tilt,'max_grasp_duration_s':task.max_grasp_duration}
        results.append(result)
        print(json.dumps({k:result[k] for k in ('case','v1_success','v2_success','warnings','quality_failures')}),flush=True)
    sources=[CONFIG,ROOT/'robot_bench/contact_dynamics.py',ROOT/'robot_bench/dual_yam_contact.py']
    report={'purpose':'Same archived motor commands under contact-v2; not a newly adapted agent, and not physical calibration',
            'version':task.config['version'],'config_sha256':hashlib.sha256(CONFIG.read_bytes()).hexdigest(),
            'new_sources':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
            'v1_successes':sum(r['v1_success'] for r in results),'v2_successes':sum(r['v2_success'] for r in results),
            'episodes':results}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
