"""Verify new contact-v2 agent episodes against the frozen evaluator state."""
import argparse
import json
from pathlib import Path

from robot_bench.contact_replay import replay_episode,verify_sources
from robot_bench.dual_yam_contact import ContactDualYamTask


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path)
    args=p.parse_args();count=verify_sources(args.run)
    base=args.run/'episodes' if (args.run/'episodes').is_dir() else args.run
    paths=sorted(base.glob('*/result.json'))
    if not paths:p.error('No completed episodes')
    task=ContactDualYamTask();rows=[]
    for path in paths:
        row=replay_episode(path.parent,task);rows.append(row)
        print(json.dumps({'case':row['case'],'episode':row['episode'],'success':row['replay_success'],
                          'verified':row['verified'],'failure':row['diagnosis']['summary_cn']},ensure_ascii=False),flush=True)
    report={'dynamics_version':task.config['version'],'source_unchanged':True,'source_files':count,
            'all_outcomes_match':all(r['verified'] for r in rows),'episodes':rows}
    (args.run/'replay_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
