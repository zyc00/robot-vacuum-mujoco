"""Independently replay the evaluator's action log and verify its outcome."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from robot_bench.dual_yam import DualYamTask, ROOT


def replay(directory):
    expected = json.loads((directory / 'result.json').read_text())
    actions = json.loads((directory / 'actions.json').read_text())
    task = DualYamTask()
    task.reset_case(expected['case'])
    rejected = 0
    for action in actions:
        arguments = {k: v for k, v in action.items() if k not in ('time', 'command')}
        command = action['command']
        try:
            if command == 'move':
                task.move(**arguments)
            elif command in ('release', 'latch'):
                getattr(task, command)(**arguments)
                task._record()
            else:
                rejected += 1
        except (ValueError, TypeError, KeyError):
            rejected += 1
    actual = task.observation()
    errors = {name: float(np.max(np.abs(np.array(state['pose']) - task.pose(name))))
              for name, state in expected['final']['parts'].items()}
    return {'episode': expected['episode'], 'case': expected['case'],
            'recorded_success': expected['success'], 'replay_success': bool(task.success),
            'outcome_matches': expected['success'] == task.success,
            'max_part_pose_error': max(errors.values()), 'rejected_actions': rejected,
            'simulation_seconds': actual['time'], 'warnings': actual['warnings']}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run', type=Path)
    args = p.parse_args()
    hashes = json.loads((args.run / 'source_hashes.json').read_text())
    changed = [name for name, digest in hashes.items()
               if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest]
    results = [replay(path.parent) for path in sorted(args.run.glob('*/result.json'))]
    report = {'source_unchanged': not changed, 'changed_files': changed, 'episodes': results,
              'all_outcomes_match': all(r['outcome_matches'] and r['max_part_pose_error'] < 1e-6
                                        for r in results)}
    (args.run / 'replay_verification.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    if changed or not report['all_outcomes_match']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
