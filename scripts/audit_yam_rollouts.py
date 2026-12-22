"""Report collateral tank tipping separately from the frozen task predicate.

This diagnostic does not change or retroactively relabel the evaluator's score.
Water is visual-only, so large tank tilt is evidence of an undesirable action,
not a fluid simulation measurement.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from robot_bench.dual_yam import DualYamTask


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    task = DualYamTask()
    q = int(task.model.joint('joint_water_tank').qposadr[0])
    rows = []
    for result in sorted(args.run.glob('*/result.json')):
        recorded = json.loads(result.read_text())
        trajectory = result.parent / 'trajectory.npz'
        if not trajectory.exists():
            continue
        poses = np.load(trajectory)['qpos'][:, q:q+7]
        quat = poses[:, 3:]
        tilt = np.rad2deg(np.arccos(np.clip(1 - 2*(quat[:, 1]**2 + quat[:, 2]**2), -1, 1)))
        rows.append({'episode': recorded['episode'], 'case': recorded['case'],
                     'evaluator_success': recorded['success'],
                     'max_tank_tilt_degrees': float(tilt.max()),
                     'final_tank_tilt_degrees': float(tilt[-1]),
                     'tank_tipped_over_20_degrees': bool(tilt.max() > 20)})
    report = {'purpose': 'Additional action-quality diagnostic; not the frozen primary success predicate',
              'sampling_hz': 20, 'tank_water_simulation': False, 'episodes': rows}
    (args.run / 'quality_audit.json').write_text(json.dumps(report, indent=2))
    print(json.dumps([r for r in rows if r['evaluator_success']], indent=2))


if __name__ == '__main__':
    main()
