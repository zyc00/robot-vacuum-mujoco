"""Export an allowlisted evaluation bundle without credentials or CLI event logs."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evaluation', type=Path, required=True)
    parser.add_argument('--solver', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--final-episodes', type=int, nargs=10, required=True)
    args = parser.parse_args()
    records = json.loads((args.evaluation / 'results.json').read_text())
    selected = [r for r in records if r['episode'] in args.final_episodes]
    if len(selected) != 10 or len({r['case'] for r in selected}) != 10:
        parser.error('Select exactly one completed episode for each of the ten cases')
    verification = json.loads((args.evaluation / 'replay_verification.json').read_text())
    if not verification['source_unchanged'] or not verification['all_outcomes_match']:
        parser.error('Independent replay must pass before publication')
    verified_ids = {r['episode'] for r in verification['episodes']}
    if not set(args.final_episodes).issubset(verified_ids):
        parser.error('Run independent replay again to cover every final episode')
    args.output.mkdir(parents=True, exist_ok=False)
    for name in ('source_hashes.json', 'replay_verification.json', 'quality_audit.json'):
        shutil.copy2(args.evaluation / name, args.output / name)
    (args.output / 'all_results.json').write_text(json.dumps(records, indent=2))
    (args.output / 'final_results.json').write_text(json.dumps(selected, indent=2))
    policy = args.output / 'solver'
    policy.mkdir()
    for name in ('controller.py', 'yam_client.py', 'TASK.md', 'REPORT.md'):
        shutil.copy2(args.solver / name, policy / name)
    (policy / 'results').mkdir()
    for row in selected:
        name = f"{row['episode']:03d}_{row['case']}"
        destination = args.output / 'episodes' / name
        destination.mkdir(parents=True)
        for filename in ('actions.json', 'trajectory.npz', 'result.json'):
            shutil.copy2(args.evaluation / name / filename, destination / filename)
        shutil.copy2(args.evaluation / name / 'result.json',
                     policy / 'results' / (row['case'] + '.json'))
        # Only rendered PNGs associated with the selected cases; no CLI logs.
        for screenshot in (args.solver / 'results').glob(row['case'] + '_*.png'):
            shutil.copy2(screenshot, policy / 'results' / screenshot.name)
        contact_log = args.solver / 'results' / (row['case'] + '.log')
        if contact_log.exists():
            shutil.copy2(contact_log, policy / 'results' / (row['case'] + '_contacts.txt'))
    # The agent report links these two grasp-comparison images.
    for name in ('scr.png', 'scr2.png'):
        source = args.solver / 'development/images' / name
        if source.exists():
            destination = policy / 'development/images' / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, destination)
    hashes = {str(p.relative_to(args.output)): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(args.output.rglob('*')) if p.is_file()}
    (args.output / 'bundle_hashes.json').write_text(json.dumps(hashes, indent=2))
    print(json.dumps({'output': str(args.output), 'final_cases': len(selected),
                      'successes': sum(r['success'] for r in selected),
                      'files': len(hashes)}))


if __name__ == '__main__':
    main()
