# Contact v2: fresh coding-agent evaluation

**6 / 10 final cases passed.** A new isolated Codex
session wrote this controller against contact-v2.0. This is separate from the
old-controller compatibility replay and from external-load mechanism probes.

The agent ran for 16.2 minutes and completed
51 development episodes. The host froze the submitted controller and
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

| Case | Final result | Observable failure / completion |
|---|---|---|
| roller_remove | PASS | 通过新版判据 |
| roller_install | PASS | 通过新版判据 |
| end_cap_remove | PASS | 通过新版判据 |
| end_cap_install | FAIL | 评测器检测到目标掉落；尚未完成对齐、插入或机械闭锁；目标尚未静稳 |
| scraper_remove | PASS | 通过新版判据 |
| scraper_install | PASS | 通过新版判据 |
| water_tank_remove | FAIL | 目标尚未达到完整拆离净空；有效夹持接触时长不足 |
| water_tank_install | FAIL | 尚未完成对齐、插入或机械闭锁 |
| water_tank_lid_remove | PASS | 通过新版判据 |
| water_tank_lid_install | FAIL | 评测器检测到目标掉落；尚未完成对齐、插入或机械闭锁 |

## Protocol and limits

- Physics: contact-v2.0, 1 ms integration, unchanged across development and final
  tests. Mechanism parameters remain uncalibrated assumptions.
- Observation: privileged poses, contacts, joints, sites, connection metrics,
  scratch-state IK and 720p Omniverse RTX images; not vision-only.
- Session: codex-cli 0.179.0; CLI default model, no explicit override.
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
PYTHONPATH=. .venv/bin/python scripts/replay_contact.py experiments/contact_v2_20261222_01
```
