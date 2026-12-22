# Dual YAM coding-agent baseline — 2026-12-22

**8 of 10 focused cases passed** in the final controller sweep. This is a
deterministic, privileged-state baseline, not a randomized success-rate estimate
or complete vacuum disassembly.

[RTX replay videos](https://zyc00.github.io/robot-vacuum-mujoco/docs/dual_yam/)
· [Deployment guide](../../docs/dual_yam_benchmark.md)
· [Submitted controller](solver/controller.py)
· [Agent-authored report](solver/REPORT.md)

## Final results

| Component | Removal | Installation |
| --- | --- | --- |
| Roller | Pass, episode 48 | Pass, episode 49 |
| End cap | Pass, episode 50 | Pass, episode 51 |
| Scraper | Pass, episode 46 | Pass, episode 47 |
| Water tank | Fail, episode 54 | Fail, episode 55 |
| Tank lid | Pass, episode 52 | Pass, episode 53 |

The [evaluator results](final_results.json) contain one trial per case, all with
zero MuJoCo warnings. The tank-removal grip lost contact as the arm rose; the tank
remained in the station. During installation the tank slipped and fell on its side.

Successful scores do not guarantee gentle handling: the roller slipped onto the
table, the lid flipped onto the table before being pushed clear, and wrist camera
housings contacted the table/chassis during cap insertion. The current predicate
checks task completion, not contact damage.

## Session and isolation

The fresh Codex CLI 0.170.0 session ran for **19 min 15 s** and used 58 episodes:
44 development, 10 final-sweep, then 4 additional unsuccessful tank-removal probes.
Episode 1 was a host smoke test and is excluded from agent results. The submitted
controller was unchanged across the final sweep and later probes. No explicit
model override was set; the CLI used its default model selection.

The agent had a separate Git workspace, read-only host/evaluator mounts, and a
separate PID namespace. Writing to the evaluator failed with a read-only error.
The host remains readable and network is shared; this is not secrets or network
isolation. Private CLI event logs and credentials are excluded from this bundle.

The agent received object poses, contacts, joints, sites and RTX RGB. Its policy
uses scratch-state IK and timed waypoints calibrated to the supplied resets;
the loose-cap grasp depends on its rocking phase. Only motor targets and guarded
fixture events are exposed for manipulation. Reset initialization is not counted
as an achievement. No teleport, injected-force or sticky-gripper API is available.

The evaluated implementation is commit
[`13081a6`](https://github.com/zyc00/robot-vacuum-mujoco/commit/13081a6df5d2d4179ac4e78c5af048f62d249a61).
[Source hashes](source_hashes.json) and [session/controller metadata](metadata.json)
identify the run. The archived prompt rounded the base height to 0.400 m; actual
geometry and observations use 0.403 m including mounting plates. The current
launcher corrects that description.

## Independent verification

CPU-only MuJoCo replay reproduced all **59** recorded episodes, including failures
and the host smoke test. Success flags matched and the maximum final part-pose
difference was **0**. Evaluator and asset hashes were unchanged. See
[replay verification](replay_verification.json).

The ten final [episodes](episodes/) include actions, 20 Hz trajectories and final
observations. All-attempt summaries are in [all_results.json](all_results.json);
submitted images and contact logs are under [solver/results](solver/results/).
The host did not edit the submitted controller.

The separate [tank-handling audit](quality_audit.json) found maximum tilt of
0.0039° during final lid removal and 0.1407° during lid installation. Failed tank
installation reached 95.38°. An earlier successful lid-removal attempt (episode 22)
tipped the tank by 37.25°; the agent revised that policy before the final sweep.
These are 20 Hz trajectory samples, not liquid-spill measurements. Water is visual-only.

Replay the ten published cases from the repository root:

```bash
PYTHONPATH=. .venv/bin/python scripts/replay_yam.py \
  experiments/dual_yam_20261222 --output .cache/published-yam-replay.json
```

To execute the submitted controller, start a fresh service following the deployment
guide, then copy the policy and its connection into an ignored workspace:

```bash
mkdir -p .cache/submitted-yam-policy
cp experiments/dual_yam_20261222/solver/controller.py scripts/yam_client.py \
  .cache/submitted-yam-policy/
cp .cache/NEW-EVALUATION/connection.json .cache/submitted-yam-policy/
cd .cache/submitted-yam-policy
../../.venv/bin/python controller.py --case end_cap_install
```

The policy needs NumPy/SciPy, supplied by the project's CAD environment. This runs
the submitted policy; use the isolated launcher for a new coding-agent experiment.

## Rendering evidence

RTX 4090, 1280×720: dynamic physics/render/readback measured 59.9 FPS over 180 frames
after 90 warmup frames. A separate HTTPS browser test received 28.0–29.4 FPS on the
same machine through a public tunnel; it does not measure a remote user's network.
See [performance data](performance/).

Physics runs at 500 Hz and real-time speed during actions, pausing between agent
commands while rendering continues. No frame generation is used. Videos re-simulate
the recorded motor actions through the same RTX scene and append one second of
final still image; they are independent physics replays, not live policy recordings.
