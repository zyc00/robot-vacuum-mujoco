# Dual YAM maintenance benchmark

> This document describes the archived v1 evaluator. Its 8/10 result and videos
> use simplified fixture events. See [Contact v2](contact_dynamics_v2.md) for the
> separate task-specific mechanical reductions, revised quality criteria and API.

This benchmark couples two YAM arms in MuJoCo to a live NVIDIA Omniverse RTX
renderer. The physics state is authoritative: the renderer receives body poses,
and the coding agent receives images and an action API. Images are rendered from
the actual simulation, not generated or interpolated video.

The first isolated coding-agent run completed **8/10** cases in its final sweep.
See the [experiment report and replayable action logs](../experiments/dual_yam_20261222/README.md)
and [RTX videos](https://zyc00.github.io/robot-vacuum-mujoco/docs/dual_yam/).

The YAM / linear_4310 model is from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/i2rt_yam),
under its included MIT license. The upstream joint ranges, motor gains, force
limits, finger contact geometry, and gravity compensation are preserved. Two
arms are mounted 610 mm apart on the existing maintenance workbench.

## Real-time simulation and rendering

- MuJoCo 3.6.0 integrates contacts at 500 Hz.
- NVIDIA ovrtx 0.7 renders `RealTimePathTracing`, with 4 general bounces and 6
  additional specular/transmission bounces. No frame generation is enabled.
- Existing detailed CAD, procedural PBR textures, HDR lighting, and the roller
  fibres are reused. Native MDL materials provide refractive tank walls (IOR 1.47)
  and water (IOR 1.333), rather than the older USD alpha approximation.
- Physics advances at real-time speed during an action and pauses between agent
  actions. The browser continues rendering while physics is paused. This preserves
  action-log reproducibility independently of the coding agent's thinking time.
- The browser is a read-only WebSocket JPEG viewer, with camera selection,
  received FPS, render/encode time, network round-trip time, and simulation time.
  The agent's `render` call returns PNG from the same RTX scene.

Initial measurements on the local RTX 4090 / driver 570.211.01 at 1280×720:

| Measurement | Observed |
| --- | ---: |
| Dynamic rendering + MuJoCo + CPU RGB readback, before streaming | 59.9 FPS |
| HTTPS browser stream | approximately 29 FPS |
| RTX render + JPEG encode in the live service | approximately 22–24 ms |
| Wall time for a 1 s simulation action | 1.026 s |

The throughput measurement is a 180-frame run after 90 warmup frames; it excludes
browser encoding and transport. The HTTPS result is a separate, same-host browser
test through a public tunnel, not a guarantee for a remote user's network.
The installed driver uses ovrtx's previous DLSS-RR version; no driver upgrade was
performed. ovrtx itself is pre-release software. Water currently has a fixed
visual fill level, without fluid dynamics, sloshing, or liquid mass.

Install the renderer in a separate environment so its USD dependencies do not
replace those used by CAD generation:

```bash
uv venv .venv-rtx --python 3.10
uv pip install --python .venv-rtx/bin/python -r requirements-rtx.txt
NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1 \
  .venv-rtx/bin/python -m robot_bench.rtx_server
```

The renderer needs access to the NVIDIA driver. The service binds only to
`127.0.0.1:8877`. The default output directory is `.cache/yam-rtx-evaluation`:

- `viewer.json` contains the read-only browser URL.
- `connection.json` contains the private agent action API URL. Do not publish it.
- Each completed episode contains `actions.json`, `trajectory.npz`, and
  `result.json`; `results.json` indexes the completed episodes.
- `source_hashes.json` identifies the evaluator and assets used for the run.

For remote viewing, put a tunnel in front of port 8877 and append the path from
`viewer.json` to the tunnel's HTTPS origin. The viewer never contains the action
API credential. Temporary tunnel URLs expire when that tunnel stops.

Measure rendering without another RTX server competing for the GPU:

```bash
PYTHONPATH=. NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1 \
  .venv-rtx/bin/python scripts/benchmark_rtx.py --frames 180
```

## Task scope

There are ten focused cases: removal and installation for each of five parts.
They are not a claim of autonomous, end-to-end vacuum disassembly.

| Component | Required interaction / initial condition |
| --- | --- |
| Roller | Physically press the blue release button, then extract; install with cap attached and scraper mounted. |
| End cap | Pull the cap away from the roller axle; roller starts extracted on the table. |
| Scraper | Extract or insert the rail; roller starts extracted on the table. |
| Water tank | Lift the tank from the station or insert it; lid remains attached. |
| Tank lid | Physically open the hinged clasp and separate the lid, or insert and close it; tank starts on the table. |

Reset positions are declared episode initial conditions and are not counted as
agent achievements. Removal requires conservative whole-part clearance and
stability for 0.5 simulated seconds. Installation requires the existing guarded
mount, alignment and low speed for 0.5 seconds. `release` and `latch` implement
abstract fixture events with button/clasp/order/pose/contact checks; they never
move an object. The hinged clasp approximates an elastic plastic clip.

The initial coding-agent baseline has **privileged state** (poses, contact reports,
joint angles and sites) in addition to RTX RGB. It is not a vision-only policy.
Scratch-state inverse kinematics is available; it does not mutate live state and
does not guarantee collision-free motion. There are no sticky-gripper welds or
object force/pose commands. The only motion action drives the 14 motor targets.

## Isolated coding-agent session

After the service is ready:

```bash
python3 scripts/run_yam_agent.py \
  --run .cache/yam-agent-NEW \
  --connection .cache/yam-rtx-evaluation/connection.json
```

This starts a fresh, non-interactive Codex CLI session. It uses a separate Git
repository containing only the task specification and API client. Linux
Bubblewrap makes the host and evaluator read-only and gives the agent its own
process namespace. Only its solver workspace, private runtime directory and
temporary directory are writable. User configuration, project rules and
escalation are disabled for the child session. The existing Codex authentication
is read-only; `HOME` and `CODEX_HOME` are unchanged. This was checked by attempting
to write outside the solver workspace: the kernel rejected it as read-only.

This is a filesystem-write/process boundary, not a separate machine or a
network/secrets isolation guarantee. The host remains readable, and network is
shared for the Codex connection and localhost action API. Private event logs are
kept under `.cache` and are never published. The evaluator independently owns
success flags and trajectories; an agent-authored report is not accepted as proof.

Replay recorded actions independently, without the renderer or the agent:

```bash
PYTHONPATH=. .venv/bin/python scripts/replay_yam.py .cache/yam-rtx-evaluation
```

This verifies evaluator/asset hashes, the success outcome, and final part poses.
For a new experiment, use a fresh output directory and an unused service port;
do not change evaluator sources or assets while a scored run is active.

Inspect collateral tank tipping separately from the frozen primary score:

```bash
PYTHONPATH=. .venv/bin/python scripts/audit_yam_rollouts.py .cache/yam-rtx-evaluation
```

The diagnostic reports tank tilt from the 20 Hz trajectory and flags excursions
above 20 degrees. This is a handling-quality diagnostic, not a simulated spill
measurement. The current primary removal predicate does not require the parent
tank to remain upright, so a successful score alone is not sufficient evidence of
good handling. Both outcomes should be reported.

The [video gallery](https://zyc00.github.io/robot-vacuum-mujoco/docs/dual_yam/)
contains one 1920×1080, 30 FPS RTX video for each of the ten final episodes,
including both unsuccessful tank cases. Generate the complete set after the live
agent run has finished. This re-simulates the saved motor actions; it does not
animate saved object poses. Avoid running a second renderer during a live FPS
measurement.

```bash
PYTHONPATH=. NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1 \
  .venv-rtx/bin/python scripts/render_yam_episode.py \
  --run experiments/dual_yam_20261222 \
  --output-dir docs/dual_yam/videos
python3 scripts/build_yam_gallery.py
```

Each episode uses a fixed camera from
[`configs/yam_replay_cameras.json`](../configs/yam_replay_cameras.json):
roller, end-cap and scraper views look across the bench from the far side;
tank and lid views look from the front-left. The camera stays still for the entire
episode, with no cuts, tracking or speed changes. The 38 mm lens uses the
renderer’s 36 mm horizontal aperture. Videos include a 0.6-second opening hold
and a 1-second final hold. They are offline exports, not a new measurement of
real-time 1080p performance.

The batch command checks the frozen evaluator and asset hashes before rendering.
Each clip is published only after its success flag and final part poses match
the recorded episode. Its adjacent JSON records the action-file hash, camera,
duration and replay comparison; `videos/manifest.json` indexes all ten clips.
For one episode, replace `--run` and `--output-dir` with the episode-directory
positional argument and `--output path/to/video.mp4`. `--view overview` can
override the task camera with a legacy view.

## Validation

`python -m unittest discover -s tests -q` currently includes 20 tests: existing
asset/task checks, all ten dual-arm resets, action limits, release gating, real
motor motion, the fact that IK leaves live state unchanged, and USD/MuJoCo
transform parity for all 33 bodies including the articulated clasp. Passing these
tests validates the environment; it does not establish agent task success.

The renderer and integration follow the upstream
[ovrtx Python examples](https://github.com/NVIDIA-Omniverse/ovrtx/tree/main/examples/python)
and [Codex non-interactive session documentation](https://learn.chatgpt.com/docs/non-interactive-mode).
