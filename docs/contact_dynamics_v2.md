# Contact v2: task-specific contact and connection reductions

The published **8/10** result and ten videos belong to the simplified **v1**
evaluator. They remain reproducible, but do not establish realistic maintenance
performance. `ContactDualYamTask` is a separate, mechanism-informed v2 prototype.
Its force, clearance and friction values are **unmeasured hypotheses**, not
ECOVACS specifications or a calibrated digital twin.

## Evidence and retained difficulty

The source recording is a scrubbed screen recording titled T90S PRO, not proof
that every T90 variant has identical mechanisms. In its 22–27 s window, a hand
holds the blue catch while lifting one end, then disengages the other end. In
29–33 s, the person pinches the cap and pulls it axially. No mandatory twist is
visible. At 44–48 s, the scraper is released at a tab and lifted out.

The [ECOVACS maintenance FAQ](https://help.ecovacs.com/us/support/faq-detail?id=1924)
describes button release followed by outward extraction, a firm pull to separate
the end cover, and alignment with the drive before reinsertion. The
[T90 OMNI manual](https://site-static.ecovacs.com/upload/file/support/2026/02/26/070551_6532%24T90OMNIInstructionManual-ANZ.pdf)
provides additional mechanism context, not measured parameters for the recorded
T90S PRO. The supplied photo and user clarification establish that the black flap
connects the **lid to the tank**, not the tank to the station.

| Task pair | What v1 omitted | Contact v2 reduction | Difficulty retained |
|---|---|---|---|
| Roller removal / installation | One button check permanently disabled a weld; a straight lift could solve it | Spring-return button, near-end retaining hook, drive-side socket with radial clearance and sliding resistance | Maintain release while the hook clears; lift the near end and withdraw the opposite support; align and seat both ends on installation |
| End-cap removal / installation | Software release removed all axial retention | Finite axial detent potential, sliding friction, two separated bearing contact modes, native hollow-sleeve collision geometry | Supply an opposing reaction, pull along the shaft, resist cocking; insertion requires entering the bore in alignment and crossing the detent barrier |
| Scraper removal / installation | Release tab was a rigid decoration and release was an API event | One compliant tab coordinate, retaining hook, two widely separated guide contacts and sliding resistance | Press and lift, avoid binding a long part by lifting/skewing one end, guide both ends back before the catch seats |
| Lid removal / installation | Open-angle check followed by software weld removal/addition | Bistable flap torque, distributed compliant catch reactions, finite seal breakaway; capture requires seating and orientation | Open the flap physically, stabilize the tank against seal force, lift without tipping, reseat and close the flap |
| Tank removal / installation | Station seating weld; visible water contributed no weight | No station weld, native compartment walls and guides, localized seating friction, 2 kg nominal water load with shifted CoM/inertia | Provide sufficient grip and lift force, clear the compartment before lateral motion, avoid tipping and jamming during insertion |

For a parallel gripper, the roller operation naturally favors one arm maintaining
button pressure while the other supports and extracts the roller. V2 does **not**
award points simply for using two arms: a physically feasible one-handed tool or
external fixture should also be possible. Similarly, moving a roller away from a
cap held in a fixture can be valid. The old video’s cap had only tabletop support;
its small friction force was enough only because axial retention was absent.

## Model and parameters

The model retains six-DoF free bodies, full robot joint dynamics and native
collision obstacles. Fine plastic flexures, seals and bearing contact patches
are reduced to local mechanical modes. All policy actions are motor targets.
There is no part teleport, sticky grasp, policy-accessible external force, or
`release()` / `latch()` state transition. Those calls explicitly fail in v2.

Connection forces act on both objects with equal and opposite world wrenches.
They include lever arms, finite engagement depths and clearance-dependent radial
reaction. A finite detent uses

`U(x) = F_peak * stroke / (2*pi) * (1 - cos(2*pi*x/stroke))`

within its engagement interval. Extraction and insertion cross an energy barrier;
there is no attraction after disengagement. Regularized Coulomb friction opposes
relative sliding. Cap bearing normal load also increases axial friction, so
side loading makes extraction harder. Guide capture is local, not a long-range alignment force.
Hybrid catch transitions use physical joint travel and local clearance, not an
agent instruction. This is a reduced constitutive model, not a full flexible-body
contact or fracture simulation; the complete hybrid model has not received a
formal passivity proof.

Grasping uses native pad/object contacts. Explicit contact pairs assign a lower
wet-roller coefficient instead of inheriting the larger gripper default through
MuJoCo’s mixing rule. Sliding, torsional and rolling friction are distinct;
[MuJoCo 3.6 contact documentation](https://mujoco.readthedocs.io/en/3.6.0/modeling.html#contact-parameters)
explains the pair parameters. All contacts use the elliptic cone.

Nominal values in [`contact_dynamics_v2.json`](../configs/contact_dynamics_v2.json):

| Quantity | Nominal assumption | Calibration needed |
|---|---:|---|
| Button travel / spring | 2 mm / 900 N/m | Force–travel curve and return time |
| Cap detent peak / stroke | 8 N / 4 mm | Slow pull and push curves, including hysteresis |
| Cap axial sliding resistance | 2 N + 0.2 × bearing normal load | Force versus overlap, contamination and speed |
| Cap radial clearance | 0.4 mm | Bore, shaft and bearing measurements |
| Pad–wet-roller sliding coefficient | 0.45 | Slip force versus normal grip force; suggested sweep 0.25–0.65 |
| Pad–plastic / table sliding coefficients | 0.55 / 0.35 | Dry/wet tests for the actual pad and workbench |
| Water load | 2 kg | Tank fill mass and center of mass; sweep 0–3 kg |

The 1 ms step resolves the small compliant modes. The old 500 Hz/720p throughput
measurement does not transfer automatically to v2. The viewer defaults to a
20 FPS render target, adjustable with `--fps`; this does not change the 1 ms
physics step. Actual frame rate and real-time factor must both be measured. Rendering still consumes the
authoritative MuJoCo body transforms, including the new scraper button.

The water is a rigid added load. There is no CFD, free-surface slosh, spilling,
fluid–structure coupling or simulated plastic damage. Sustained excess force,
penetration and tank tilt are diagnostics used to reject poor handling; their
thresholds are also assumptions. Frame-level kinematics and video alone cannot
identify these material parameters.

## Evaluation and reproducibility

Removal now needs mechanical disengagement, clearance, stable motion and evidence
of controlled contact handling. Installation must remain seated after releasing
the gripper. Dropping a previously grasped target, tipping the tank beyond the
configured limit, sustained excess penetration or connection overload invalidates
success. Success is re-evaluated and revoked if conditions are subsequently lost.
These quality rules are benchmark choices, separate from the physical force model.

The archived v1 sources, assets and experiment bundle are unchanged. New files:

- [`contact_dynamics.py`](../robot_bench/contact_dynamics.py): contact profiles, load inertia, passive connection modes.
- [`dual_yam_contact.py`](../robot_bench/dual_yam_contact.py): v2 resets, stepping and evaluator.
- [`contact_server.py`](../robot_bench/contact_server.py): separate action service and optional RTX viewer.
- [`test_contact_dynamics.py`](../tests/test_contact_dynamics.py): mechanism probes and negative controls.

Run the tests:

```bash
PYTHONPATH=. .venv/bin/python -m unittest discover -s tests -v
```

Fifteen v2 tests cover all ten stable resets without mount welds; blocked software
release; button-hold timing; table dragging versus opposed cap extraction;
transverse loading; side-load-dependent axial friction; cap reinsertion; off-axis capture rejection; scraper tab and
guides; physical lid opening; loaded-tank extraction; detent work; and internal
wrench balance. A short-drop landing test rejects a dropped part even if its
flight lasts less than the unsupported-flight timeout. An equivalence test checks that the optimized lid
reaction matches the original four-point spring wrench. The [mechanism probe figure](contact_v2/mechanism_probes.png) and its
[raw data](contact_v2/mechanism_probes.json) can be regenerated with
`PYTHONPATH=. .venv/bin/python scripts/probe_contact_mechanics.py` (requires
Matplotlib). Some probes use a **declared test fixture and applied test loads**
to isolate a mechanism. They are not robot-policy successes and are unavailable
through the action API. The existing twenty v1 tests remain unchanged.

The [three RTX mechanism videos](contact_v2/index.html#videos) visualize these
loads with fixed cameras, force arrows and displacement readouts at 1080p/30 FPS.
They are explicitly **external-load probes, not agent rollouts**. Presentation
uses 20×, 40× or 80× slow motion; the integrator stays at 1 ms. The cap-fixture
clips show only the first 20 ms of the original 45 ms probe so the freed cap stays
in view. The fixture fixes the roller numerically and disables gravity; it is
not a simulated robot grasp. Per-video JSON contains each physical-step trace,
camera, timing, fixture conditions and source hashes.

```bash
PYTHONPATH=. NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1 \
  .venv-rtx/bin/python scripts/render_contact_probes.py
python scripts/build_contact_report.py
```

Rendering requires the existing RTX environment, FFmpeg and Noto Sans CJK fonts.

Reapply the old controller’s saved motor commands to v2:

```bash
PYTHONPATH=. .venv/bin/python scripts/audit_contact_v2.py
```

The [audit JSON](contact_v2/legacy_action_audit.json) records both versions’ results,
rejected legacy API calls and quality diagnostics. This is a compatibility and
shortcut audit, **not a newly adapted agent evaluation**, and a lower score alone
is not evidence that v2 matches the real machine. Physical parameter calibration,
force-curve comparison, tolerance sweeps and a new isolated solver trial remain
necessary before making that claim.

Start v2 on a separate port and output directory:

```bash
PYTHONPATH=. NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1 \
  .venv-rtx/bin/python -m robot_bench.contact_server \
  --rtx --port 8878 --fps 20 --output .cache/yam-contact-v2
```

For physics-only evaluation, omit `--rtx` and use `.venv/bin/python`. The service
writes private `connection.json`, a read-only `viewer.json` for RTX, source hashes,
and authoritative episode logs into its output directory. The existing client
can use the new connection file. `info` advertises `contact-v2.0`, physical actions
`["move"]`, parameters and handling criteria. IK is still a scratch-state helper.
Do not reuse the v1 solver prompt that instructs an agent to call release/latch.

## Fresh agent sessions and a frozen final sweep

The first fresh contact-v2 session completed 51 development episodes. Its frozen
controller passed **6/10** separate final cases: both roller tasks, cap removal,
both scraper tasks and lid removal. Cap insertion, tank removal/insertion and
lid insertion failed. [All ten RTX videos](contact_v2/agent/index.html) include
the failures; the [experiment bundle](../experiments/contact_v2_20261222_01/README.md)
contains the controller, action logs, trajectories and independent replay checks.
This is one fixed initial state per case with privileged state and IK, not a
randomized success rate. An initial host environment import error is documented
separately and excluded from the score; no controller or physics edits were made.

The v2 launcher supplies a new task specification and the standalone API client.
It hides the benchmark checkout, assets, Git history and previous experiment
records from the child, while exposing the Python environment read-only. A
Bubblewrap PID namespace and read-only host mounts separate the solver process
and writes; the solver workspace and its temporary runtime remain writable.
The child uses the existing CLI authentication at its usual path, with prior
Codex state hidden. Network remains shared, so this is not adversarial network
or credential isolation. The launcher verifies the filesystem/PID boundary
before starting the model. It does not select a model override.

```bash
python scripts/run_contact_agent.py \
  --run .cache/contact-agent-NEW \
  --connection .cache/contact-development-NEW/connection.json
```

Use a fresh evaluator output directory for development. After the agent exits,
start another unchanged contact-v2 evaluator with a separate output and port.
Freeze the submitted controller and run one final episode per case:

```bash
PYTHONPATH=. .venv/bin/python scripts/evaluate_contact_agent.py \
  --agent-run .cache/contact-agent-NEW \
  --evaluation .cache/contact-final-NEW \
  --output .cache/contact-frozen-NEW --port 8880
PYTHONPATH=. .venv/bin/python scripts/replay_contact.py .cache/contact-final-NEW
```

The final gateway allows exactly one reset of the assigned case and rejects
retries. Frozen controller/client files are mounted read-only. The host does not
repair the policy; a program that fails to start is recorded as an empty failed
attempt. The runner uses `python3` from PATH for the submitted entry point and
preflights NumPy/SciPy imports inside the same isolation boundary before testing.
Independent replay verifies outcomes, quality flags, final part poses,
full qpos, control targets and equality states against the evaluator's records.
Development attempts and final results remain separate. Publishing uses an
allowlist; credentials, connection URLs and private model event logs are excluded.

The launcher uses `codex exec --ephemeral --sandbox workspace-write` with isolated
state, following the [official non-interactive documentation](https://learn.chatgpt.com/docs/non-interactive-mode).
