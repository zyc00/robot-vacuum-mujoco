# Contact v2.0: fresh dual-YAM coding-agent trial

Write a new controller using `from yam_client import Client; c=Client()`.
The benchmark implementation, previous policies and evaluation logs are hidden.
Read-only Python with NumPy and SciPy: `/home/jigu/projects/robot_bench/.venv/bin/python`.
Do not import benchmark modules. The task is state-assisted, not vision-only.

## API

- `c.call('info')`: ten cases, robot limits, geometry and mechanism parameters.
- `c.call('reset',case='roller_remove')`: start a scored, settled initial state.
- `c.call('observe')`: xyz+wxyz part poses, alignment, arm joints/TCP, sites,
  contacts, connection diagnostics, quality failures and success.
- `c.call('ik',arm='left',position=[x,y,z],quaternion=[w,x,y,z],seed=[six angles])`:
  optional orientation and seed; scratch-state calculation, no collision planner
  and no movement. TCP is grasp_site between finger pads. Check returned errors.
- `c.call('move',left=[six angles],right=[six angles],left_gripper=.035,
  right_gripper=.035,seconds=1.0)`: all arguments optional. Omitted arms hold
  targets. Targets interpolate at <=1.5 rad/s, seconds in [.02,6]. Gripper target
  is [-.005,.0475] metres, positive opens and -.005 squeezes. Load/contact can
  prevent actual joints from reaching commanded angles. Both arms can move in
  the same call. Physics advances during actions and pauses between calls.
- `c.render('view.png',view='overview')`: current RTX RGB; views
  overview/front/top/roller/tank. Inspect useful images with your image tool.
- `c.call('finish')`: save authoritative action log, trajectory and result on
  the host. Only the returned success flag is accepted as success evidence.

There is NO release/latch API in this version. No external force, free-body pose,
grasp weld, gravity or physics parameter setters are exposed. Calling unsupported
actions cannot release components. API failures are exceptions, not transitions.
Maximum episode length is 180 simulated seconds; up to 80 development resets.

## Cases and mechanics

Cases: roller, end_cap, scraper, water_tank_lid, water_tank; each has _remove and
_install. These are focused sub-tasks, not a full sequential disassembly. Cap and
scraper cases initialize the roller on the table. Lid cases initialize the tank
on the table. Installation starts with the target part loose. Initial setup is
not an agent accomplishment. Read the actual settled pose after every reset.

- Roller: a spring-return button must remain pressed while the near end clears
  the retaining hook (nominal 10 mm). The opposite drive socket then needs axial
  withdrawal. Releasing the button early lets the catch constrain it again.
- End cap: oppose a finite axial detent and sliding/bearing friction, normally
  by stabilizing the roller while pulling the cap along its axis. Side loads
  create bearing reactions and additional friction. Spin is allowed; no forced
  twisting sequence is required. Table friction alone may not hold the cap.
- Scraper: spring tab, retaining hook and two separated guides. Maintain release
  until clear, avoid cocking the long component, align both guides for insertion.
- Lid: bistable clasp, distributed catch reactions and finite seal resistance.
  Physically open the clasp, stabilize the tank and lift. Reseat and physically
  close the clasp for installation. Clasp motion is a real hinge coordinate.
- Tank: water adds 2 kg nominal mass and inertia. No mounting weld. Native walls,
  guide contacts and seating friction require secure grasp, clearance and
  alignment. Avoid tipping or dropping the load. Water slosh is not simulated.

All parts remain six-DoF bodies. Grasping relies on pad contacts and friction.
Parameters are hypotheses, not calibrated measurements of a real appliance.
Use `info` for exact nominal parameters and `observe.connections` for live state.

## Score and handling

Removal requires actual disengagement, whole-part clearance, z>.395 m, speed
<.08 m/s, stable grasp or support, and >=.12 s of prior grasp-contact evidence.
Cap tasks may use evidence of grasping the roller. Installation requires seating,
connection engagement, alignment, speed<.02 m/s, angular speed<.1 rad/s and
release of the gripper after insertion. Maintain the valid state for >=.5 s.
Drops, tank tilt>25 degrees on tank/lid cases, sustained penetration and
connection overload invalidate an episode. Success can be revoked if lost.
`move(seconds=1)` holds motor targets and lets the scene settle; it does not fix
loose parts in space. `finish` does not advance time or turn a failure into success.

Table z=.4 m. Arm bases x=+/-.305,y=-.38,z=.403, facing +Y. Home gripper TCP +Z
points horizontally +Y; a downward grasp needs a quaternion mapping TCP +Z to
world -Z. Read observations/sites to verify actual poses and contacts. Motors
use upstream gains/force limits and robot-link gravity compensation; payloads
are not gravity-compensated. Plan clearance before changing wrist orientation.

The final frozen controller will be run once per case on unchanged physics.
You may develop with retries, but do not report that as randomized generalization.
Save failed results as well as successes. Do not embed credentials in code/report.
