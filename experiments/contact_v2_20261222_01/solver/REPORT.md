# Dual YAM maintenance trials

## Development sweep

**6 of 10 passed** in consecutive episodes 42–51. Each verdict comes from that episode’s `finish` response. The host’s separate frozen-controller evaluation is pending.

| Case and screenshot | Episode and result data | Verdict | Final observations |
|---|---:|---|---|
| [roller_remove](trials/roller_remove.png) | [42](trials/roller_remove.json) | Pass | Both restraints cleared. Near end lifted 88.9 mm. |
| [roller_install](trials/roller_install.png) | [43](trials/roller_install.json) | Pass | Catch and socket engaged after release. Position error was 0.70 mm. |
| [end_cap_remove](trials/end_cap_remove.png) | [44](trials/end_cap_remove.json) | Pass | Two opposed grips separated the cap by 88.8 mm along the axis. |
| [end_cap_install](trials/end_cap_install.png) | [45](trials/end_cap_install.json) | Fail | The axle engaged but remained 5.1 mm out. The host flagged `dropped_target`. Final speed was 36.6 mm/s and spin was 0.23 rad/s. |
| [scraper_remove](trials/scraper_remove.png) | [46](trials/scraper_remove.json) | Pass | Catch and guide disengaged. The rail centre rose 55.0 mm. |
| [scraper_install](trials/scraper_install.png) | [47](trials/scraper_install.json) | Pass | Both guides and catch seated. Position error was 0.07 mm. |
| [water_tank_remove](trials/water_tank_remove.png) | [48](trials/water_tank_remove.json) | Fail | Right pads touched the lid near the front recess and closed together during the lift. The tank stayed seated with seal contact. |
| [water_tank_install](trials/water_tank_install.png) | [49](trials/water_tank_install.json) | Fail | Opposing side pressure tilted the loaded tank up to 11.3°. Its origin rose about 22 mm before it was lowered back to the table. No transfer into the station. |
| [water_tank_lid_remove](trials/water_tank_lid_remove.png) | [50](trials/water_tank_lid_remove.json) | Pass | The right gripper pulled the clasp open and held it through the lift. Final seal gap was 198 mm. |
| [water_tank_lid_install](trials/water_tank_lid_install.png) | [51](trials/water_tank_lid_install.json) | Fail | The clasp pinch lifted one edge. The lid slipped during transfer and the host flagged `dropped_target`. The empty gripper continued to the tank. The lid finished upside down on the table. |

The sweep used the last ten of 51 development resets. Two earlier exploratory runs overlapped at a reset (episodes 15–16), so their results were discarded. The reported sweep ran one case at a time. Earlier tuning attempts are excluded from the pass count.

## Reproduction

Run `python3 controller.py --case roller_remove` or substitute a case from the results table. Each invocation resets the case, observes the settled scene, attempts the operation and calls `finish` in a `finally` block. The separate `sweep.py` development driver runs the same entry point for every case returned by `info`. It writes selected fields of each host result, including the full final observation, and a rendered PNG under [trials](trials/). [The replay log](sweep.log) includes commanded-path IK residuals, observed TCP and gripper positions, target poses and contact pairs after moves.

## Controller

The routines use case-specific waypoints in millimetres. Scratch IK starts from the previous arm command. The maximum joint change sets a lower bound on each move duration. Holds allow the motors to settle under contact. Some tilted reaches use approximate IK solutions. The controller uses observed cap position after repositioning the roller and checks for success during roller settling and lid lifting. The remaining motion is largely open loop and tuned to these resets. No robustness to randomized poses, friction or payload was tested.

## Observations during tuning

- In the [roller grasp trial](trials/roller.png), closing high on the cylinder allowed it to slip. Lowering the right approach and shortening the final lift kept the pads engaged. During installation the roller sometimes rotated about 0.2 rad after both connections engaged. A further 7 mm descent before opening improved seating.
- During scraper removal the tab moved with the rail. An early trial lifted the rail centre about 29 mm while the catch remained engaged. Moving the grasp closer to the tab and raising the left pads with it cleared both guides.
- A direct cap grasp near the left arm base produced self-contact. The right hand moved the roller before the left hand pinched the cap. Some attempts disengaged the axle and still received a drop flag. The successful pull kept the cap low and moved the roller farther than the cap.
- The [side clasp](trials/clasp.png) could slip between the fingers during a pull. The right pads reached both sides of the flap on a tilted approach and followed the hinge arc. The lid swung toward vertical during lifting.
