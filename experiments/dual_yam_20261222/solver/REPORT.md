# Dual YAM maintenance runs

**8 of 10 cases passed** in the final sweep. All ten finished with zero evaluator warnings. These are single trials at the supplied resets.

Run one episode with `python3 controller.py --case roller_remove`. The controller uses the supplied Client for reset, observations, seeded IK, motor commands, guarded fixture events, rendering and finish. The policies use timed waypoints calibrated to these focused resets. The cap pinch in particular depends on the timing of the loose cap's rocking motion.

## Final runs

Each row comes from a separate evaluator `finish` response. The JSON responses, contact logs and screenshots are in [results](results/).

| Case | Episode | Result | Observed behavior |
|---|---:|---|---|
| scraper_remove | 46 | Pass | Pinched the middle and held the strip 87 mm above its initial height. |
| scraper_install | 47 | Pass | A 33 mm offset avoided the chassis. The tilted strip leveled as it seated. |
| roller_remove | 48 | Pass | Pressed the button 2.17 mm. The roller slipped during transfer and settled clear on the table. |
| roller_install | 49 | Pass | Opened the jaws over the trough and let the roller settle before latching. |
| end_cap_remove | 50 | Pass | Pulled the roller along its axis, leaving the released cap on the table. |
| end_cap_install | 51 | Pass | The left arm aligned the tilted cap. The right pushed and rolled the cylinder until the latch engaged. Wrist camera housings also contacted the table and chassis. |
| water_tank_lid_remove | 52 | Pass | Pulled the clasp to 1.08 rad, released the lid and slid it off. It flipped onto the table. A second push cleared the upright tank. |
| water_tank_lid_install | 53 | Pass | Raised the lid before crossing the tank, then seated the clasp side and centered the lid. Pre-latch error was 0.58 mm and 2.37°. |
| water_tank_remove | 54 | Fail | Release succeeded. The jaws closed against each other at the slot and lost lid contact as the arm rose. The tank remained seated. |
| water_tank_install | 55 | Fail | The front handle pinch lifted one edge. The tank tilted, slipped and landed on its side, 437 mm from the target. |

## Development observations

The [original wrist roll](development/images/scr.png) put the pads on top of the scraper. Turning the jaws across the strip produced [opposing contacts](development/images/scr2.png). Moving the roller instead of pinching the thin end cap avoided grasping both together. The [roller lift](results/roller_remove_lift.png) and [lid transfer](results/water_tank_lid_install_cross.png) show intermediate states.

Four additional tank-removal probes (56–59) spread the fingers inside the slot. Both fingers contacted the lid in some trials, but the tank never cleared the station. All four finished unsuccessfully. The final controller retains the tested pinch approach.
