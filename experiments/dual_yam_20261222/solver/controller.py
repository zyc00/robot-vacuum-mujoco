"""Contact manipulation waypoints for the ten YAM component tasks."""

import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from yam_client import Client

c = Client()
a = "left"
# Downward orientations. X and B close along world Y with opposite wrist rolls.
X = [0, 1, 0, 0]
B = [0, 0, 1, 0]
Y = [0, -(2**-0.5), 2**-0.5, 0]
out = Path("results")


def mv(p=None, t=0.4, g=None, q=Y, seed=None):
    """Send a seeded TCP waypoint or hold, respecting the joint speed limit."""
    kw = {}
    if p is not None:
        prev = c.call("observe")["arms"][a]["command"]
        solution = c.call("ik", arm=a, position=p, quaternion=q, seed=seed or prev)
        kw[a] = solution["joints"]
        delta = max(abs(x - y) for x, y in zip(prev, kw[a]))
        if delta > 1.5 * t:
            t = delta / 1.5 + 0.01
    if g is not None:
        kw[a + "_gripper"] = g
    o = c.call("move", seconds=t, **kw)
    target = o["parts"][part]
    contacts = sorted(set((j["body1"], j["body2"]) for j in o["robot_contacts"]))
    print(round(o["time"], 3), np.round(target["pose"][:3], 5), contacts, flush=True)
    return o


def event(name, act="release"):
    try:
        state = c.call(act, name=name)
        print(act, name, "mounted", state["parts"][name]["mounted"])
    except ValueError as error:
        print("Guard declined", error)


def snap(label, view):
    c.render(str(out / (case + "_" + label + ".png")), view=view)


def scraper_remove():
    mv([-0.25, -0.082, 0.535], 1.5, 0.013, X, [-0.18, 1.7, 1.3, -1, 0, -1.75])
    mv(t=0.4)
    mv([-0.25, -0.082, 0.481], 0.7, q=X)
    mv(t=0.3)
    mv(g=-0.005, t=0.5)
    event("scraper")
    mv([-0.25, -0.082, 0.57], 0.85, q=X)


# Offset the grasp rightward to avoid the front of the chassis.
def scraper_install():
    mv([-0.167, -0.241, 0.49], 1.4, 0.010, B, [-0.64, 1.3, 0.9, -1.2, 0, 0.93])
    mv(t=0.4)
    mv([-0.167, -0.241, 0.41], 1, q=B)
    mv(t=0.35)
    mv(g=-0.005, t=0.6)
    mv([-0.167, -0.241, 0.535], 1, q=B)
    mv(t=0.35)
    mv([-0.217, -0.082, 0.54], 1.5, q=B)
    o = mv(t=0.5)
    print(o["parts"]["scraper"])
    snap("transport", "roller")
    mv([-0.218, -0.081, 0.484], 0.85, q=B)
    mv(t=0.5)
    event("scraper", "latch")


# Press with one pad, then change wrist roll to pinch across the trough.
def roller_remove(x=-0.269, y=-0.114, g=0.020, z=0.47):
    mv([-0.407, -0.114, 0.53], 1.3, 0.005, Y, [0.37, 1.6, 1.4, -1.4, 0, 0.37])
    mv(t=0.35)
    mv([-0.407, -0.114, 0.476], 0.7)
    o = mv(t=0.35)
    print(o["button_travel_m"])
    snap("button", "roller")
    event("roller")
    mv([-0.407, -0.114, 0.535], 0.6)
    mv([x, y, 0.53], 1.6, g, X)
    mv(t=0.5)
    mv([x, y, z], 0.85, q=X)
    mv(t=0.4)
    mv(g=-0.005, t=0.55)
    mv([x, y, 0.56], 0.56, q=X)
    snap("lift", "roller")
    mv([-0.212, -0.284, 0.535], 0.85, q=X)
    snap("roller_up", "roller")
    for i in range(4):
        o = mv(t=0.25)
        print(np.round(o["parts"]["roller"]["pose"][3:], 3))


def end_cap_remove():
    # Slide the roller off the released axle while the table supports the cap.
    mv([-0.15, -0.29, 0.5], 1.4, 0.032, B, [-1, 1.2, 0.8, -1, 0, 0.5])
    mv(t=0.35)
    mv([-0.15, -0.29, 0.418], 0.92, q=B)
    mv(t=0.3)
    mv(g=0.004, t=0.55)
    event("end_cap")
    for i in range(1, 10):
        o = mv([-0.15 + 0.022 * i, -0.29, 0.419], 0.36, q=B)
        print(np.round(o["parts"]["roller"]["pose"], 4))


def roller_install(x=-0.232, y=-0.29, z=0.418):
    mv([x, y, 0.5], 1.4, 0.032, B, [-0.7, 1.1, 0.8, -1, 0, 0.8])
    mv(t=0.35)
    mv([x, y, z], 0.92, q=B)
    mv(t=0.3)
    o = mv(g=0.003, t=0.55)
    print(o["parts"]["roller"])
    mv([x, y, 0.54], 1, q=B)
    o = mv(t=0.3)
    print(o["parts"]["roller"])
    mv([-0.262, -0.112, 0.54], 1.65, q=B)
    mv(t=0.6)
    mv([-0.262, -0.112, 0.484], 0.8, q=B)
    mv(t=0.45)
    snap("seat", "roller")
    mv(g=0.034, t=0.32)
    mv(t=0.45)
    event("roller", "latch")


def tilt(deg):
    return np.roll(
        (
            R.from_euler("y", deg, degrees=True) * R.from_euler("z", 180, degrees=True)
        ).as_quat(),
        1,
    ).tolist()


def hook(x=0.19, z=0.532, deg=-135):
    global a
    a = "right"

    def step(x, z, t, g=None):
        o = mv([x, -0.2, z], t, g, tilt(deg), [0, 1.3, 0.9, -1.3, -0.8, -1.6])
        print(
            round(o["latches"]["tank_lid_latch"]["angle_rad"], 4),
            np.round(o["sites"]["pull_tank_lid_latch"], 4),
        )

    c.call("move", right=[0, 0.75, 1.25, -0.55, 0, 0], seconds=0.6)
    step(0.224, 0.54, 1.5, 0.032)
    mv(t=0.45)
    step(x, z, 0.7)
    step(x, z, 0.6, -0.005)
    for i in range(1, 6):
        step(x + 0.008 * i, z + 0.001 * i * i, 0.18)
    snap("clasp", "tank")
    event("water_tank_lid")


def water_tank_lid_remove():
    # Follow the flap arc, draw the lid off, then push it clear via the exposed clasp.
    hook(0.181, 0.531)
    for i in range(1, 7):
        mv([0.221 + i * 0.026, -0.2, 0.556 + i * 0.007], 0.4, q=tilt(-135 - i * 7))
    mv(t=1)
    mv([0.231, -0.19, 0.50], 1.3, 0.002, tilt(-140), [-0.2, 1.3, 0.9, -1.3, -0.7, -1.8])
    mv(t=0.35)
    mv([0.231, -0.19, 0.43], 0.75, q=tilt(-140))
    mv(t=0.35)
    for i in range(1, 6):
        o = mv([0.231 + 0.03 * i, -0.19, 0.43], 0.4, q=tilt(-140 - 7 * i))
        print(o["parts"]["water_tank"]["pose"][:3])


def orient(deg=-220, yaw=-0.115, roll=0):
    return np.roll(
        (
            R.from_euler("zx", [yaw, roll]) * R.from_quat(np.roll(tilt(deg), -1))
        ).as_quat(),
        1,
    ).tolist()


def ins(x, y=-0.29, z=0.419, q=None, t=0.4):
    mv([x, y, z], t, q=q or orient())
    o = mv(t=0.25)
    print(
        np.round(o["parts"]["end_cap"]["pose"], 5),
        np.round(o["parts"]["roller"]["pose"], 5),
    )


def align_axle():
    # Time the pinch for the free cap oscillation, then undo its initial pitch.
    global a
    a = "right"
    c.call("move", right=[0, 0.75, 1.25, -0.55, 0, 0], seconds=0.6)
    mv([-0.065, -0.29, 0.48], 1.4, 0.002, Y, [1.3, 2, 1.8, -1, 0, 1.3])
    mv(t=0.35)
    mv([-0.077, -0.29, 0.42], 0.75)
    mv(t=0.4)
    a = "left"
    mv([-0.406, -0.212, 0.49], 1.4, 0.032, X, [0.55, 1.2, 0.8, -1, 0, -1])
    mv(t=0.38)
    mv([-0.406, -0.211, 0.421], 0.85, q=X)
    mv(t=0.28)
    mv(g=0.004, t=0.55)
    mv([-0.406, -0.211, 0.485], 0.75, q=X)
    mv([-0.396, -0.291, 0.45], 1.35, q=tilt(-214))
    mv(t=0.5)
    mv([-0.387, -0.291, 0.423], 0.65, q=tilt(-214))
    mv(t=0.4)
    ins(-0.386)
    ins(-0.378)


def end_cap_install():
    global a
    align_axle()
    a = "right"
    for x in [-0.097, -0.111, -0.128]:
        ins(x, -0.29, 0.42, Y, 0.45)
    mv([-0.109, -0.29, 0.42], 0.35)
    a = "left"
    mv(g=0.033, t=0.4)
    mv([-0.438, -0.29, 0.45], 0.75, q=tilt(-202))
    mv(t=0.4)
    mv([-0.433, -0.28, 0.43], 1.45, 0.001, Y)
    mv(t=0.4)
    for x in [-0.402, -0.39, -0.38]:
        ins(x, -0.28, 0.43, Y, 0.45)
        event("end_cap", "latch")
        if c.call("observe")["parts"]["end_cap"]["mounted"]:
            return
    correct()


def correct():
    # Trim axial alignment with the left pad, then rotate the roller from its far end.
    global a
    for y in [-0.284, -0.289, -0.294]:
        ins(-0.38, y, 0.432, Y, 0.25)
        event("end_cap", "latch")
        if c.call("observe")["parts"]["end_cap"]["mounted"]:
            return
    a = "right"
    for deg in [-12, -24, -28]:
        q = np.roll(
            (
                R.from_euler("x", deg, degrees=True) * R.from_quat(np.roll(Y, -1))
            ).as_quat(),
            1,
        ).tolist()
        ins(-0.108, -0.29, 0.42, q, 0.32)
        event("end_cap", "latch")
        if c.call("observe")["parts"]["end_cap"]["mounted"]:
            return


def forward(deg):
    return np.roll(
        (R.from_euler("x", deg, degrees=True) * R.from_quat([1, 0, 0, 0])).as_quat(), 1
    ).tolist()


def water_tank_remove(y=-0.007, z=0.72, g=0.003, d=32):
    global a
    a = "right"
    mv([0.43, y - 0.03, 0.77], 1.65, g, forward(46), [-0.4, 1.7, 2, -1.6, 0, -1.95])
    mv(t=0.5)
    mv([0.43, y, z], 0.95, q=forward(d))
    mv(t=0.4)
    snap("slot", "tank")
    mv(t=0.5, g=-0.005)
    event("water_tank")
    for i in range(1, 6):
        mv([0.43, y, 0.72 + i * 0.04], 0.42, q=forward(d + i * 7))


def water_tank_install():
    global a
    a = "right"
    c.call("move", right=[0, 0.75, 1.25, -0.55, 0, 0], seconds=0.6)
    mv([0.1, -0.316, 0.60], 1.5, 0.011, X, [1.27, 1.4, 1.4, -1.6, 0, -0.3])
    mv(t=0.55)
    mv([0.1, -0.316, 0.566], 0.65, q=X)
    mv(t=0.35)
    mv(g=-0.005, t=0.6)
    snap("pinch", "tank")
    mv([0.1, -0.316, 0.63], 0.85, q=X)
    mv(t=0.4)
    for p, d in [
        ([0.11, -0.265, 0.7], 24),
        ([0.18, -0.18, 0.785], 43),
        ([0.3, -0.12, 0.86], 65),
        ([0.43, -0.016, 0.92], 74),
    ]:
        o = mv(p, 1.35, q=forward(d))
        if not any(
            contact["body1"] in ("water_tank_lid", "water_tank")
            for contact in o["robot_contacts"]
        ):
            break
        if o["parts"]["water_tank"]["pose"][2] < 0.41:
            break
    event("water_tank", "latch")


def edge(y=-0.294, z=0.427, d=-23):
    global a
    a = "right"
    c.call("move", right=[0, 0.75, 1.25, -0.55, 0, 0], seconds=0.6)
    q = forward(d)
    mv([0.294, y, 0.49], 1.5, 0.011, q, [0.1, 1.3, 0.65, -1.3, 0, -1.5])
    mv(t=0.45)
    mv([0.294, y, z], 0.85, q=q)
    mv(t=0.45)
    mv(g=-0.005, t=0.6)
    snap("lid_edge", "top")
    mv([0.294, y, 0.51], 0.85, q=q)
    o = mv(t=0.35)
    print(o["parts"]["water_tank_lid"])


def cross():
    edge(-0.293, 0.418, -21)
    for p, t, d in [
        ([0.289, -0.307, 0.655], 0.85, 12),
        ([0.225, -0.294, 0.67], 0.58, 20),
        ([0.105, -0.311, 0.655], 0.65, 24),
    ]:
        o = mv(p, t, q=forward(d))
        print("tank", o["parts"]["water_tank"]["pose"])
    o = mv(t=0.25)
    print(o["parts"]["water_tank_lid"])
    snap("cross", "top")


def seat(x=0.1, y=-0.316, z=0.58, d=8, yaw=0.19, pitch=0.09, t=0.65):
    global a
    a = "right"
    q = np.roll(
        (
            R.from_euler("ZYX", [yaw, pitch, np.deg2rad(d)]) * R.from_quat([1, 0, 0, 0])
        ).as_quat(),
        1,
    ).tolist()
    mv([x, y, z], t, q=q)
    o = mv(t=0.4)
    print(
        o["parts"]["water_tank_lid"], o["latches"], o["sites"]["target_water_tank_lid"]
    )


def water_tank_lid_install():
    cross()
    # Seat the lid from the clasp side, then center it on the rim.
    seat()
    seat(0.101, -0.322, 0.573, 5, 0.095, 0.16)
    seat(0.111, -0.324, 0.572, 4, 0.07, 0.19)
    seat(0.106, -0.318, 0.573, 4, 0.06, 0.19, 0.4)
    seat(0.101, -0.314, 0.575, 4, 0.075, 0.19, 0.4)
    snap("seated", "tank")
    event("water_tank_lid", "latch")


def main():
    global case, part, a
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", required=True, choices=c.call("info")["cases"])
    case = parser.parse_args().case
    part = case.rsplit("_", 1)[0]
    a = "right" if part.startswith("water") else "left"
    out.mkdir(exist_ok=True)
    policy = globals()[case]
    c.call("reset", case=case)
    try:
        policy()
        mv(t=1)
        snap(
            "final",
            "top" if part.startswith("water") or part == "end_cap" else "roller",
        )
    finally:
        result = c.call("finish")
        (out / (case + ".json")).write_text(json.dumps(result, indent=2))
        print(
            {
                k: result[k]
                for k in (
                    "case",
                    "episode",
                    "success",
                    "simulation_seconds",
                    "warnings",
                )
            }
        )


if __name__ == "__main__":
    main()
