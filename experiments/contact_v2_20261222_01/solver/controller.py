"""Dual YAM contact trials. Cartesian waypoints and jaw targets use mm."""

import numpy as np
from scipy.spatial.transform import Rotation as Rot
from yam_client import Client

c = Client()


def call(cmd, **kw):
    return c.call(cmd, **kw)


def obs():
    return call("observe")


X = [0, 1, 0, 0]
Y = [0, 0.70710678, -0.70710678, 0]
Z = [0, 0, 1, 0]
L = "left"
R = "right"


def ik(a, p, q=Y, seed=None):
    k = call(
        "ik",
        arm=a,
        position=list(np.array(p) / 1000),
        quaternion=q,
        **({"seed": seed} if seed else {}),
    )
    if k["position_error_m"] > 0.001:
        print(
            "IK residual (mm, radians)",
            p,
            round(k["position_error_m"] * 1000, 2),
            round(k["orientation_error_rad"], 3),
        )
    return k["joints"]


def go(left=None, r=None, g=None, h=None, t=0.4, q=X, b=X):
    """Command one or both arms, stretching duration for the joint speed limit.

    left/r are left/right TCPs, g/h jaw commands, q/b world wxyz orientations.
    Empty calls hold the last targets for t seconds of simulated time.
    """
    kw = {}
    for a, p, v, u in [(L, left, g, q), (R, r, h, b)]:
        if p is not None:
            kw[a] = ik(a, p, u, obs()["arms"][a]["command"])
        if v is not None:
            kw[a + "_gripper"] = v / 1000
    for a in (L, R):
        if a in kw:
            t = max(
                t,
                float(
                    np.max(abs(np.array(kw[a]) - obs()["arms"][a]["command"])) / 1.48
                    + 0.003
                ),
            )
    call("move", seconds=t, **kw)
    log()


def log():
    o = obs()
    n = o["case"].rsplit("_", 1)[0]
    print(
        round(o["time"], 2),
        *[
            np.round(np.array(d["tcp_position"] + [d["gripper"]]) * 1000, 1).tolist()
            for d in o["arms"].values()
        ],
        np.round(np.array(o["parts"][n]["pose"]) * 1000, 1),
        set((d["body1"], d["body2"]) for d in o["robot_contacts"]),
        o["quality_failures"],
        flush=True,
    )


def rot(axis, deg, q=X):
    return np.roll(
        (
            Rot.from_euler(axis, deg, degrees=True) * Rot.from_quat(np.roll(q, -1))
        ).as_quat(),
        1,
    ).tolist()


def scraper_install():
    # Approach inside the gap between chassis and loose roller, then lower onto both guides.
    go([-182, -245, 490], g=10, q=Z)
    go()
    go([-182, -245, 449], q=Z)
    go()
    go([-182, -245, 409], q=Z, t=0.6)
    go()
    go(g=-5)
    go()
    go([-182, -245, 476], q=Z, t=0.7)
    go()
    go([-190, -205, 542], q=Z, t=0.65)
    go([-232, -81, 524], q=Z, t=1)
    go()
    go([-232, -81, 485], q=Z)
    go(g=16)
    go(t=0.75)


def scraper_remove():
    # Follow the moving tab with the left pads as the angled right grasp lifts the rail.
    B = rot("y", 55)
    go([-367, -83, 551], [-303, -83, 535], 0, 11, b=B)
    go()
    go([-367, -83, 496], [-303, -83, 490], b=B, t=0.7)
    go()
    go([-367, -83, 491], [-303, -83, 482], b=B)
    go()
    go(h=-5)
    go()
    go(r=[-303, -83, 525], b=B, t=0.32)
    go([-367, -83, 504], [-303, -83, 541], b=rot("y", 61), t=0.35)
    go([-367, -83, 595], [-303, -83, 560], b=rot("y", 65))
    go(t=0.9)


def roller_remove():
    # Load the grasp before completing the button stroke. Lift, withdraw axially, then bring the roller closer.
    B = rot("y", 37)
    go([-406, -115, 555], [-245, -121, 550], 0, 21, b=B)
    go()
    go([-406, -115, 478], [-245, -121, 456], b=B, t=0.8)
    go()
    go(h=-5)
    go()
    go([-403, -115, 473])
    go(r=[-245, -118, 517], b=B, t=0.5)
    go()
    go([-396, -115, 470])
    go(r=[-252, -118, 535], b=rot("y", 44))
    go()
    go([-470, -115, 560], [-280, -115, 533], b=rot("y", 48), t=0.55)
    go(r=[-211, -135, 614], b=rot("y", 57), t=0.84)
    go(t=0.77)


def roller_install():
    # Carry near the balance point and lower the drive end first. Allow spin to settle after release.
    go([-235, -290, 492], g=27, q=Z)
    go()
    go([-235, -290, 423], q=Z, t=0.8)
    go()
    go(g=-5)
    go()
    go([-235, -290, 510], q=Z, t=0.75)
    go()
    go([-258, -193, 540], q=Z, t=0.75)
    go([-270, -112, 511], q=Z, t=0.75)
    go()
    go([-270, -110.5, 477], q=Z, t=0.6)
    go()
    go([-270, -111, 470], q=Z, t=0.48)
    go()
    go(g=26, t=0.8)
    go([-270, -110.5, 551], q=Z, t=0.6)
    for _ in range(7):
        go(t=0.65)
        if obs()["success"]:
            break


def end_cap_remove():
    # Shift the roller clear of the arm base and remeasure the cap before opposing axial pulls.
    go([-407, -260, 510], [-129, -290, 524], 27, 29, t=1.4)
    go()
    go(r=[-129, -290, 426], t=0.85)
    go()
    go(h=-5, t=0.5)
    go()
    go(r=[-164, -254, 426], t=0.7)
    go()
    x, y, _ = np.array(obs()["parts"]["end_cap"]["pose"][:3]) * 1000
    x -= 5
    go([x, y, 423], t=0.9)
    go()
    go(g=-5, t=0.5)
    go()
    for d in [7, 14, 22, 28, 35, 42, 50]:
        go([x - d * 0.65, y, 420], [-164 + d * 1.25, -254, 428], t=0.25)
    go(t=0.9)


def pull_clasp(deg=35, z=533, x=177):
    B = rot("y", deg)
    go(r=[235, -200, 602], b=B, h=29)
    go()
    go(r=[x, -200, z], b=B, t=0.8)
    go()
    go(h=-5, t=0.6)
    go(t=0.2)
    for xx, zz in [(195, z + 3), (211, z + 11), (225, z + 24)]:
        go(r=[xx, -200, zz], b=B, t=0.2)
        print(obs()["latches"])


def water_tank_lid_remove():
    # Keep the clasp pinched during the lift and check stability as the lid swings.
    pull_clasp()
    go(r=[225, -200, 642], b=rot("y", 35), t=0.64)
    for x, z, a in [(170, 715, 55), (110, 792, 72), (65, 886, 87)]:
        go(r=[x, -185, z], b=rot("y", a), t=0.53)
    for i in range(12):
        go(t=0.1)
        if obs()["success"] or obs()["quality_failures"]:
            break


def water_tank_remove():
    # Reach into the front lid recess and attempt to lift the loaded assembly.
    go(r=[410, -76, 797], b=rot("x", 60, Z), h=11, t=1.35)
    go()
    go(r=[430, -25, 751], b=rot("x", 42, Z), t=0.7)
    go()
    go(r=[430, -16, 712], b=rot("x", 36, Z), t=0.6)
    go()
    go(h=-5)
    go()
    go(r=[430, -16, 768], b=rot("x", 48, Z), t=0.62)
    go(r=[430, -16, 915], b=rot("x", 78, Z), t=1.2)
    go(t=0.86)


def water_tank_lid_install():
    # Attempt transfer by the projecting clasp. Stop if the lid drops.
    B = rot("y", 21, Z)
    go(r=[300, -180, 712], b=rot("x", 46, Z))
    go()
    go(r=[412, -180, 540], h=30, b=B)
    go()
    go(r=[382, -178, 417], b=B, t=1)
    go()
    go(h=-5)
    go()
    go(r=[414, -180, 425], b=B, t=0.55)
    go()
    go(r=[432, -180, 535], b=B, t=0.75)
    go(r=[315, -185, 705], b=rot("x", 44, Z), t=1)
    if obs()["quality_failures"]:
        return
    go(r=[180, -200, 725], b=rot("x", 49, Z), t=0.85)
    go()
    go(r=[180, -200, 547], b=X, t=1)
    go(h=32)
    go(t=0.85)


def water_tank_install():
    # Squeeze opposite sides and attempt a lift. Ease off if the tank stays low.
    A = rot("y", -40, Z)
    B = rot("y", 40)
    go([-27, -240, 609], [226, -240, 609], 0, 0, q=A, b=B)
    go()
    go([-4, -240, 487], [204, -240, 487], q=A, b=B, t=0.85)
    go()
    go([48, -240, 500], [152, -240, 500], q=A, b=B, t=0.58)
    go()
    go([48, -240, 575], [152, -240, 575], q=A, b=B, t=0.65)
    go()
    for z in [605, 648]:
        go([86, -220, z], [114, -220, z], q=A, b=B, t=0.55)
        go()
    if obs()["parts"]["water_tank"]["pose"][2] < 0.5:
        go([48, -240, 505], [152, -240, 505], q=A, b=B, t=1)
        go([-4, -240, 500], [204, -240, 500], q=A, b=B, t=0.7)
        go(t=0.75)


def end_cap_install():
    # Pinch the rim, yaw the axle into line, then switch to a closed gripper for the final push.
    A = rot("y", 0)
    go([-425, -215, 514], [-129, -290, 524], 23, 29, t=1.4, q=A)
    go()
    go([-402, -218, 422], [-129, -290, 426], q=A, t=0.95)
    go()
    go(g=-5, h=-5, t=0.5)
    go()
    go([-391, -250, 457], [-129, -247, 426], q=rot("y", 0), t=0.63)
    go()
    go([-393, -247, 440], q=Y, t=1.25)
    go()
    for x in [-378, -371, -363]:
        go([x, -244, 437], q=Y, t=0.4)
        go(t=0.22)
    go(g=6, t=0.4)
    go()
    go([-369, -244, 469], q=Y, t=0.6)
    go([-396, -247, 474], g=0)
    go([-393, -247, 420])
    go()
    go([-376, -248, 419], [-139, -251, 426], t=1.35)
    go()
    go([-408, -247, 427], h=32, t=0.85)
    go(t=0.85)
    print(obs()["parts"]["end_cap"], obs()["connections"]["end_cap"])


ROUTINES = {
    fn.__name__: fn
    for fn in [
        roller_remove,
        roller_install,
        end_cap_remove,
        end_cap_install,
        scraper_remove,
        scraper_install,
        water_tank_remove,
        water_tank_install,
        water_tank_lid_remove,
        water_tank_lid_install,
    ]
}


def run(case):
    call("reset", case=case)
    try:
        log()
        ROUTINES[case]()
    finally:
        result = call("finish")
        print(
            "RESULT",
            case,
            result["episode"],
            result["success"],
            result["final"]["quality_failures"],
            flush=True,
        )
    return result


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--case", required=True, choices=ROUTINES)
    run(parser.parse_args().case)
