"""Video-informed bottom-service vacuum + removable station water tank.

Only visible layout/action structure is taken from the references. Hidden
geometry, dimensions, couplings, material properties and latches are proxies.
"""
from __future__ import annotations

import math
import cadquery as cq

from .build import (OUT as GENERIC_OUT, Part, box, cylinder, proxy,
                    create_manifest_and_cad, write_mjcf)

OUT = GENERIC_OUT.parent / "maintenance_vacuum"
ROBOT_X, ROBOT_Y = -250, -50


def deck_collisions(radius, z, height, holes):
    """10-mm strip decomposition of a circular plate with rectangular openings."""
    rows = {}
    for y in range(-165, 166, 10):
        runs = []
        for x in range(-165, 166, 10):
            if math.hypot(abs(x)+5, abs(y)+5) > radius:
                continue
            if any(abs(x-hx) < hw/2+5 and abs(y-hy) < hd/2+5 for hx,hy,hw,hd in holes):
                continue
            if runs and x == runs[-1][1]+10:
                runs[-1] = (runs[-1][0],x)
            else:
                runs.append((x,x))
        for run in runs:
            rows.setdefault(run,[]).append(y)
    geoms=[]
    for (x0,x1),ys in rows.items():
        bands=[]
        for y in ys:
            if bands and y == bands[-1][1]+10:
                bands[-1]=(bands[-1][0],y)
            else:
                bands.append((y,y))
        for y0,y1 in bands:
            geoms.append(proxy("box",((x1-x0+10)/2,(y1-y0+10)/2,height/2),
                               ((x0+x1)/2,(y0+y1)/2,z+height/2)))
    return geoms


def make_parts():
    chassis = Part("chassis", "倒置扫地机器人 / inverted vacuum fixture",
                   (ROBOT_X, ROBOT_Y, 0), 3.8, (0,0,0), fixed=True)
    outer = cylinder(175,70).edges().fillet(2)
    holes = [(0,-65,284,48), (0,45,190,38), (-125,15,34,68), (125,15,34,68), (-146,-65,12,18)]
    for x,y,w,d in holes:
        outer = outer.cut(box(w,d,35,(x,y,40),2))
    chassis.add("housing", outer, "dark")
    chassis.add("rim", cylinder(175.5,7,(0,0,7)).cut(cylinder(172,9,(0,0,6))), "shell")
    chassis.collision = [proxy("cylinder", (175,20),(0,0,20)),
                         *deck_collisions(174,40,30,holes)]
    # Open trough: floor + sidewalls, never a solid convex mesh covering the slot.
    trough = box(284,48,5,(0,-65,40),2)
    chassis.add("roller_trough",trough,"shell")
    chassis.collision.append(proxy("box",(142,24,2.5),(0,-65,42.5)))
    for x in (-142,142):
        chassis.add(f"trough_end_{x}",box(3,48,21,(x,-65,46),1),"shell")
        chassis.collision.append(proxy("box",(1.5,24,10.5),(x,-65,56.5)))
    # Fixed context geometry: locomotion and main-brush replacement are not tasks here.
    for x in (-125,125):
        chassis.add(f"wheel_{x}",cylinder(32,25,(x-12.5,15,60),"x"),"rubber")
        chassis.collision.append(proxy("cylinder",(32,12.5),(x,15,60),(0,math.pi/2,0)))
        for i in range(18):
            a=i*2*math.pi/18
            tread=box(26,5,3,(0,0,-1.5)).rotate((0,0,0),(1,0,0),a*180/math.pi)
            tread=tread.translate((x,15-32*math.sin(a),60+32*math.cos(a)))
            chassis.add(f"tread_{x}_{i}",tread,"metal")
    chassis.add("main_brush",cylinder(12,180,(-90,45,66),"x"),"blue")
    chassis.collision.append(proxy("cylinder",(12,90),(0,45,66),(0,math.pi/2,0)))
    caster=cq.Workplane("XY").sphere(12).translate((0,132,72))
    chassis.add("caster",caster,"rubber")
    chassis.add("side_brush_hub",cylinder(13,6,(-102,102,70)),"blue")
    for i,a in enumerate((-25,40)):
        arm=box(5,45,2,(0,22,0),1).rotate((0,0,0),(0,0,1),a).translate((-102,102,72))
        chassis.add(f"side_brush_arm_{i}",arm,"rubber")
    for x in (-90,90):
        chassis.add(f"scraper_mount_{x}",box(12,14,3,(x,-33,70),1),"metal")
        chassis.collision.append(proxy("box",(6,7,1.5),(x,-33,71.5)))

    roller=Part("roller", "滚筒拖布 / hollow mop roller",
                (ROBOT_X,ROBOT_Y-65,66),.24,(0,0,18),80)
    sleeve=cylinder(20,260,(-130,0,0),"x").cut(cylinder(6.3,264,(-132,0,0),"x"))
    roller.add("sleeve",sleeve,"mop")
    # Painted-style blue bands; rigid geometry stands in for the textile pile.
    for i,x in enumerate((-110,-55,0,55,110)):
        ring=cylinder(20.2,4,(x-2,0,0),"x").cut(cylinder(19.5,6,(x-3,0,0),"x"))
        roller.add(f"band_{i}",ring,"blue")
    for i in range(32):
        a=i*2*math.pi/32
        roller.collision.append(proxy("box",(130,13.3*math.tan(math.pi/32),6.5),
                                      (0,13.3*math.cos(a),13.3*math.sin(a)),(a-math.pi/2,0,0)))

    cap=Part("end_cap", "滚筒端盖与轴 / end cap and axle",
             (ROBOT_X-139,ROBOT_Y-65,66),.035,(3,0,13),35)
    cap.add("cap",cylinder(19.5,7,axis="x"),"shell")
    cap.add("axle",cylinder(5.3,20,(7,0,0),"x"),"metal")
    cap.add("blue_tab",box(8,10,4,(3,0,15),1),"blue")
    cap.collision=[proxy("cylinder",(19.5,3.5),(3.5,0,0),(0,math.pi/2,0)),
                   proxy("cylinder",(5.3,10),(17,0,0),(0,math.pi/2,0)),
                   proxy("box",(4,5,2),(3,0,17))]

    scraper=Part("scraper", "刮条 / scraper strip",
                 (ROBOT_X,ROBOT_Y-33,73),.06,(-117,0,7),30)
    scraper.add("rail",box(270,8,9,radius=1),"shell")
    scraper.add("blade",box(260,2,5,(0,-4,0)),"rubber")
    scraper.add("release_tab",box(16,12,3,(-117,0,9),1),"blue")
    scraper.collision=[proxy("box",(135,4,4.5),(0,0,4.5)),
                       proxy("box",(130,1,2.5),(0,-4,2.5)),
                       proxy("box",(8,6,1.5),(-117,0,10.5))]

    station=Part("station", "基站 / fixed station",(350,100,0),7.9,(0,0,0),fixed=True)
    body=box(338,270,320,radius=12)
    body=body.cut(box(314,246,184,(0,0,145),5))
    body=body.cut(box(292,220,116,(0,-50,12),8))
    station.add("housing",body,"frame")
    station.add("divider",box(6,246,175,(0,0,145),1),"frame")
    # A fixed other tank supplies context; only the right-hand tank is removable.
    station.add("other_tank",box(145,235,165,(-80,0,145),6),"shell")
    station.add("other_lid",box(149,241,12,(-80,0,310),5),"dark")
    station.collision=[proxy("box",(169,135,6),(0,0,6)),
                       proxy("box",(6,123,154),(-163,0,166)),
                       proxy("box",(6,123,154),(163,0,166)),
                       proxy("box",(157,6,154),(0,129,166)),
                       proxy("box",(157,6,87.5),(0,-129,232.5)),
                       proxy("box",(157,123,8.5),(0,0,136.5)),
                       proxy("box",(3,123,87.5),(0,0,232.5)),
                       proxy("box",(72.5,117.5,82.5),(-80,0,227.5))]
    # Side rails reduce the insertion clearance near the tank base.
    for x in (5,155):
        station.add(f"tank_guide_{x}",box(2,210,35,(x,0,145)),"metal")
        station.collision.append(proxy("box",(1,105,17.5),(x,0,162.5)))

    tank=Part("water_tank", "可提取水箱 / removable water tank",(430,100,145),.62,
              (0,-116,171),185)
    tank_body=box(145,235,165,radius=6).cut(box(137,227,163,(0,0,4),3))
    tank.add("reservoir",tank_body,"shell")
    tank.collision=[proxy("box",(72.5,117.5,2),(0,0,2)),
                    proxy("box",(2,117.5,80.5),(-70.5,0,84.5)),
                    proxy("box",(2,117.5,80.5),(70.5,0,84.5)),
                    proxy("box",(68.5,2,80.5),(0,-115.5,84.5)),
                    proxy("box",(68.5,2,80.5),(0,115.5,84.5))]
    lid=Part("water_tank_lid","水箱盖 / removable tank lid",(430,100,310),.125,
             (0,-116,6),75)
    lid.add("lid_with_finger_recess",box(149,241,12,radius=5).cut(box(50,20,14,(0,-101,-1),2)),"dark")
    lid.add("water_mark",cylinder(7,.6,(0,30,12)),"blue")
    lid.collision=[proxy("box",(74.5,105.75,6),(0,14.75,6)),
                   proxy("box",(74.5,4.75,6),(0,-115.75,6)),
                   proxy("box",(24.75,10,6),(-49.75,-101,6)),
                   proxy("box",(24.75,10,6),(49.75,-101,6))]
    return [chassis,roller,cap,scraper,station,tank,lid]


def main():
    parts=make_parts()
    overrides={
        "roller": {"remove_after":[], "install_after":["end_cap","scraper"],
                   "install_requires_removed":[], "tray_pose_world":[-.32,-.38,.422,1,0,0,0],
                   "gripper_closing_axis_local":[0,1,0],
                   "release_buttons":[{"joint":"roller_release_button","minimum_travel_m":.002}]},
        "end_cap": {"mount_parent":"roller", "remove_after":["roller"], "install_after":[],
                    "install_requires_removed":["roller"], "tray_pose_world":[-.61,-.38,.421,1,0,0,0],
                    "extraction_axis_chassis":[-1,0,0], "gripper_closing_axis_local":[0,1,0],
                    "release_mechanism":"pinch event proxy; cap flexure not simulated"},
        "scraper": {"remove_after":["roller"], "install_after":[],
                    "install_requires_removed":["roller"], "tray_pose_world":[-.30,-.47,.402,1,0,0,0],
                    "gripper_closing_axis_local":[0,1,0]},
        "water_tank": {"mount_parent":"station", "remove_after":[], "install_after":[],
                       "install_requires_removed":[], "tray_pose_world":[.43,-.36,.402,1,0,0,0],
                       "gripper_closing_axis_local":[0,1,0],
                       "release_mechanism":"seating weld proxy; footage shows upward extraction, no button"},
        "water_tank_lid": {"mount_parent":"water_tank", "remove_after":[], "install_after":[],
                           "install_requires_removed":[], "tray_pose_world":[.10,-.38,.455,1,0,0,0],
                           "bounds_local_m":[[-.0745,-.1205,-.05],[.125,.1205,.0126]],
                           "release_latches":[{"joint":"tank_lid_latch","minimum_angle_rad":.70}],
                           "close_latches":[{"joint":"tank_lid_latch","maximum_angle_rad":.10}],
                           "release_mechanism":"Open the lid-to-reservoir flap before lifting the lid; rigid hinge proxy for an unmeasured compliant clip"},
    }
    meta=create_manifest_and_cad(parts,OUT,metadata={
        "name":"Video-informed vacuum maintenance",
        "design":"Original approximate model informed by two user videos, not manufacturer CAD",
        "frame":"Service frame: robot already inverted; +Z points out of underside. Station remains upright.",
        "reference_videos":[
            {"file":"CleanShot 2026-12-21 at 10.19.30 PM.mp4", "duration_s":57.325,
             "visible_title":"科沃斯T90SPRO 滚筒拆解方法", "timing":"recording time; embedded player is seeked",
             "events":[{"time_s":[22,26],"event":"press blue latch, lift roller"},
                       {"time_s":[28,33.4],"event":"pinch and pull end cap axially"},
                       {"time_s":[44,50],"event":"lift long scraper strip"}]},
            {"file":"800decc58b0bffc5dd5e385f5690b409.mp4", "duration_s":6.233333,
             "events":[{"time_s":[1.3,2.7],"event":"grip front recess of right-hand tank"},
                       {"time_s":[3.3,6],"event":"lift tank clear of station"}],
             "model_identity":"not established from the clip"}],
        "buttons":[{"name":"roller_release_button","parent":"chassis",
                    "pos_local":[-.146,-.065,.073], "travel_m":.004}],
        "latches":[{"name":"tank_lid_latch","parent":"water_tank_lid",
                    "pos_local":[.074,0,-.0005],"axis":[0,-1,0],"range_rad":[0,1.4],
                    "mass_kg":.005,"stiffness_nm_rad":.01,"damping_nms_rad":.001,
                    "closed_angle_rad":.10,"release_angle_rad":.70,
                    "collision":[proxy("box",(1.65,21.5,15.75),(1.15,0,-13.25)),
                                 proxy("box",(1.65,21.5,4.75),(1.15,0,-41.75)),
                                 proxy("box",(1.65,4.25,3.25),(1.15,-17.25,-33.5)),
                                 proxy("box",(1.65,4.25,3.25),(1.15,17.25,-33.5))]}],
        "assumptions":["All dimensions and inertias are design estimates, not measurements.",
                       "Robot inversion is a prepared fixture state, not a solved flip task.",
                       "Latch button is a spring slider; cap clip and scraper clip are event abstractions.",
                       "Tank, lid and clip masses total the previous 0.75 kg empty-tank proxy; visual water adds no fluid mass.",
                       "User photo confirms a lid-to-reservoir clip. Hinge axis, angle thresholds and spring constants are illustrative; no elastic snap-through is simulated.",
                       "Mount constraints are software-controlled soft welds."]
    },part_overrides=overrides)
    write_mjcf(meta,OUT)
    from .materials import build_appearance
    build_appearance(OUT)
    print(f"Built reference maintenance scene: {OUT}")


if __name__ == "__main__":
    main()
