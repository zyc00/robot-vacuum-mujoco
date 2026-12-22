"""Reference-task illustrations rendered from the actual MuJoCo scene."""
import os
os.environ.setdefault("MUJOCO_GL","egl")

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from .task import ASSET_DIR, VacuumTask
from .preview import render, font


def main():
    task=VacuumTask(ASSET_DIR.parent / "maintenance_vacuum")
    out=task.asset_dir / "preview"
    with mujoco.Renderer(task.model,height=850,width=1000) as renderer:
        task.reset()
        robot=render(task,renderer,lookat=(-.25,-.05,.465),distance=.65,elevation=-65,azimuth=90)
        robot.save(out/"robot_underside.png")
        # Capture target before moving it; mounted cap follows the roller.
        goal=task.target_pose("roller")
        lifted=goal.copy();lifted[2]+=.16
        task.set_pose_for_preview("roller",lifted)
        cap=task.pose("end_cap");cap[0]-=.065
        task.set_pose_for_preview("end_cap",cap)
        scraper=task.target_pose("scraper");scraper[2]+=.08;scraper[1]+=.04
        task.set_pose_for_preview("scraper",scraper)
        exploded=render(task,renderer,lookat=(-.27,-.06,.55),distance=.92,elevation=-37,azimuth=105)
        exploded.save(out/"roller_exploded.png")
        task.reset()
        station=render(task,renderer,lookat=(.35,.10,.58),distance=.92,elevation=-33,azimuth=75)
        station.save(out/"station.png")
        tank=task.target_pose("water_tank");tank[2]+=.22
        task.set_pose_for_preview("water_tank",tank)
        removed=render(task,renderer,lookat=(.36,.10,.68),distance=1.15,elevation=-30,azimuth=75)
        removed.save(out/"tank_extracted.png")
    sheet=Image.new("RGB",(1800,1250),"#0d1822")
    d=ImageDraw.Draw(sheet)
    d.text((40,25),"VACUUM MAINTENANCE / VIDEO-INFORMED MODEL",font=font(31,True),fill="#edf4f5")
    d.text((40,75),"Two independent tasks: roller service and station tank extraction",font=font(21),fill="#9bbccc")
    panels=[(robot,"01  INVERTED ROBOT", "Spring-loaded blue release button"),
            (exploded,"02  ROLLER / END CAP / SCRAPER", "Lift roller, pull cap along axle, lift scraper"),
            (station,"03  STATION + WATER TANK", "Open well with real collision walls"),
            (removed,"04  TANK EXTRACTED", "Finger recess and vertical insertion path")]
    for i,(img,title,desc) in enumerate(panels):
        x=30+(i%2)*885;y=125+(i//2)*490
        d.text((x+10,y),title,font=font(22,True),fill="#f0b95e")
        sheet.paste(img.resize((855,390),Image.Resampling.LANCZOS),(x,y+40))
        d.text((x+10,y+443),desc,font=font(18),fill="#b3cbd5")
    d.text((40,1135),"MJCF + STEP + GLB | Free rigid parts | Contact geometry | Grasp/press sites | Assembly-state checks",
           font=font(19),fill="#69c5d1")
    d.text((40,1180),"Approximate dimensions and hidden mechanisms. Illustrations are kinematic, not robot-control rollouts.",
           font=font(18),fill="#9ab0bb")
    sheet.save(out/"overview.png")
    # Animation uses explicitly staged geometry; no policy success is implied.
    frames=[]
    with mujoco.Renderer(task.model,height=650,width=900) as renderer:
        for i in range(100):
            t=i/99
            task.reset()
            if t<.58:
                phase=np.clip(t/.58,0,1)
                q=int(task.model.joint("roller_release_button").qposadr[0])
                task.data.qpos[q]=min(phase/.1,1)*.003 if phase<.3 else 0
                lift=np.clip((phase-.15)/.3,0,1)*.14
                pose=task.target_pose("roller");pose[2]+=lift
                task.set_pose_for_preview("roller",pose)
                cap=task.pose("end_cap");cap[0]-=np.clip((phase-.45)/.25,0,1)*.065
                task.set_pose_for_preview("end_cap",cap)
                scraper=task.target_pose("scraper");scraper[2]+=np.clip((phase-.7)/.3,0,1)*.08
                task.set_pose_for_preview("scraper",scraper)
                img=render(task,renderer,lookat=(-.27,-.05,.53),distance=.95,elevation=-40,azimuth=105)
                label="Roller service: release / lift / pull cap / remove scraper"
            else:
                phase=(t-.58)/.42
                pose=task.target_pose("water_tank");pose[2]+=.24*min(phase*1.2,1)
                task.set_pose_for_preview("water_tank",pose)
                img=render(task,renderer,lookat=(.35,.10,.69),distance=1.2,elevation=-30,azimuth=75)
                label="Water tank: grip recess / lift from well"
            draw=ImageDraw.Draw(img)
            draw.rectangle((0,0,900,62),fill="#0d1822")
            draw.text((20,9),label,font=font(20,True),fill="#e6f0f4")
            draw.text((20,36),"Kinematic illustration | no robot controller",font=font(14),fill="#91b6c7")
            frames.append(img)
    frames[0].save(out/"maintenance.gif",save_all=True,append_images=frames[1:],duration=65,loop=0,optimize=False)
    print(f"Previews: {out}")


if __name__ == "__main__":
    main()
