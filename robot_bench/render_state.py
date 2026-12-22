"""Export body poses from the real MuJoCo scene for an external renderer."""
import argparse
import json
from pathlib import Path

import mujoco

from .task import ASSET_DIR, VacuumTask


def snapshot(task, label="simulation"):
    return {"units":"m", "quaternion_order":"wxyz", "time":task.data.time,
            "label":label, "bodies":{
                mujoco.mj_id2name(task.model,mujoco.mjtObj.mjOBJ_BODY,i): {
                    "position":task.data.xpos[i].tolist(),
                    "quaternion":task.data.xquat[i].tolist()}
                for i in range(1,task.model.nbody)}}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',choices=['assembled','disassembled'],default='assembled')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    task=VacuumTask(ASSET_DIR.parent/'maintenance_vacuum')
    task.reset(args.mode)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(snapshot(task,label='reset: '+args.mode),indent=2)+'\n')
    print(args.output)


if __name__=='__main__': main()
