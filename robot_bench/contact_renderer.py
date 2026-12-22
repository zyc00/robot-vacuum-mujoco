"""RTX bridge for v2's added scraper-button degree of freedom."""
from pathlib import Path
import os

import numpy as np
from pxr import Usd

from robot_bench.rtx_renderer import RTXRenderer
from robot_bench.rtx_scene import build_scene, camera_matrix, matrix, set_transform


class ContactRTXRenderer(RTXRenderer):
    def __init__(self,task,directory,width=1280,height=720):
        os.environ.setdefault('NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED','1')
        import ovrtx
        import ovstage
        self.ovrtx,self.ovstage=ovrtx,ovstage
        self.task=task
        directory=Path(directory).resolve();directory.mkdir(parents=True,exist_ok=True)
        scene_path=directory/'dual_yam_contact.usda'
        self.mapping=build_scene(task,scene_path,width,height)
        stage=Usd.Stage.Open(str(scene_path))
        path='/World/Vacuum/scraper/scraper__release_tab'
        body=task.data.body('scraper_release_button')
        set_transform(stage.GetPrimAtPath(path),matrix(body.xpos,body.xmat),reset=True)
        self.mapping['scraper_release_button']=path
        stage.GetRootLayer().Save()
        self.renderer=ovrtx.Renderer(ovrtx.RendererConfig(log_file_path=str(directory/'renderer.log')))
        self.stage=ovstage.Stage('robot-bench.contact-v2')
        self.renderer.attach_ovstage(self.stage)
        self.ordinal=1
        ovstage.population.open_usd(self.stage,str(scene_path),ordinal=self.ordinal)
        self.stage.advance_write_floor(self.ordinal,ovstage.Scope.ALL).wait()
        self.paths=ovstage.PathDictionary(self.stage)
        self.path_list=self.paths.create_path_list_from_strings([*self.mapping.values(),'/World/Camera'])
        self.query=self.stage.query_from_path_list(self.path_list)
        self.xform_token=self.paths.intern_token('omni:xform')
        self.transforms=np.repeat(np.eye(4)[None],len(self.mapping)+1,axis=0)
        self.camera=camera_matrix()
