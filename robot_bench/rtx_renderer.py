"""Live Omniverse RTX rendering of authoritative MuJoCo body transforms."""
from pathlib import Path
import os

import numpy as np

from robot_bench.rtx_scene import build_scene, camera_matrix, matrix


class RTXRenderer:
    def __init__(self, task, directory, width=1280, height=720):
        os.environ.setdefault('NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED', '1')
        import ovrtx
        import ovstage
        self.ovrtx, self.ovstage = ovrtx, ovstage
        self.task = task
        directory = Path(directory).resolve()
        directory.mkdir(parents=True, exist_ok=True)
        self.mapping = build_scene(task, directory / 'dual_yam.usda', width, height)
        self.renderer = ovrtx.Renderer(ovrtx.RendererConfig(log_file_path=str(directory / 'renderer.log')))
        self.stage = ovstage.Stage('robot-bench.dual-yam')
        self.renderer.attach_ovstage(self.stage)
        self.ordinal = 1
        ovstage.population.open_usd(self.stage, str(directory / 'dual_yam.usda'), ordinal=self.ordinal)
        self.stage.advance_write_floor(self.ordinal, ovstage.Scope.ALL).wait()
        self.paths = ovstage.PathDictionary(self.stage)
        self.path_list = self.paths.create_path_list_from_strings([*self.mapping.values(), '/World/Camera'])
        self.query = self.stage.query_from_path_list(self.path_list)
        self.xform_token = self.paths.intern_token('omni:xform')
        self.transforms = np.repeat(np.eye(4)[None], len(self.mapping) + 1, axis=0)
        self.camera = camera_matrix()

    def set_view(self, view='overview'):
        views = {'overview': ((1.35, -1.65, 1.6), (0, 0, .58)),
                 'front': ((0, -2., 1.25), (0, 0, .58)),
                 'top': ((0, -.001, 2.1), (0, 0, .4)),
                 'roller': ((-.15, -.90, 1.0), (-.25, -.10, .48)),
                 'tank': ((1., -.70, 1.2), (.3, .04, .62))}
        if view not in views:
            raise ValueError('Unknown camera')
        self.camera = camera_matrix(*views[view])

    def render(self, dt=1/30):
        for i, name in enumerate(self.mapping):
            body = self.task.data.body(name)
            self.transforms[i] = matrix(body.xpos, body.xmat)
        self.transforms[-1] = self.camera
        self.ordinal += 1
        self.stage.write_attribute(self.query, self.xform_token, ordinal=self.ordinal,
                                   tensors=self.transforms, is_array=False).wait()
        self.stage.advance_write_floor(self.ordinal, self.ovstage.Scope.ALL).wait()
        products = self.renderer.step(render_products={'/Render/Camera'}, delta_time=dt, ordinal=self.ordinal)
        for product in products.values():
            for frame in product.frames:
                mapped = frame.render_vars['/Render/Camera/LdrColor'].map(device=self.ovrtx.Device.CPU)
                view = np.from_dlpack(mapped)
                pixels = view.copy()
                del view
                mapped.unmap()
                return pixels
        raise RuntimeError('Renderer returned no camera frame')

    def close(self):
        self.renderer.detach_ovstage()
        self.stage.destroy()
        self.renderer.destroy()
