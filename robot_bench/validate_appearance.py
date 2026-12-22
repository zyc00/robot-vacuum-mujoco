"""Check portable material exports without requiring an RTX installation."""
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image
from pxr import Usd,UsdGeom,UsdShade

from .materials import ASSET


def main():
    out=ASSET/'appearance'
    spec=json.loads((out/'materials.json').read_text())
    textures=[]
    for name,material in spec['materials'].items():
        for kind,path in material['maps'].items():
            with Image.open(out/path) as image:
                image.load()
                assert min(image.size)>=512,(name,kind)
                if kind=='normal':
                    values=np.asarray(image,dtype=float)/255*2-1
                    assert np.all(np.isfinite(values))
                    assert np.max(abs(np.linalg.norm(values,axis=-1)-1))<.015
            textures.append(path)
    model=mujoco.MjModel.from_xml_path(str(ASSET/'mjcf'/'scene.xml'))
    assert model.ntex==len(spec['materials'])
    stages=[]
    for name in ['vacuum_materials.usdc','studio.usdc','studio_rtx.usda']:
        path=out/name;stage=Usd.Stage.Open(str(path));assert stage
        assert UsdGeom.GetStageMetersPerUnit(stage)==1
        assert UsdGeom.GetStageUpAxis(stage)=='Z'
        assert stage.GetDefaultPrim()
        meshes=[];materials=[];assets=[]
        for prim in stage.Traverse():
            if prim.IsA(UsdGeom.Mesh):
                mesh=UsdGeom.Mesh(prim)
                assert UsdGeom.PrimvarsAPI(prim).GetPrimvar('UVMap').HasValue(),prim.GetPath()
                material=UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
                assert material,prim.GetPath()
                meshes.append(str(prim.GetPath()))
            if prim.IsA(UsdShade.Material):materials.append(str(prim.GetPath()))
            for attr in prim.GetAttributes():
                if str(attr.GetTypeName())=='asset':
                    asset=attr.Get()
                    if asset and asset.path:
                        assert not Path(asset.path).is_absolute(),asset.path
                        assert Path(asset.resolvedPath).is_file(),asset.path
                        assets.append(asset.path)
        assert len(meshes)>=68
        if name=='vacuum_materials.usdc':
            cache=UsdGeom.XformCache()
            for body in ['chassis','roller','end_cap','scraper','station','water_tank']:
                prim=stage.GetPrimAtPath('/Vacuum/'+body);assert prim,body
                matrix=cache.GetLocalToWorldTransform(prim)
                # USD visual body origins must match MuJoCo's initialized world poses.
                data=mujoco.MjData(model);mujoco.mj_forward(model,data)
                assert np.allclose(np.array(matrix.ExtractTranslation()),data.body(body).xpos,atol=1e-6),body
        stages.append({'file':name,'meshes':len(meshes),'materials':len(materials),'relative_texture_references':len(assets)})
    report={'material_sets':len(spec['materials']),'texture_maps':len(textures),'uv_meshes':len(spec['components']),
            'usd':stages,'mujoco_load':'pass','normal_maps':'pass','body_pose_parity':'pass',
            'nvidia_rtx_runtime':'not run; these are portable visual assets, not an Isaac Lab task'}
    (out/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__': main()
