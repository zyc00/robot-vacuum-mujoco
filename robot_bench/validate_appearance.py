"""Check portable material exports without requiring an RTX installation."""
import json
import struct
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
    details=json.loads((out/'details/manifest.json').read_text())
    transparent={name:mat['preview_alpha'] for name,mat in details['materials'].items() if mat.get('preview_alpha',1)<1}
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
            if prim.IsA(UsdShade.Material):
                materials.append(str(prim.GetPath()))
                if prim.GetName() in transparent:
                    shader=UsdShade.Material(prim).ComputeSurfaceSource()[0]
                    assert abs(shader.GetInput('opacity').Get()-transparent[prim.GetName()])<1e-6,prim.GetPath()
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
            for body in ['chassis','roller','end_cap','scraper','station','water_tank','water_tank_lid','water_tank_lid/tank_lid_latch']:
                prim=stage.GetPrimAtPath('/Vacuum/'+body);assert prim,body
                matrix=cache.GetLocalToWorldTransform(prim)
                # USD visual body origins must match MuJoCo's initialized world poses.
                data=mujoco.MjData(model);mujoco.mj_forward(model,data)
                assert np.allclose(np.array(matrix.ExtractTranslation()),data.body(body.split('/')[-1]).xpos,atol=1e-6),body
        stages.append({'file':name,'meshes':len(meshes),'materials':len(materials),'relative_texture_references':len(assets)})
    raw=(out/'vacuum_materials.glb').read_bytes();length,kind=struct.unpack_from('<II',raw,12)
    assert kind==0x4E4F534A
    gltf=json.loads(raw[20:20+length])
    for name,ior in [('tank_polymer',1.47),('clear_water',1.333)]:
        matches=[m for m in gltf['materials'] if m.get('name')==name]
        assert matches,name
        for mat in matches:
            assert mat['extensions']['KHR_materials_transmission']['transmissionFactor']==1,name
            assert abs(mat['extensions']['KHR_materials_ior']['ior']-ior)<1e-5,name
    report={'material_sets':len(spec['materials']),'texture_maps':len(textures),'uv_meshes':len(spec['components']),
            'usd':stages,'mujoco_load':'pass','normal_maps':'pass','body_pose_parity':'pass',
            'glb_transmission_and_ior':'pass','usd_transparency_fallback':'pass',
            'nvidia_rtx_runtime':'not run; these are portable visual assets, not an Isaac Lab task'}
    (out/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__': main()
