"""Add a portable camera/render-settings layer to the exported USD studio.

This authors standard USD only. It does not launch or validate NVIDIA RTX.
"""
from pathlib import Path
import json
import math

from pxr import Gf, Usd, UsdGeom, UsdLux, UsdRender

from .materials import ASSET


def main():
    directory=ASSET/'appearance'
    source=directory/'studio.usdc'
    if not source.exists(): raise FileNotFoundError('Run scripts/render_materials.py with Blender first')
    path=directory/'studio_rtx.usda'
    stage=Usd.Stage.CreateNew(str(path))
    stage.GetRootLayer().subLayerPaths=['studio.usdc']
    stage.SetDefaultPrim(stage.GetPrimAtPath('/Studio'))
    UsdGeom.SetStageMetersPerUnit(stage,1)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    camera=next(p for p in stage.Traverse() if p.IsA(UsdGeom.Camera))
    dome=UsdLux.DomeLight.Define(stage,'/Studio/Environment')
    dome.CreateColorAttr(Gf.Vec3f(1,1,1))
    dome.CreateIntensityAttr(.18)
    dome.CreateTextureFileAttr('lighting/studio_small_09_2k.hdr')
    dome.CreateTextureFormatAttr('latlong')
    UsdGeom.Xformable(dome).AddRotateZOp().Set(-math.degrees(.65))
    report=json.loads((directory/'render_report.json').read_text())
    settings=UsdRender.Settings.Define(stage,'/Render/Settings')
    settings.CreateCameraRel().SetTargets([camera.GetPath()])
    settings.CreateResolutionAttr(Gf.Vec2i(*report['resolution']))
    product=UsdRender.Product.Define(stage,'/Render/Products/Preview')
    product.CreateProductTypeAttr('raster')
    product.CreateProductNameAttr('renders/rtx_preview.exr')
    product.CreateCameraRel().SetTargets([camera.GetPath()])
    settings.CreateProductsRel().SetTargets([product.GetPath()])
    stage.SetMetadata('renderSettingsPrimPath','/Render/Settings')
    stage.GetRootLayer().customLayerData={
        'usage':'Open in Isaac Sim / Omniverse, select Studio_camera and RTX Interactive Path Tracing.',
        'validation':'USD structure and dependencies validated; NVIDIA RTX runtime not tested.',
        'physics':'Visual reference only. Dynamics and task constraints live in the MuJoCo scene.'}
    stage.GetRootLayer().Save()
    print(path)


if __name__=='__main__': main()
