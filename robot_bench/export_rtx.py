"""Add a portable camera/render-settings layer to the exported USD studio.

This authors standard USD only. It does not launch or validate NVIDIA RTX.
"""
from pathlib import Path
import json
import math

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdRender, UsdShade

from .materials import ASSET


def apply_transparency_fallback(directory):
    """Blender 3.6 USD export omits Principled transmission.

    Retain a visible waterline using explicit Preview Surface opacity. Full
    refractive materials remain in Blender and glTF; this is an alpha fallback.
    """
    spec=json.loads((directory/'details/manifest.json').read_text())
    for filename in ('vacuum_materials.usdc','studio.usdc'):
        stage=Usd.Stage.Open(str(directory/filename))
        for prim in stage.Traverse():
            if not prim.IsA(UsdShade.Material):continue
            settings=spec['materials'].get(prim.GetName(),{})
            if settings.get('preview_alpha',1)>=1:continue
            for child in prim.GetChildren():
                if not child.IsA(UsdShade.Shader):continue
                shader=UsdShade.Shader(child)
                if shader.GetIdAttr().Get()=='UsdPreviewSurface':
                    shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(settings['preview_alpha'])
                    prim.SetCustomDataByKey('transparency','Alpha preview fallback; use Blender or glTF transmission for refraction')
        stage.GetRootLayer().Save()


def main():
    directory=ASSET/'appearance'
    source=directory/'studio.usdc'
    if not source.exists(): raise FileNotFoundError('Run scripts/render_materials.py with Blender first')
    apply_transparency_fallback(directory)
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
