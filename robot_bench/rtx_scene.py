"""Author a visual USD scene with one transform per MuJoCo body.

Detailed vacuum geometry/textures are referenced unchanged. Robot visual meshes
come from the compiled YAM MJCF, keeping mesh offsets consistent with physics.
"""
from pathlib import Path
import json

import mujoco
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdRender, UsdShade, Vt

from robot_bench.dual_yam import ROOT


def matrix(position, rotation):
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = np.asarray(rotation).reshape(3, 3).T
    result[3, :3] = position
    return result


def camera_matrix(eye=(1.35, -1.65, 1.6), target=(0, 0, .58)):
    return np.array(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())


def set_transform(prim, transform, reset=False):
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTransformOp().Set(Gf.Matrix4d(transform.tolist()))
    xform.SetResetXformStack(reset)


def material(stage, name, color, roughness=.4, metallic=0.):
    mat = UsdShade.Material.Define(stage, f'/World/Looks/{name}')
    shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + '/Shader')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return mat


def build_scene(task, output, width=1280, height=720):
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(output))
    world = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    appearance = ROOT / 'assets/maintenance_vacuum/appearance'
    vacuum = stage.DefinePrim('/World/Vacuum', 'Xform')
    vacuum.GetReferences().AddReference(str(appearance / 'vacuum_materials.usdc'))
    # MDL's default texture coordinates use primvars:st. Preserve Blender's UVs.
    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            api = UsdGeom.PrimvarsAPI(prim)
            uv = api.GetPrimvar('UVMap')
            if uv and uv.HasValue():
                st = api.CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, uv.GetInterpolation())
                st.Set(uv.Get())
                if uv.IsIndexed():
                    st.SetIndices(uv.GetIndices())
    authored = json.loads((appearance / 'details/manifest.json').read_text())['materials']
    maps = json.loads((appearance / 'materials.json').read_text())['materials']
    for prim in list(stage.Traverse()):
        if not prim.IsA(UsdShade.Material) or prim.GetName() in ('tank_polymer', 'clear_water'):
            continue
        name = prim.GetName()
        spec = authored.get(name, {})
        mat = UsdShade.Material(prim)
        shader = UsdShade.Shader.Define(stage, str(prim.GetPath()) + '/RTXSurface')
        shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        shader.SetSourceAsset('OmniPBR.mdl', 'mdl')
        shader.SetSourceAssetSubIdentifier('OmniPBR', 'mdl')
        shader.CreateInput('diffuse_color_constant', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*spec.get('color', [.2]*3)))
        shader.CreateInput('reflection_roughness_constant', Sdf.ValueTypeNames.Float).Set(spec.get('roughness', .4))
        shader.CreateInput('metallic_constant', Sdf.ValueTypeNames.Float).Set(spec.get('metallic', 0))
        shader.CreateInput('flip_tangent_v', Sdf.ValueTypeNames.Bool).Set(False)
        for channel, input_name in [('basecolor', 'diffuse_texture'), ('roughness', 'reflectionroughness_texture'),
                                    ('normal', 'normalmap_texture')]:
            texture = maps.get(name, {}).get('maps', {}).get(channel)
            if texture:
                inp = shader.CreateInput(input_name, Sdf.ValueTypeNames.Asset)
                inp.Set(str(appearance / texture))
                inp.GetAttr().SetColorSpace('sRGB' if channel == 'basecolor' else 'raw')
                if channel == 'roughness':
                    shader.CreateInput('reflection_roughness_texture_influence', Sdf.ValueTypeNames.Float).Set(1.)
        shader.CreateOutput('out', Sdf.ValueTypeNames.Token)
        mat.CreateSurfaceOutput('mdl').ConnectToSource(shader.ConnectableAPI(), 'out')
    mapping = {}
    for prim in stage.Traverse():
        name = prim.GetName()
        if name in task.parts or name in ('roller_release_button', 'tank_lid_latch'):
            mapping[name] = str(prim.GetPath())
            body = task.data.body(name)
            set_transform(prim, matrix(body.xpos, body.xmat), reset=True)

    # Real refractive materials replace the previous USD alpha-preview fallback.
    for name, ior, roughness, tint in (
        ('tank_polymer', 1.47, .075, (.96, .985, 1.)),
        ('clear_water', 1.333, .018, (.99, .998, 1.))):
        mat = UsdShade.Material(stage.GetPrimAtPath(f'/World/Vacuum/_materials/{name}'))
        shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + '/RTXGlass')
        shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        shader.SetSourceAsset('OmniGlass.mdl', 'mdl')
        shader.SetSourceAssetSubIdentifier('OmniGlass', 'mdl')
        shader.CreateInput('glass_color', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*tint))
        shader.CreateInput('glass_ior', Sdf.ValueTypeNames.Float).Set(ior)
        shader.CreateInput('frosting_roughness', Sdf.ValueTypeNames.Float).Set(roughness)
        shader.CreateInput('thin_walled', Sdf.ValueTypeNames.Bool).Set(False)
        shader.CreateOutput('out', Sdf.ValueTypeNames.Token)
        for output_name in ('surface', 'volume', 'displacement'):
            mat.CreateOutput(f'mdl:{output_name}', Sdf.ValueTypeNames.Token).ConnectToSource(shader.ConnectableAPI(), 'out')

    black = material(stage, 'YamGraphite', (.065, .068, .075), .28)
    white = material(stage, 'YamIvory', (.82, .83, .85), .3)
    rubber = material(stage, 'YamPads', (.022, .025, .028), .7)
    m, d = task.model, task.data
    for body_id in range(1, m.nbody):
        name = m.body(body_id).name
        if not name.startswith(('left_', 'right_')):
            continue
        path = '/World/Robots/' + name
        body = UsdGeom.Xform.Define(stage, path)
        mapping[name] = path
        set_transform(body, matrix(d.xpos[body_id], d.xmat[body_id]))
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != body_id or m.geom_group[g] != 2 or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mesh_id = m.geom_dataid[g]
            va, vn = m.mesh_vertadr[mesh_id], m.mesh_vertnum[mesh_id]
            fa, fn = m.mesh_faceadr[mesh_id], m.mesh_facenum[mesh_id]
            mesh = UsdGeom.Mesh.Define(stage, f'{path}/visual_{g}')
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(m.mesh_vert[va:va+vn]))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(fn, 3, dtype=np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(m.mesh_face[fa:fa+fn].reshape(-1)))
            na = m.mesh_normaladr[mesh_id]
            normals = m.mesh_normal[na + m.mesh_facenormal[fa:fa+fn].reshape(-1)]
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
            mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            rot = np.empty(9)
            mujoco.mju_quat2Mat(rot, m.geom_quat[g])
            set_transform(mesh, matrix(m.geom_pos[g], rot))
            mat_id = m.geom_matid[g]
            color = m.mat_rgba[mat_id][:3] if mat_id >= 0 else m.geom_rgba[g][:3]
            mat = rubber if 'finger' in name or 'pad' in name else white if color.mean() > .6 else black
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)

    table_mat = material(stage, 'Workbench', (.29, .32, .34), .6)
    leg_mat = material(stage, 'BenchMetal', (.12, .13, .14), .35, .7)
    floor_mat = material(stage, 'Floor', (.32, .34, .37), .8)
    for name, pos, size, mat in [
        ('Table', (0, 0, .37), (1.44, 1.06, .06), table_mat),
        ('Floor', (0, 0, -.025), (200, 200, .05), floor_mat),
        ('LeftMount', (-.305, -.38, .4015), (.12, .10, .003), leg_mat),
        ('RightMount', (.305, -.38, .4015), (.12, .10, .003), leg_mat),
        *[(f'Leg{i}', (x, y, .17), (.06, .06, .34), leg_mat)
          for i, (x, y) in enumerate(((-.62, -.43), (.62, -.43), (-.62, .43), (.62, .43)))]]:
        cube = UsdGeom.Cube.Define(stage, '/World/Bench/' + name)
        cube.CreateSizeAttr(1.)
        transform = np.diag([*size, 1.])
        transform[3, :3] = pos
        set_transform(cube, transform)
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
    dome = UsdLux.DomeLight.Define(stage, '/World/Lighting/Dome')
    dome.CreateTextureFileAttr(str(appearance / 'lighting/studio_small_09_2k.hdr'))
    dome.CreateTextureFormatAttr('latlong')
    dome.CreateIntensityAttr(500.)
    for name, eye, intensity, color in [
        ('Key', (.3, -.8, 2.), 1800., (1., .94, .87)),
        ('Fill', (-1., .2, 1.5), 1000., (.85, .92, 1.)),
        ('Rim', (.4, 1., 1.6), 1400., (1., 1., 1.))]:
        lamp = UsdLux.RectLight.Define(stage, '/World/Lighting/' + name)
        lamp.CreateWidthAttr(1.)
        lamp.CreateHeightAttr(.65)
        lamp.CreateIntensityAttr(intensity)
        lamp.CreateColorAttr(Gf.Vec3f(*color))
        set_transform(lamp, camera_matrix(eye, (0, 0, .5)))
    camera = UsdGeom.Camera.Define(stage, '/World/Camera')
    camera.CreateFocalLengthAttr(38.)
    camera.CreateHorizontalApertureAttr(36.)
    camera.CreateVerticalApertureAttr(36. * height / width)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.01, 250.))
    set_transform(camera, camera_matrix())
    product = UsdRender.Product.Define(stage, '/Render/Camera')
    product.CreateCameraRel().SetTargets([camera.GetPath()])
    product.CreateResolutionAttr(Gf.Vec2i(width, height))
    color = UsdRender.Var.Define(stage, '/Render/Camera/LdrColor')
    color.CreateSourceNameAttr('LdrColor')
    color.CreateDataTypeAttr('color4f')
    product.CreateOrderedVarsRel().SetTargets([color.GetPath()])
    prim = product.GetPrim()
    for name, typ, value in (
        ('omni:rtx:rendermode', Sdf.ValueTypeNames.Token, 'RealTimePathTracing'),
        ('omni:rtx:rtpt:maxBounces', Sdf.ValueTypeNames.UInt, 4),
        ('omni:rtx:rtpt:extraSpecularAndTransmissiveBounces', Sdf.ValueTypeNames.UInt, 6),
        ('omni:rtx:dlss:frameGeneration', Sdf.ValueTypeNames.Bool, False)):
        prim.CreateAttribute(name, typ).Set(value)
    stage.GetRootLayer().Save()
    output.with_suffix('.mapping.json').write_text(json.dumps(mapping, indent=2))
    return mapping


if __name__ == '__main__':
    from robot_bench.dual_yam import DualYamTask
    task = DualYamTask()
    task.reset_case('roller_remove')
    print(build_scene(task, ROOT / '.cache/rtx/dual_yam.usda'))
