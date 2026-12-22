"""Blender 3.6+ Cycles reference renderer and portable USD/GLB material export.

Run with Blender, not the project's Python interpreter. All positions are metres.
Rendering is an appearance preview, not a robot-policy rollout.
"""
import argparse
import json
import math
from pathlib import Path
import random
import sys
import time

import bpy
from mathutils import Matrix, Vector, Quaternion

ROOT=Path(__file__).resolve().parents[1]
ASSET=ROOT/'assets'/'maintenance_vacuum'
OUT=ASSET/'appearance'
sys.path.insert(0, str(ROOT/'scripts'))
from visual_details import build_details, export_mujoco_details


def arguments():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--samples',type=int,default=768)
    p.add_argument('--width',type=int,default=2800)
    p.add_argument('--shots',nargs='+',choices=['hero','roller','exploded','tank','tank_open'],default=['hero','roller','exploded','tank','tank_open'])
    p.add_argument('--state',type=Path,help='MuJoCo body poses exported by robot_bench.render_state')
    p.add_argument('--cpu',action='store_true')
    p.add_argument('--skip-export',action='store_true')
    p.add_argument('--export-only',action='store_true')
    p.add_argument('--skip-fibres',action='store_true',help='Fast geometry/lighting preview only')
    p.add_argument('--water-fill',type=float,default=.60,help='Static visual water depth fraction, from 0 to 1; not fluid physics')
    p.add_argument('--output',type=Path,default=OUT)
    return p.parse_args(sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else [])


def srgb(value):
    return value/12.92 if value<=.04045 else ((value+.055)/1.055)**2.4


def make_material(name,settings):
    material=bpy.data.materials.new(name)
    material.use_nodes=True
    material.diffuse_color=(*[srgb(v) for v in settings['color']],1)
    nodes=material.node_tree.nodes;links=material.node_tree.links
    bsdf=nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value=material.diffuse_color
    bsdf.inputs['Metallic'].default_value=settings['metallic']
    bsdf.inputs['Roughness'].default_value=settings['roughness']
    bsdf.inputs['IOR'].default_value=settings.get('ior',1.48)
    if 'Sheen' in bsdf.inputs: bsdf.inputs['Sheen'].default_value=settings.get('sheen',0)
    if 'Transmission' in bsdf.inputs: bsdf.inputs['Transmission'].default_value=settings.get('transmission',0)
    material['preview_alpha']=settings.get('preview_alpha',1.)
    for kind,socket in [('basecolor','Base Color'),('roughness','Roughness'),('normal','Normal')]:
        node=nodes.new('ShaderNodeTexImage');node.name=kind;node.label=kind
        node.image=bpy.data.images.load(str(OUT/settings['maps'][kind]),check_existing=True)
        node.image.colorspace_settings.name='sRGB' if kind=='basecolor' else 'Non-Color'
        node.extension='REPEAT';node.interpolation='Linear'
        node.location=(-600,100-220*len(nodes))
        if kind=='normal':
            normal=nodes.new('ShaderNodeNormalMap');normal.space='TANGENT';normal.uv_map='UVMap'
            links.new(node.outputs['Color'],normal.inputs['Color'])
            links.new(normal.outputs['Normal'],bsdf.inputs['Normal'])
        else: links.new(node.outputs['Color'],bsdf.inputs[socket])
    return material


def import_obj(path,name,parent,material):
    vertices=[];texcoords=[];faces=[];uvfaces=[]
    for line in path.read_text().splitlines():
        t=line.split()
        if not t: continue
        if t[0]=='v': vertices.append(tuple(float(v) for v in t[1:4]))
        elif t[0]=='vt': texcoords.append(tuple(float(v) for v in t[1:3]))
        elif t[0]=='f':
            faces.append([int(v.split('/')[0])-1 for v in t[1:]])
            uvfaces.append([int(v.split('/')[1])-1 for v in t[1:]])
    mesh=bpy.data.meshes.new(name);mesh.from_pydata(vertices,[],faces);mesh.update()
    uv=mesh.uv_layers.new(name='UVMap')
    for polygon,indices in zip(mesh.polygons,uvfaces):
        for loop,index in zip(polygon.loop_indices,indices): uv.data[loop].uv=texcoords[index]
        polygon.use_smooth=True
    if hasattr(mesh,'use_auto_smooth'):
        mesh.use_auto_smooth=True;mesh.auto_smooth_angle=math.radians(38)
    obj=bpy.data.objects.new(name,mesh);bpy.context.collection.objects.link(obj)
    obj.parent=parent;obj.data.materials.append(material)
    # Optical edge highlights; this modifier does not alter simulation collision.
    bevel=obj.modifiers.new('Submillimetre visual edge radius','BEVEL')
    bevel.width=.00025;bevel.segments=2;bevel.limit_method='ANGLE';bevel.angle_limit=.7
    bevel.harden_normals=True
    normal=obj.modifiers.new('CAD surface normals','WEIGHTED_NORMAL');normal.keep_sharp=True
    return obj


def simple_material(name,color,roughness=.5,metallic=0):
    m=bpy.data.materials.new(name);m.use_nodes=True
    bsdf=m.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value=(*[srgb(v) for v in color],1)
    bsdf.inputs['Roughness'].default_value=roughness;bsdf.inputs['Metallic'].default_value=metallic
    return m


def cube(name,location,scale,material,parent=None,bevel=0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=location)
    obj=bpy.context.object;obj.name=name;obj.dimensions=scale
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    obj.parent=parent;obj.data.materials.append(material)
    if bevel:
        if hasattr(obj.data,'use_auto_smooth'): obj.data.use_auto_smooth=True
        modifier=obj.modifiers.new('Rounded edges','BEVEL');modifier.width=bevel;modifier.segments=4
        obj.modifiers.new('Surface normals','WEIGHTED_NORMAL')
    return obj


def microfiber(parent,material,count=48000):
    """Bent terry yarn, with real silhouettes rather than mottled albedo."""
    rng=random.Random(20261221)
    vertices=[];faces=[];uvs=[]
    for _ in range(count):
        x=rng.uniform(-.1298,.1298);theta=rng.uniform(0,2*math.pi)
        h=rng.uniform(.00055,.00115);lean=rng.uniform(-.00045,.00045)
        n=Vector((0,math.cos(theta),math.sin(theta)))
        tangent=Vector((0,-math.sin(theta),math.cos(theta)))
        twist=rng.uniform(0,2*math.pi)
        width_axis=tangent*math.cos(twist)+Vector((math.sin(twist),0,0))
        start=Vector((x,0,0))+n*.01996
        base=len(vertices)
        for k in range(5):
            t=k/4
            center=start+n*(h*math.sin(t*math.pi*.87))+tangent*lean*t+Vector((h*.55*t,0,0))
            radius=.000095*(1-.35*t)
            for side in range(2):
                vertices.append(center+width_axis*(radius if side else -radius))
                uvs.append(((x+.13)/.26,theta/(2*math.pi)))
        for k in range(4):
            a=base+k*2;faces.append((a,a+1,a+3,a+2))
    mesh=bpy.data.meshes.new('Cosmetic microfibre pile');mesh.from_pydata(vertices,[],faces);mesh.update()
    uv=mesh.uv_layers.new(name='UVMap')
    for p in mesh.polygons:
        p.use_smooth=True
        for i in p.loop_indices:uv.data[i].uv=uvs[mesh.loops[i].vertex_index]
    obj=bpy.data.objects.new('roller__cosmetic_fibres',mesh);bpy.context.collection.objects.link(obj)
    obj.parent=parent;obj.data.materials.append(material)
    obj['simulation_role']='visual_only_no_collisions'
    return obj


def wood_material():
    settings={'color':[.55,.42,.26],'roughness':.5,'metallic':0,
              'maps':{'basecolor':'textures/oak_veneer_03_diff_2k.jpg',
                      'roughness':'textures/oak_veneer_03_rough_2k.jpg',
                      'normal':'textures/oak_veneer_03_nor_gl_2k.jpg'}}
    return make_material('Studio oak worktop',settings)


def setup_world(scene):
    scene.world=bpy.data.worlds.new('Poly Haven studio_small_09');scene.world.use_nodes=True
    nodes=scene.world.node_tree.nodes;links=scene.world.node_tree.links
    environment=nodes.new('ShaderNodeTexEnvironment')
    environment.image=bpy.data.images.load(str(OUT/'lighting/studio_small_09_2k.hdr'))
    coordinate=nodes.new('ShaderNodeTexCoord');mapping=nodes.new('ShaderNodeMapping')
    mapping.inputs['Rotation'].default_value[2]=.65
    links.new(coordinate.outputs['Generated'],mapping.inputs['Vector'])
    links.new(mapping.outputs['Vector'],environment.inputs['Vector'])
    links.new(environment.outputs['Color'],nodes['Background'].inputs['Color'])
    nodes['Background'].inputs['Strength'].default_value=.18


def aim(obj,target): obj.rotation_euler=(Vector(target)-obj.location).to_track_quat('-Z','Y').to_euler()


def setup_camera():
    bpy.ops.object.camera_add()
    camera=bpy.context.object;camera.name='Studio_camera';camera.data.lens=55;camera.data.clip_start=.005
    camera.data.clip_end=100;bpy.context.scene.camera=camera
    camera.data.dof.use_dof=True;camera.data.dof.aperture_fstop=11
    return camera


def light(name,location,power,size,color,target,size_y=None):
    data=bpy.data.lights.new(name,'AREA');data.energy=power;data.color=color
    data.shape='RECTANGLE';data.size=size;data.size_y=size_y or size
    obj=bpy.data.objects.new(name,data);bpy.context.collection.objects.link(obj)
    obj.location=location;aim(obj,target)


def set_mode(bodies,manifest,mode):
    for name,part in manifest['parts'].items():
        bodies[name].location=Vector(part['assembled_pose'][:3])+Vector((0,0,.4))
        bodies[name].rotation_mode='QUATERNION';bodies[name].rotation_quaternion=Quaternion((1,0,0,0))
    for latch in manifest.get('latches',[]):
        bodies[latch['name']].rotation_euler=(0,0,0)
    if mode in ('exploded','tank','tank_open'):
        bodies['water_tank'].location.z+=.22
        bodies['water_tank_lid'].location.z+=.22
    if mode=='tank_open':
        bodies['water_tank_lid'].location.z+=.11
        bodies['tank_lid_latch'].rotation_euler.y=-1.05
    if mode=='exploded':
        bodies['roller'].location.z+=.16
        bodies['end_cap'].location.z+=.16;bodies['end_cap'].location.x-=.065
        bodies['scraper'].location.z+=.08;bodies['scraper'].location.y+=.04


def apply_state(objects, state):
    """Set world poses, including articulated children such as the release button."""
    def depth(obj):
        return 0 if obj.parent is None else 1 + depth(obj.parent)
    for name in sorted(state['bodies'], key=lambda name: depth(objects[name]) if name in objects else -1):
        if name not in objects:
            continue
        pose = state['bodies'][name]
        objects[name].matrix_world = Matrix.LocRotScale(
            Vector(pose['position']), Quaternion(pose['quaternion']), Vector((1, 1, 1)))
        bpy.context.view_layer.update()


def main():
    args=arguments();args.output.mkdir(parents=True,exist_ok=True)
    if not 0<=args.water_fill<=1:raise ValueError('--water-fill must be between 0 and 1')
    (args.output/'renders').mkdir(exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene;scene.unit_settings.system='METRIC';scene.unit_settings.scale_length=1
    scene.render.engine='CYCLES';scene.cycles.samples=args.samples
    scene.cycles.use_denoising=True;scene.cycles.adaptive_threshold=.003
    scene.cycles.max_bounces=20;scene.cycles.diffuse_bounces=4;scene.cycles.glossy_bounces=6
    scene.cycles.transmission_bounces=16;scene.cycles.transparent_max_bounces=16
    scene.cycles.seed=20261221
    devices=[]
    if not args.cpu:
        prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
        for device in prefs.devices:
            device.use=device.type=='OPTIX'
            if device.use:devices.append(device.name)
        if not devices:raise RuntimeError('No OptiX GPU. Run with GPU access, or explicitly pass --cpu.')
        scene.cycles.device='GPU'
    scene.render.resolution_x=args.width;scene.render.resolution_y=round(args.width*.7)
    scene.render.resolution_percentage=100
    scene.render.image_settings.file_format='PNG';scene.render.image_settings.color_mode='RGB';scene.render.image_settings.color_depth='8'
    scene.view_settings.view_transform='Filmic'
    scene.view_settings.look='Medium High Contrast';scene.view_settings.exposure=0;scene.view_settings.gamma=1
    setup_world(scene)
    spec=json.loads((OUT/'materials.json').read_text());manifest=json.loads((ASSET/'manifest.json').read_text())
    materials={name:make_material(name,p) for name,p in spec['materials'].items()}
    for name,color,roughness,metallic in [
        ('sensor_glass',(.035,.040,.044),.13,.08),('smoked_lens',(.09,.10,.095),.19,.15),
        ('label_black',(.055,.057,.06),.48,0),('label_ink',(.65,.66,.63),.52,0),
        ('nylon_bristle',(.19,.17,.13),.55,0)]:
        materials[name]=simple_material(name,color,roughness,metallic)
    water=simple_material('clear_water',(.975,.992,1.),.018)
    water_bsdf=water.node_tree.nodes.get('Principled BSDF')
    water_bsdf.inputs['Transmission'].default_value=1.
    water_bsdf.inputs['IOR'].default_value=1.333
    water['preview_alpha']=.28
    materials['clear_water']=water
    bodies={}
    for name,part in manifest['parts'].items():
        empty=bpy.data.objects.new(name,None);bpy.context.collection.objects.link(empty);bodies[name]=empty
        empty['mujoco_body']=name
        for visual in part['visuals']:
            mesh=visual['mesh']
            if mesh in spec['hidden_components']:continue
            component=spec['components'][mesh]
            import_obj(OUT/component['mesh'],mesh,empty,materials[component['material']])
    for latch in manifest.get('latches',[]):
        empty=bpy.data.objects.new(latch['name'],None);bpy.context.collection.objects.link(empty)
        empty.parent=bodies[latch['parent']];empty.location=latch['pos_local']
        empty['mujoco_body']=latch['name'];bodies[latch['name']]=empty
    button=manifest['buttons'][0]
    release_button=cube('roller_release_button',button['pos_local'],(.006,.012,.005),materials['blue_polymer'],bodies['chassis'],.0006)
    pose_objects={**bodies, 'roller_release_button':release_button}
    details=build_details(bodies,materials,cube,water_fill=args.water_fill)
    if not args.skip_fibres:microfiber(bodies['roller'],materials['mop_microfiber'])
    set_mode(bodies,manifest,'assembled')
    asset_objects=list(bpy.context.scene.objects)
    table=cube('Studio_workbench',(0,0,.365),(1.44,1.06,.07),wood_material(),bevel=.006)
    # Physical UV scale: the oak veneer scan covers one metre.
    uv=table.data.uv_layers.active;uv.name='UVMap'
    for face in table.data.polygons:
        for loop in face.loop_indices:
            p=table.data.vertices[table.data.loops[loop].vertex_index].co
            uv.data[loop].uv=(p.x+.5,p.y+.5)
    bpy.ops.mesh.primitive_plane_add(size=200,location=(0,0,.0))
    ground=bpy.context.object;ground.name='Studio_floor';ground.data.materials.append(simple_material('Studio warm grey',(.56,.56,.54),.8))
    light('Key softbox',(-.55,-.65,1.55),24,.65,(1,.97,.93),(0,0,.5),1.1)
    light('Fill softbox',(.85,-.5,1.45),5,.8,(.96,.98,1),(0,0,.55))
    light('Rim strip',(.3,.75,1.4),11,.75,(1,.98,.96),(0,0,.6),.15)
    camera=setup_camera()
    camera.location=(-1.0,-1.55,1.65);aim(camera,(.03,.035,.55))
    camera.data.dof.focus_distance=(camera.location-Vector((.03,.035,.55))).length
    if not args.skip_export:
        detail_report=export_mujoco_details(details,OUT/'details')
        bpy.ops.object.select_all(action='DESELECT')
        for obj in asset_objects: obj.select_set(True)
        bpy.ops.wm.usd_export(filepath=str(args.output/'vacuum_materials.usdc'),selected_objects_only=True,
                              export_materials=True,export_textures=False,relative_paths=True,
                              generate_preview_surface=True,root_prim_path='/Vacuum')
        bpy.ops.export_scene.gltf(filepath=str(args.output/'vacuum_materials.glb'),export_format='GLB',
                                  use_selection=True,export_yup=True,export_apply=True)
        bpy.ops.wm.usd_export(filepath=str(args.output/'studio.usdc'),selected_objects_only=False,
                              export_materials=True,export_textures=False,relative_paths=True,
                              generate_preview_surface=True,root_prim_path='/Studio')
        # Relative textures keep the .blend portable beside its textures folder.
        for img in bpy.data.images:
            if img.source=='FILE':img.filepath=bpy.path.relpath(img.filepath,start=str(args.output))
        bpy.ops.wm.save_as_mainfile(filepath=str(args.output/'studio.blend'),compress=True)
    if args.export_only:
        print('EXPORT_COMPLETE',flush=True)
        return
    report={'renderer':'Blender Cycles','blender_version':bpy.app.version_string,'devices':devices or ['CPU'],
            'revision':3,'samples_max':args.samples,'adaptive_threshold':.003,'denoising':True,'color_management':'Filmic / Medium High Contrast',
            'water_fill_depth_fraction':args.water_fill,'water_model':'Static closed visual volume with meniscus; no fluid dynamics or added mass',
            'manufactured_detail_objects':len(details.objects),'cosmetic_yarn_strands':0 if args.skip_fibres else 48000,
            'environment':'Poly Haven Studio Small 09, CC0; additional area lights',
            'resolution':[scene.render.resolution_x,scene.render.resolution_y],'renders':[],
            'limitation':'Approximate geometry and visual materials; no measured BRDF. Pile is cosmetic. Preview poses are not policy rollouts.',
            'usd':'USD Preview Surface visual asset only, no physics schemas. Cycles-only effects can differ in RTX.'}
    positions={
        'hero':((-1.0,-1.55,1.65),(.03,.035,.55),55),
        'roller':((-.39,-.63,.93),(-.25,-.09,.47),63),
        'exploded':((-.61,-.80,1.06),(-.27,-.08,.53),57),
        'tank':((1.04,-1.12,1.48),(.36,.10,.68),59),
        'tank_open':((1.08,-.54,1.28),(.43,.08,.91),55),
    }
    external=json.loads(args.state.read_text()) if args.state else None
    if external and (external.get('units')!='m' or external.get('quaternion_order')!='wxyz'):
        raise ValueError('Expected metres and wxyz quaternions')
    for shot in args.shots:
        set_mode(bodies,manifest,shot if shot in ('tank','exploded','tank_open') else 'assembled')
        if external:
            apply_state(pose_objects,external)
        location,target,lens=positions[shot];camera.location=location;aim(camera,target);camera.data.lens=lens
        camera.data.dof.focus_distance=(camera.location-Vector(target)).length
        scene.render.filepath=str(args.output/'renders'/f'{shot}.png')
        start=time.monotonic();bpy.ops.render.render(write_still=True)
        report['renders'].append({'shot':shot,'seconds':round(time.monotonic()-start,2),
                                  'pose_source':external.get('label','MuJoCo state') if external else 'kinematic illustration'})
        (args.output/'render_report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('FINISHED_SHOT',shot,flush=True)


if __name__=='__main__':main()
