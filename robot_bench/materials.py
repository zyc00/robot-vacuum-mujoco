"""Reproducible PBR textures and UVs for the video-informed maintenance asset.

Textures are authored procedurally, not extracted from copyrighted product photos.
Only visual assets/materials change; collision geometry and dynamics are preserved.
"""
from __future__ import annotations

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "assets" / "maintenance_vacuum"

MATERIALS = {
    "abs_graphite": dict(color=[.115,.12,.125], roughness=.36, metallic=0., tile_m=.025, bump_m=.000018, kind="grain"),
    "abs_ivory": dict(color=[.84,.85,.82], roughness=.28, metallic=0., tile_m=.025, bump_m=.000012, kind="grain"),
    "station_graphite": dict(color=[.19,.185,.175], roughness=.33, metallic=0., tile_m=.035, bump_m=.000012, kind="grain"),
    "tank_lid": dict(color=[.17,.165,.155], roughness=.30, metallic=0., tile_m=.03, bump_m=.000008, kind="grain"),
    "tank_polymer": dict(color=[.965,.977,.98], roughness=.075, metallic=0., tile_m=.04, bump_m=.0000005, kind="clear", transmission=1., ior=1.47, preview_alpha=.18),
    "tire_rubber": dict(color=[.16,.165,.16], roughness=.62, metallic=0., tile_m=.025, bump_m=.000015, kind="rubber"),
    "blade_rubber": dict(color=[.065,.072,.074], roughness=.57, metallic=0., tile_m=.02, bump_m=.000012, kind="rubber"),
    "blue_polymer": dict(color=[.045,.30,.58], roughness=.29, metallic=0., tile_m=.02, bump_m=.000012, kind="grain"),
    "steel_axle": dict(color=[.61,.64,.65], roughness=.3, metallic=.9, tile_m=.03, bump_m=.000007, kind="brushed"),
    "mop_microfiber": dict(color=[.89,.89,.86], roughness=.88, metallic=0., tile_m=.26, bump_m=.00010, kind="mop", sheen=.45),
    "brush_helix": dict(color=[.10,.12,.15], roughness=.48, metallic=0., tile_m=.18, bump_m=.00006, kind="brush"),
    "work_surface": dict(color=[.34,.38,.38], roughness=.78, metallic=0., tile_m=.15, bump_m=.000022, kind="grain"),
}


def material_for(mesh):
    part, _, component = mesh.partition("__")
    if part == "chassis":
        if component.startswith(("wheel_", "tread_")) or component == "caster": return "tire_rubber"
        if component.startswith("side_brush_arm"): return "blade_rubber"
        if component == "main_brush": return "brush_helix"
        if component == "side_brush_hub": return "blue_polymer"
        if component in ("rim", "roller_trough") or component.startswith("trough_end"): return "abs_ivory"
        return "abs_graphite"
    if part == "roller": return "mop_microfiber"
    if part == "end_cap": return "steel_axle" if component == "axle" else "blue_polymer" if component == "blue_tab" else "abs_ivory"
    if part == "scraper": return "blade_rubber" if component == "blade" else "blue_polymer" if component == "release_tab" else "abs_ivory"
    if part == "station":
        if component == "other_tank": return "tank_polymer"
        if component == "other_lid": return "tank_lid"
        return "station_graphite"
    if part == "water_tank":
        return "tank_lid" if component == "lid_with_finger_recess" else "tank_polymer"
    if part == "water_tank_lid":return "tank_lid"
    raise ValueError(mesh)


def periodic_noise(shape, rng, cutoff):
    fy, fx = np.fft.fftfreq(shape[0])[:,None], np.fft.rfftfreq(shape[1])[None,:]
    weight = np.exp(-(fx*fx+fy*fy) / cutoff**2)
    noise = np.fft.irfft2(np.fft.rfft2(rng.normal(size=shape))*weight, s=shape)
    return noise / max(noise.std(), 1e-9)


def make_textures(name, settings, directory, seed):
    height, width = (1024,2048) if settings["kind"] in ("mop","brush") else (512,512)
    rng = np.random.default_rng(seed)
    shape=(height,width)
    fine=periodic_noise(shape,rng,.25)
    medium=periodic_noise(shape,rng,.065)
    broad=periodic_noise(shape,rng,.009)
    u,v=np.meshgrid(np.arange(width)/width,1-np.arange(height)/height)
    relief=.5+.09*fine+.09*medium
    variation=1+.018*medium+.009*fine
    base=np.array(settings["color"])
    albedo=np.broadcast_to(base,(height,width,3)).copy()
    if settings["kind"]=="mop":
        # Cylindrical UV: five continuous helical blue stripes, not painted rings.
        phase=(5*u-v+.0025*medium)%1
        blue=np.clip((.078-np.abs(phase-.5))/.009,0,1)
        albedo=base*(1-blue[:,:,None])+np.array([.12,.43,.64])*blue[:,:,None]
        curls=np.sin(2*np.pi*(310*u+.35*np.sin(2*np.pi*80*v)+.08*medium))
        relief=.5+.16*curls+.05*medium+.05*fine
        variation=1+.022*medium+.016*fine+.007*broad
    elif settings["kind"]=="brush":
        phase=(2*u-v)%1
        blue=np.clip((.105-np.abs(phase-.5))/.025,0,1)
        albedo=base*(1-blue[:,:,None])+np.array([.035,.24,.46])*blue[:,:,None]
        relief=.45+.28*blue+.035*fine
    elif settings["kind"]=="brushed":
        lines=rng.normal(0,1,(height,1))
        relief=.5+.035*fine+.12*lines
        variation=1+.016*lines+.004*fine
    elif settings["kind"]=="rubber":
        variation=1+.025*medium+.012*broad
        relief=.5+.10*medium+.065*fine
    elif settings["kind"]=="clear":
        # Keep transparent moulded panels clear instead of frosting them with grain.
        variation=1+.0015*medium+.0005*fine
        relief=.5+.025*medium+.012*fine
    albedo=np.clip(albedo*variation[:,:,None],0,1)
    roughness=np.clip(settings["roughness"]+.035*medium+.012*fine,.06,.99)
    if settings["kind"]=="clear":
        roughness=np.clip(settings["roughness"]+.004*medium+.002*fine,.03,.12)
    relief=np.clip(relief,0,1)
    # Tangent-space OpenGL normals; PNG rows go down while UV V goes up.
    du=(np.roll(relief,-1,1)-np.roll(relief,1,1))*.5
    dv=(np.roll(relief,1,0)-np.roll(relief,-1,0))*.5
    length_u=settings["tile_m"]
    length_v=2*np.pi*.02 if settings["kind"]=="mop" else 2*np.pi*.012 if settings["kind"]=="brush" else length_u
    normal=np.stack([-du*width*settings["bump_m"]/length_u,-dv*height*settings["bump_m"]/length_v,np.ones_like(du)],axis=-1)
    normal/=np.linalg.norm(normal,axis=-1,keepdims=True)
    maps={"basecolor":albedo,"roughness":roughness,"normal":normal*.5+.5,"height":relief}
    paths={}
    for kind,array in maps.items():
        file=directory/f"{name}_{kind}.png"
        Image.fromarray(np.uint8(np.clip(array,0,1)*255+.5)).save(file)
        paths[kind]="textures/"+file.name
    return paths


def obj_with_uv(source, destination, material):
    vertices=[];faces=[]
    for line in source.read_text().splitlines():
        tokens=line.split()
        if tokens and tokens[0]=="v": vertices.append([float(x) for x in tokens[1:4]])
        elif tokens and tokens[0]=="f": faces.append([int(x.split('/')[0])-1 for x in tokens[1:]])
    xyz=np.array(vertices)
    uv=[]
    cylindrical=material in ("mop_microfiber","brush_helix")
    center=(xyz.min(axis=0)+xyz.max(axis=0))*.5
    for face in faces:
        points=xyz[face]
        normal=np.cross(points[1]-points[0],points[2]-points[0])
        if cylindrical and abs(normal[0])<.7*np.linalg.norm(normal):
            a=(points[:,0]-xyz[:,0].min())/np.ptp(xyz[:,0])
            b=(np.arctan2(points[:,2]-center[2],points[:,1]-center[1])/(2*np.pi))%1
            if np.ptp(b)>.5: b[b<.5]+=1
            coords=np.column_stack([a,b])
        else:
            axis=int(np.argmax(np.abs(normal)))
            # Keep U x V aligned with the outward normal for normal-map parity.
            axes={0:[1,2],1:[2,0],2:[0,1]}[axis]
            coords=points[:,axes]/MATERIALS[material]["tile_m"]
            if normal[axis]<0: coords[:,0]*=-1
        uv.extend(coords)
    with destination.open('w') as f:
        f.write('# Authored UV coordinates; original metric mesh vertices preserved.\n')
        for p in vertices: f.write('v '+' '.join(f'{x:.10g}' for x in p)+'\n')
        for p in uv: f.write('vt '+' '.join(f'{x:.9g}' for x in p)+'\n')
        offset=1
        for face in faces:
            f.write('f '+' '.join(f'{v+1}/{offset+i}' for i,v in enumerate(face))+'\n')
            offset+=len(face)


def apply_mjcf(asset, specification):
    path=asset/'mjcf'/'scene.xml'
    tree=ET.parse(path); root=tree.getroot(); assets=root.find('asset')
    # Idempotent: regenerate only our texture/material entries.
    for node in list(assets):
        if node.tag in ('texture','material') and node.get('name','').startswith('pbr_'):
            assets.remove(node)
    for name,p in specification['materials'].items():
        ET.SubElement(assets,'texture',name='pbr_tex_'+name,type='2d',file='../appearance/'+p['maps']['basecolor'])
        ET.SubElement(assets,'material',name='pbr_'+name,texture='pbr_tex_'+name,rgba=f'1 1 1 {p.get("preview_alpha",1)}',
                      specular=str(.25 if p['metallic']==0 else .65),shininess=str((1-p['roughness'])**2),texuniform='false')
    for mesh in assets.findall('mesh'):
        name=mesh.get('name')
        if name in specification['components']:
            mesh.set('file','../appearance/meshes/'+name+'.obj')
    for body in root.iter('body'):
        for geom in list(body.findall('geom')):
            name=geom.get('name','')
            if name in specification['hidden_components']:
                body.remove(geom)
            elif name in specification['components']:
                geom.set('material','pbr_'+specification['components'][name]['material'])
                geom.attrib.pop('rgba',None)
            elif name=='roller_release_button':
                geom.set('material','pbr_blue_polymer');geom.attrib.pop('rgba',None)
    for geom in root.find('worldbody').findall('geom'):
        if geom.get('name')=='workbench':
            geom.set('rgba','.36 .40 .40 1')
    root.set('model','video_informed_vacuum_maintenance')
    ET.indent(root)
    tree.write(path,encoding='unicode')


def build_appearance(asset=ASSET):
    asset=Path(asset); out=asset/'appearance'
    for folder in ('textures','meshes','renders'): (out/folder).mkdir(parents=True,exist_ok=True)
    manifest=json.loads((asset/'manifest.json').read_text())
    specification={
        'schema_version':1,'units':'m','color_space':{'basecolor':'sRGB','roughness':'linear','normal':'linear OpenGL +Y','height':'linear'},
        'design':'Visual estimates from supplied videos and official product images; not measured BRDFs or manufacturer materials.',
        'physics':'Material generation preserves the current task geometry and dynamics; the tank lid and clip are separate mechanisms defined by build_maintenance.',
        'authorship':'Procedurally authored texture maps. Source photos and raw user videos are not redistributed.',
        'sources':[
            {'id':'video_roller','reference':'User video 1, 10–36 s','observations':'Dark pebbled underside, dark rubber tread, grey-white pile with blue helix, blue service tabs.'},
            {'id':'video_tank','reference':'User video 2, 0–6 s','observations':'Graphite lid and station; pale reservoir. Model identity not established.'},
            {'id':'user_tank_correction','reference':'User clarification, 2026-12-21','observations':'The reservoir is transparent and the liquid level is visible. Fill level and optical constants are illustrative presets, not measurements.'},
            {'id':'tank_clip_photo','reference':'User close-up and clarification, 2026-12-21','observations':'Dark flap with oblong opening engages a translucent catch on the reservoir; user confirmed lid-to-reservoir attachment.'},
            {'id':'t90s_official','url':'https://mall.ecovacs.cn/trade-in-detail-21-6413.html?referer=trade_in_index','observations':'White exterior variant, blue details; product identity T90S PRO matches video 1 title.'},
            {'id':'t90_official','url':'https://www.ecovacs.com/us/shop/deebot-robotic-vacuum-cleaner/deebot-t90-pro-omni','observations':'Microfiber roller; fine point-cloud surface finish. Used for material-family context, not model equivalence.'}],
        'materials':{},'components':{},'hidden_components':[]}
    for index,(name,settings) in enumerate(MATERIALS.items()):
        specification['materials'][name]={**settings,'maps':make_textures(name,settings,out/'textures',20261221+index)}
    for part in manifest['parts'].values():
        for visual in part['visuals']:
            mesh=visual['mesh']
            if mesh.startswith('roller__band_'):
                specification['hidden_components'].append(mesh)
                continue
            mat=material_for(mesh)
            obj_with_uv(asset/'meshes'/(mesh+'.obj'),out/'meshes'/(mesh+'.obj'),mat)
            specification['components'][mesh]={'material':mat,'mesh':'meshes/'+mesh+'.obj'}
    (out/'materials.json').write_text(json.dumps(specification,indent=2,ensure_ascii=False)+'\n')
    apply_mjcf(asset,specification)
    from .detail_assets import apply_details
    apply_details(asset)
    print(f'Authored {len(MATERIALS)} PBR materials, {len(specification["components"])} UV meshes: {out}')


if __name__=='__main__':
    build_appearance()
