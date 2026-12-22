"""Attach Blender-baked manufacturing details to the MJCF as zero-mass visuals."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def apply_details(asset):
    asset=Path(asset)
    path=asset/'appearance/details/manifest.json'
    if not path.exists():return
    spec=json.loads(path.read_text())
    tree=ET.parse(asset/'mjcf/scene.xml');root=tree.getroot();assets=root.find('asset')
    for item in list(assets):
        if item.get('name','').startswith('detail__'):assets.remove(item)
    bodies={body.get('name'):body for body in root.iter('body')}
    for body in bodies.values():
        for geom in list(body.findall('geom')):
            if geom.get('name','').startswith('detail__') or geom.get('name') in spec['hidden_components']:
                body.remove(geom)
    material_names={m.get('name') for m in assets.findall('material')}
    for name,mat in spec['materials'].items():
        if 'pbr_'+name in material_names:continue
        ET.SubElement(assets,'material',name='detail__mat_'+name,
                      rgba=' '.join(str(x) for x in mat['color'])+' '+str(mat.get('preview_alpha',1)),
                      specular=str(.3+.4*mat['metallic']),shininess=str((1-mat['roughness'])**2))
    for mesh in spec['meshes']:
        material='pbr_'+mesh['material'] if 'pbr_'+mesh['material'] in material_names else 'detail__mat_'+mesh['material']
        ET.SubElement(assets,'mesh',name=mesh['name'],file='../appearance/details/'+mesh['file'])
        ET.SubElement(bodies[mesh['body']],'geom',name=mesh['name'],type='mesh',mesh=mesh['name'],
                      material=material,contype='0',conaffinity='0',group='1',mass='0')
    ET.indent(root);tree.write(asset/'mjcf/scene.xml',encoding='unicode')
    print(f'Attached {len(spec["meshes"])} detailed visual meshes; no collision or mass added')


if __name__=='__main__':
    apply_details(Path(__file__).resolve().parents[1]/'assets/maintenance_vacuum')
