"""Video-informed visual refinement, in metres; no physical or task parameters.

Small hidden mechanisms remain illustrative. These meshes add manufacturing
detail to the render asset and a lighter, zero-mass MuJoCo visual layer.
"""
import json
import math
from pathlib import Path
import random

import bpy
from mathutils import Vector


class Details:
    def __init__(self, bodies, materials, cube, water_fill=.60):
        self.bodies, self.materials, self.cube = bodies, materials, cube
        self.water_fill = water_fill
        self.objects = []
        self.hidden = []
        self.screw_sites = []
        self.serial = 0

    def finish(self, obj, body, material, name, smooth=False):
        self.serial += 1
        obj.name = 'detail__' + name + '_' + str(self.serial)
        obj.parent = self.bodies[body]
        obj['detail_geometry'] = True
        if not obj.data.materials:
            obj.data.materials.append(self.materials[material])
        if obj.type == 'MESH':
            for face in obj.data.polygons:
                face.use_smooth = smooth
            self.uv(obj)
        self.objects.append(obj)
        return obj

    def uv(self, obj):
        mesh = obj.data
        uv = mesh.uv_layers.get('UVMap') or mesh.uv_layers.new(name='UVMap')
        # Texture scale follows metric manufacturing grain, not object size.
        for face in mesh.polygons:
            axis = max(range(3), key=lambda i: abs(face.normal[i]))
            axes = {0: (1, 2), 1: (2, 0), 2: (0, 1)}[axis]
            for loop in face.loop_indices:
                p = mesh.vertices[mesh.loops[loop].vertex_index].co
                uv.data[loop].uv = (p[axes[0]] / .025, p[axes[1]] / .025)

    def mesh(self, name, vertices, faces, body, material, smooth=False):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(vertices, [], faces)
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.collection.objects.link(obj)
        return self.finish(obj, body, material, name, smooth)

    def box(self, name, p, size, body, material, bevel=.0005):
        obj = self.cube(name, p, size, self.materials[material], bevel=bevel)
        return self.finish(obj, body, material, name)

    def cylinder(self, name, p, radius, depth, body, material, axis='z', bevel=.00025, vertices=64):
        bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=depth, location=p)
        obj = bpy.context.object
        if axis == 'x': obj.rotation_euler.y = math.pi/2
        if axis == 'y': obj.rotation_euler.x = math.pi/2
        if bevel:
            m=obj.modifiers.new('Moulded edge', 'BEVEL'); m.width=bevel; m.segments=3
            obj.modifiers.new('Surface normals', 'WEIGHTED_NORMAL')
            obj.data.use_auto_smooth=True
        return self.finish(obj,body,material,name,True)

    def tube(self, name, points, radius, body, material, sides=6, closed=False):
        vertices=[]; faces=[]; points=[Vector(p) for p in points]
        for i,p in enumerate(points):
            tangent=points[(i+1)%len(points)]-points[i-1] if closed else points[min(i+1,len(points)-1)]-points[max(0,i-1)]
            tangent.normalize()
            reference=Vector((0,0,1)) if abs(tangent.z)<.9 else Vector((0,1,0))
            a=tangent.cross(reference).normalized(); b=tangent.cross(a)
            for j in range(sides):
                angle=j*2*math.pi/sides
                vertices.append(p+radius*(math.cos(angle)*a+math.sin(angle)*b))
        for i in range(len(points) if closed else len(points)-1):
            n=(i+1)%len(points)
            for j in range(sides): faces.append((i*sides+j,i*sides+(j+1)%sides,n*sides+(j+1)%sides,n*sides+j))
        return self.mesh(name,vertices,faces,body,material,True)

    def ring(self, name, p, outer, inner, depth, body, material, axis='z', segments=96):
        vertices=[];faces=[]
        for z,r in [(-depth/2,outer),(depth/2,outer),(depth/2,inner),(-depth/2,inner)]:
            for i in range(segments):
                a=2*math.pi*i/segments
                q=(r*math.cos(a),r*math.sin(a),z)
                if axis=='x':q=(q[2],q[0],q[1])
                vertices.append(tuple(q[j]+p[j] for j in range(3)))
        for ring in range(4):
            for i in range(segments): faces.append((ring*segments+i,ring*segments+(i+1)%segments,((ring+1)%4)*segments+(i+1)%segments,((ring+1)%4)*segments+i))
        return self.mesh(name,vertices,faces,body,material,True)

    def hide(self, names):
        for name in names:
            obj=bpy.data.objects.get(name)
            if obj is not None: bpy.data.objects.remove(obj,do_unlink=True)
            self.hidden.append(name)

    def rounded_path(self, center, width, height, radius, z):
        points=[]
        for x,y,angle in [(1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)]:
            for i in range(9):
                a=math.radians(angle+i*90/8)
                points.append((center[0]+x*(width/2-radius)+radius*math.cos(a),center[1]+y*(height/2-radius)+radius*math.sin(a),z))
        return points

    def screw(self, x,y,z=.0702, body='chassis'):
        if body=='chassis' and z<.071:
            self.screw_sites.append((x,y))
            z-=.0012
        self.cylinder('screw_well',(x,y,z),.0036,.00045,body,'blade_rubber')
        self.ring('screw_bezel',(x,y,z+.0002),.0037,.0028,.0007,body,'abs_graphite',segments=40)
        self.cylinder('screw_head',(x,y,z+.00035),.00215,.0004,body,'steel_axle',vertices=40)
        for angle in (0,math.pi/2):
            obj=self.box('recessed_cross',(x,y,z+.00059),(.0028,.0005,.00005),body,'blade_rubber',.0001)
            obj.rotation_euler.z=angle

    def text(self, name, text, p, size, body, material, rotation=None):
        curve=bpy.data.curves.new(name,'FONT');curve.body=text;curve.size=size;curve.extrude=.000005
        curve.space_character=1.05;curve.resolution_u=2
        obj=bpy.data.objects.new(name,curve);bpy.context.collection.objects.link(obj);obj.location=p
        if rotation:obj.rotation_euler=rotation
        bpy.context.view_layer.objects.active=obj;obj.select_set(True)
        bpy.ops.object.convert(target='MESH');obj=bpy.context.object;obj.select_set(False)
        return self.finish(obj,body,material,name)

    def tire(self, x):
        body='chassis'
        profile=[(-.0125,.024),(-.0125,.028),(-.0115,.0312),(-.0095,.032),(.0095,.032),(.0115,.0312),(.0125,.028),(.0125,.024)]
        vertices=[];faces=[];n=192
        for xx,r in profile:
            for i in range(n):
                a=i*2*math.pi/n;vertices.append((x+xx,.015+r*math.cos(a),.060+r*math.sin(a)))
        for j in range(len(profile)-1):
            for i in range(n):faces.append((j*n+i,j*n+(i+1)%n,(j+1)*n+(i+1)%n,(j+1)*n+i))
        self.mesh('rubber_tire',vertices,faces,body,'tire_rubber',True)
        # Sixty paired shoulder blocks, with a central groove and tiny sipes.
        vertices=[];faces=[]
        for i in range(60):
            for sign in (-1,1):
                start=len(vertices);angle=i*2*math.pi/60
                for r in (.0317,.0330):
                    for xx,a in [(sign*.0009,-.032),(sign*.0108,-.016),(sign*.0108,.028),(sign*.0009,.012)]:
                        t=angle+a;vertices.append((x+xx,.015+r*math.cos(t),.060+r*math.sin(t)))
                for face in [(0,1,2,3),(4,7,6,5),(0,4,5,1),(1,5,6,2),(2,6,7,3),(3,7,4,0)]:faces.append(tuple(start+j for j in face))
        obj=self.mesh('tire_tread_blocks',vertices,faces,body,'tire_rubber')
        obj.data.use_auto_smooth=True
        m=obj.modifiers.new('Soft rubber edges','BEVEL');m.width=.00016;m.segments=2
        obj.modifiers.new('Tread normals','WEIGHTED_NORMAL')
        for sign in (-1,1):
            self.cylinder('wheel_hub',(x+sign*.0127,.015,.060),.023,.0006,body,'abs_graphite','x')
            self.ring('sidewall_moulding',(x+sign*.0131,.015,.060),.0275,.0268,.0005,body,'tire_rubber','x')
            self.cylinder('axle_bearing',(x+sign*.0133,.015,.060),.006,.001,body,'steel_axle','x')
        # The suspension carrier sits just proud of the underside around the opening.
        self.tube('wheel_carrier',self.rounded_path((x,.015),.038,.073,.003,.0705),.0011,body,'abs_graphite',8,True)

    def main_brush(self):
        self.cylinder('brush_core',(0,.045,.066),.0085,.180,'chassis','blade_rubber','x')
        for offset,material in [(0,'blue_polymer'),(math.pi,'blade_rubber')]:
            vertices=[];faces=[]
            for i in range(181):
                u=i/180;x=-.090+u*.180;a=offset+u*2*math.pi*1.15
                for radius,da in [(.0085,-.027),(.0124,-.027),(.0124,.027),(.0085,.027)]:
                    vertices.append((x,.045+radius*math.cos(a+da),.066+radius*math.sin(a+da)))
            for i in range(180):
                for j in range(4):faces.append((4*i+j,4*i+(j+1)%4,4*(i+1)+(j+1)%4,4*(i+1)+j))
            self.mesh('spiral_brush_vane',vertices,faces,'chassis',material,True)
        for x in (-.09,.09):self.ring('brush_end_bearing',(x,.045,.066),.011,.005,.003,'chassis','abs_graphite','x')
        self.tube('brush_service_frame',self.rounded_path((0,.045),.194,.043,.004,.0705),.0015,'chassis','abs_graphite',8,True)
        for x in (-.066,.066):
            self.box('brush_latch',(x,.022,.071),(.014,.008,.0025),'chassis','abs_graphite',.001)
            for j in range(4):self.box('latch_grip',(x-.0045+j*.003,.022,.0724),(.0007,.005,.0004),'chassis','tire_rubber',.0001)

    def caster(self):
        self.cylinder('caster_mount',(0,.132,.071),.022,.003,'chassis','abs_graphite',bevel=.001)
        self.ring('caster_swivel_seam',(0,.132,.073),.019,.018,.0008,'chassis','blade_rubber')
        self.cylinder('caster_wheel',(0,.132,.080),.0095,.010,'chassis','tire_rubber','x',.0015)
        for x in (-.007,.007):self.box('caster_fork',(x,.132,.077),(.003,.020,.012),'chassis','abs_graphite',.002)
        self.cylinder('caster_axle',(0,.132,.080),.002,.019,'chassis','steel_axle','x')

    def side_brush(self):
        center=Vector((-.102,.102,.073))
        self.cylinder('side_brush_mount',center,.016,.003,'chassis','abs_graphite',bevel=.001)
        bpy.ops.mesh.primitive_uv_sphere_add(segments=48,ring_count=20,radius=1,location=center+Vector((0,0,.003)))
        obj=bpy.context.object;obj.scale=(.012,.012,.005);bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
        self.finish(obj,'chassis','blue_polymer','side_brush_dome',True)
        self.screw(center.x,center.y,.0813)
        rng=random.Random(13);vertices=[];faces=[]
        for a in (math.radians(125),math.radians(245),math.radians(5)):
            points=[]
            for j in range(9):
                r=.010+j*.0036;t=a+j*.04
                points.append(center+Vector((math.cos(t)*r,math.sin(t)*r,-.001*j/8)))
            self.tube('side_brush_arm',points,.0017,'chassis','blade_rubber',8)
            for j in range(65):
                base=points[-1]+Vector((rng.uniform(-.002,.002),rng.uniform(-.002,.002),rng.uniform(-.0005,.0005)))
                t=a+.32+rng.uniform(-.13,.13);length=rng.uniform(.018,.027)
                end=base+Vector((length*math.cos(t),length*math.sin(t),-.001))
                side=Vector((-math.sin(t),math.cos(t),0))*.000075
                k=len(vertices);vertices.extend([base-side,base+side,end+side*.3,end-side*.3]);faces.append((k,k+1,k+2,k+3))
        self.mesh('side_brush_nylon',vertices,faces,'chassis','nylon_bristle')

    def chassis(self):
        self.hide([o.name for o in list(bpy.data.objects) if o.name.startswith(('chassis__wheel_','chassis__tread_','chassis__side_brush_'))])
        self.hide(['chassis__caster','chassis__main_brush','chassis__rim'])
        # Injection-moulded ivory side shell and narrow bumper/panel gaps.
        self.ring('ivory_side_shell',(0,0,.029),.17535,.173,.042,'chassis','abs_ivory',segments=256)
        self.ring('case_split_line',(0,0,.052),.1755,.174,.0008,'chassis','blade_rubber',segments=256)
        self.ring('upper_shell_lip',(0,0,.054),.17545,.1738,.002,'chassis','abs_ivory',segments=256)
        for x in (-.125,.125):self.tire(x)
        self.main_brush();self.caster();self.side_brush()
        # Removable covers, moulded lips and fasteners provide true parallax.
        self.box('battery_cover_gap',(0,-.003,.0703),(.107,.043,.0008),'chassis','blade_rubber',.003)
        self.box('battery_cover',(0,-.003,.0708),(.105,.041,.001),'chassis','abs_graphite',.003)
        for x,y in [(-.046,-.016),(.046,-.016),(-.144,.084),(.144,.084),(-.056,.145),(.056,.145),(-.132,-.103),(.132,-.103),(-.059,-.146),(.059,-.146),(-.104,.067),(.104,.067)]:self.screw(x,y)
        self.box('rating_label',(0,.093,.0707),(.085,.025,.00025),'chassis','label_black',.0015)
        self.text('label_title','ROBOT BENCH   /   SERVICE 01',(-.038,.099,.0709),.0024,'chassis','label_ink')
        self.text('label_small','ROLLER MODULE     /     MAINTENANCE\nMODEL RB-01        INSPECT BEFORE USE\nASSEMBLY REFERENCE   -   NOT OEM CAD',(-.038,.094,.0709),.0016,'chassis','label_ink')
        for i in range(24):self.box('label_barcode',(.023+i*.0006,.087,.07094),(.00022 if i%3 else .0004,.006,.000015),'chassis','label_ink',0)
        # Glossy optical windows sit inside separate elastomer bezels.
        for x,y,w,h in [(0,-.142,.031,.014),(.093,-.123,.018,.029),(-.140,.051,.012,.025),(.140,.051,.012,.025)]:
            self.box('sensor_bezel',(x,y,.0711),(w+.004,h+.004,.0015),'chassis','blade_rubber',.004)
            self.box('optical_window',(x,y,.0721),(w,h,.001),'chassis','sensor_glass',.003)
            self.box('sensor_internal',(x,y,.0727),(w*.6,h*.40,.00012),'chassis','smoked_lens',.001)
        for x in (-.021,.021):
            self.box('contact_recess',(x,-.113,.0707),(.017,.025,.001),'chassis','blade_rubber',.003)
            self.box('charging_contact',(x,-.113,.0714),(.011,.019,.0008),'chassis','steel_axle',.002)
        # A small exhaust grille, each slat distinct from the matte recess.
        self.box('exhaust_recess',(.075,.096,.0707),(.017,.036,.0007),'chassis','blade_rubber',.003)
        for j in range(9):self.box('exhaust_slat',(.075,.081+j*.0035,.0714),(.016,.0015,.001),'chassis','abs_graphite',.0005)

        # Real recesses in the surface, with heads seated below the deck.
        vertices=[];faces=[];n=40
        for x,y in self.screw_sites:
            base=len(vertices)
            for z in (.0687,.0710):
                for i in range(n):
                    a=i*2*math.pi/n;vertices.append((x+.0039*math.cos(a),y+.0039*math.sin(a),z))
            faces.append(tuple(base+i for i in range(n-1,-1,-1)))
            faces.append(tuple(base+n+i for i in range(n)))
            for i in range(n):faces.append((base+i,base+(i+1)%n,base+n+(i+1)%n,base+n+i))
        mesh=bpy.data.meshes.new('Screw recess cutters');mesh.from_pydata(vertices,[],faces);mesh.update()
        cutter=bpy.data.objects.new('Screw recess cutters',mesh);bpy.context.collection.objects.link(cutter)
        host=bpy.data.objects['chassis__housing']
        modifier=host.modifiers.new('Actual screw recesses','BOOLEAN');modifier.operation='DIFFERENCE';modifier.solver='EXACT';modifier.object=cutter
        bpy.context.view_layer.update();graph=bpy.context.evaluated_depsgraph_get()
        baked=bpy.data.meshes.new_from_object(host.evaluated_get(graph),preserve_all_data_layers=True,depsgraph=graph)
        host.modifiers.clear();host.data=baked
        bpy.data.objects.remove(cutter,do_unlink=True)
        self.hidden.append('chassis__housing')
        self.finish(host,'chassis','abs_graphite','refined_housing',False)
        for face in host.data.polygons:
            face.use_smooth=abs(face.normal.z)<.98
        host.data.use_auto_smooth=True;host.data.auto_smooth_angle=math.radians(38)

    def service_parts(self):
        for x in [-.124+i*.018 for i in range(15)]:
            self.box('scraper_moulded_rib',(x,0,.0095),(.0012,.006,.001),'scraper','abs_ivory',.0003)
        for x in (-.128,.128):self.box('scraper_clip',(x,.001,.011),(.009,.006,.003),'scraper','abs_ivory',.0007)
        for x in (-.1302,.1302):self.ring('roller_end_seal',(x,0,0),.0189,.0064,.0008,'roller','abs_ivory','x')
        self.ring('cap_parting_seam',(.0001,0,0),.0196,.0178,.0007,'end_cap','blade_rubber','x')
        self.ring('cap_moulded_ring',(-.0003,0,0),.016,.0145,.001,'end_cap','abs_ivory','x')
        self.cylinder('cap_bearing',(-.001,0,0),.006,.001,'end_cap','steel_axle','x')
        for a in range(0,360,60):
            t=math.radians(a)
            self.tube('cap_radial_rib',[(-.0008,.007*math.cos(t),.007*math.sin(t)),(-.0008,.014*math.cos(t),.014*math.sin(t))],.0006,'end_cap','abs_ivory',6)

    def droplet(self, body, x,y,z, filled=False):
        # Rounded teardrop icon, not the old cyan cylinder.
        p=[(0,.006),(-.0042,.0003),(-.0045,-.002),(-.0033,-.0048),(0,-.006),(.0033,-.0048),(.0045,-.002),(.0042,.0003)]
        points=[(x+a,y+b,z) for a,b in p]
        self.tube('water_drop_icon',points,.00038,body,'label_ink',8,True)
        if filled:self.mesh('filled_drop',points,[tuple(range(len(points)))],body,'label_ink')

    def station(self):
        self.hide(['water_tank_lid__water_mark','tank_lid_latch_coarse'])
        # Wider moulding radii soften the CAD-sharp top edges without changing fit.
        for name in ['station__housing','station__other_lid','water_tank_lid__lid_with_finger_recess','water_tank__reservoir']:
            obj=bpy.data.objects.get(name)
            if obj:
                modifier=obj.modifiers.get('Submillimetre visual edge radius')
                modifier.width=.0012 if 'reservoir' in name else .002;modifier.segments=4
                if 'reservoir' in name:
                    # Flat optical panels must not interpolate corner normals across
                    # CAD triangles: that would bend the visible waterline.
                    for face in obj.data.polygons:
                        face.use_smooth=max(abs(v) for v in face.normal)<.999
        self.box('station_front_seam',(0,-.1355,.231),(.314,.001,.166),'station','blade_rubber',.009)
        self.box('station_service_panel',(0,-.1361,.232),(.310,.002,.162),'station','station_graphite',.008)
        self.box('front_status_bezel',(0,-.1373,.264),(.035,.0005,.003),'station','blade_rubber',.001)
        self.box('front_status_indicator',(0,-.1376,.264),(.018,.0001,.0007),'station','label_ink',.0002)
        self.text('station_identity','ROBOT BENCH',(-.027,-.1373,.213),.005,'station','label_ink',(math.pi/2,0,0))
        self.box('wash_tray',(0,-.075,.015),(.284,.205,.006),'station','blade_rubber',.006)
        for i in range(25):
            self.box('tray_drain_rib',(-.132+i*.011,-.074,.019),(.003,.188,.003),'station','abs_graphite',.001)
        for x in (-.12,.12):self.box('docking_guide',(x,-.035,.027),(.009,.125,.013),'station','abs_graphite',.003)
        for x in (-.03,.03):self.box('dock_contact',(x,.049,.055),(.012,.003,.020),'station','steel_axle',.001)
        self.droplet('water_tank_lid',0,.030,.01235)
        self.droplet('station',-.080,.030,.32225,True)
        for body,cx,z in [('water_tank_lid',0,-.0004),('station',-.080,.3096)]:
            self.tube('lid_gasket',self.rounded_path((cx,0),.144,.234,.006,z),.00055,body,'blade_rubber',8,True)
        # Blow-moulded reservoir ribs, base seam, and a faint parting line.
        for x in (-.0726,.0726):
            for y in (-.077,.077):
                self.box('reservoir_stiffener',(x,y,.081),(.0017,.005,.147),'water_tank','tank_polymer',.0007)
        self.tube('reservoir_base_seam',self.rounded_path((0,0),.1452,.2352,.006,.014),.0004,'water_tank','tank_polymer',6,True)
        self.box('tank_mould_parting_line',(0,-.11765,.081),(.00055,.0003,.145),'water_tank','tank_polymer',.0001)
        self.text('reservoir_level','MAX',(.07355,-.065,.133),.004,'water_tank','label_black',(math.pi/2,0,math.pi/2))
        for z in (.045,.09,.13):
            self.box('reservoir_level_tick',(.0735,-.057,z),(.00012,.012,.0005),'water_tank','label_black',.00005)
        self.tank_clip()
        self.liquid()

    def tank_clip(self):
        """Photo-informed outer flap and translucent catch; mechanics separate.

        The supplied close-up shows a broad dark flap with an oblong window.
        Dimensions and hidden hinge construction are illustrative.
        """
        outer=self.rounded_path((0,.1425),.043,.049,.004,0)
        opening=self.rounded_path((0,.131),.026,.0065,.0024,0)
        rings=[(outer,.0735),(outer,.0768),(opening,.0768),(opening,.0735)]
        vertices=[(x-.074,y,z-.1645) for path,x in rings for y,z,_ in path]
        n=len(outer);faces=[]
        for layer in range(4):
            for i in range(n):
                j=(i+1)%n;k=(layer+1)%4
                faces.append((layer*n+i,layer*n+j,k*n+j,k*n+i))
        flap=self.mesh('reservoir_latch_flap',vertices,faces,'tank_lid_latch','tank_lid')
        bevel=flap.modifiers.new('Rounded latch edges','BEVEL');bevel.width=.0006;bevel.segments=3
        for y in (-.015,.015):
            self.box('reservoir_latch_root',(.074,y,.0005),(.004,.009,.007),'water_tank_lid','tank_lid',.001)
        self.box('reservoir_latch_catch',(.0754,0,.131),(.006,.024,.004),'water_tank','tank_polymer',.0017)

    def liquid(self):
        """Closed static water mesh inside the existing hollow reservoir.

        All dimensions are metres. A flat centre and raised edge model a small
        meniscus; this is a visual depth setting, not a fluid simulation.
        """
        if self.water_fill<=0:return
        bottom=.0042
        level=bottom+(.161-bottom)*self.water_fill
        # The CAD cavity is 137 x 227 mm with 3 mm rounded corners. Leave a
        # 0.15 mm clearance so the liquid never intersects its optical walls.
        rings=[
            self.rounded_path((0,0),.1367,.2267,.00285,bottom),
            self.rounded_path((0,0),.1367,.2267,.00285,level+.00065),
            self.rounded_path((0,0),.1359,.2259,.00245,level+.00016),
            self.rounded_path((0,0),.1337,.2237,.00135,level),
        ]
        n=len(rings[0]);vertices=[p for ring in rings for p in ring]
        faces=[tuple(reversed(range(n)))]
        for layer in range(len(rings)-1):
            for i in range(n):
                j=(i+1)%n
                faces.append((layer*n+i,layer*n+j,(layer+1)*n+j,(layer+1)*n+i))
        faces.append(tuple(range(3*n,4*n)))
        obj=self.mesh('reservoir_water',vertices,faces,'water_tank','clear_water')
        obj['simulation_role']='static_visual_liquid_no_mass_or_collisions'
        obj['fill_depth_fraction']=self.water_fill
        obj['surface_height_local_m']=level
        # The large cap stays perfectly planar; only the small meniscus bends.
        for face in obj.data.polygons:
            face.use_smooth=face.index>n and face.index<len(faces)-1


def build_details(bodies, materials, cube, water_fill=.60):
    d=Details(bodies,materials,cube,water_fill=water_fill)
    d.chassis();d.service_parts();d.station()
    return d


def export_mujoco_details(details, directory):
    """Bake only the manufactured details, excluding heavy cosmetic cloth pile."""
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    bpy.context.view_layer.update();depsgraph=bpy.context.evaluated_depsgraph_get()
    groups={}
    for obj in details.objects:
        if obj.type!='MESH':continue
        material=obj.data.materials[0].name
        key=(obj.parent.name,material)
        group=groups.setdefault(key,{'vertices':[],'uv':[],'faces':[]})
        evaluated=obj.evaluated_get(depsgraph);mesh=evaluated.to_mesh();mesh.calc_loop_triangles()
        transform=obj.parent.matrix_world.inverted()@obj.matrix_world
        start=len(group['vertices'])
        group['vertices'].extend([tuple(transform@v.co) for v in mesh.vertices])
        uv=mesh.uv_layers.get('UVMap')
        for triangle in mesh.loop_triangles:
            first=len(group['uv'])
            group['uv'].extend([tuple(uv.data[i].uv) if uv else (0,0) for i in triangle.loops])
            group['faces'].append([(start+v+1,first+j+1) for j,v in enumerate(triangle.vertices)])
        evaluated.to_mesh_clear()
    spec={'revision':3,'units':'m','role':'visual_only','water_fill_depth_fraction':details.water_fill,'hidden_components':details.hidden,'meshes':[],'materials':{}}
    for (body,material),group in groups.items():
        name='detail__'+body+'__'+material
        with (directory/(name+'.obj')).open('w') as f:
            for p in group['vertices']:f.write('v '+' '.join(f'{v:.9g}' for v in p)+'\n')
            for p in group['uv']:f.write('vt '+' '.join(f'{v:.8g}' for v in p)+'\n')
            for face in group['faces']:f.write('f '+' '.join(f'{v}/{uv}' for v,uv in face)+'\n')
        mat=details.materials[material];bsdf=mat.node_tree.nodes.get('Principled BSDF')
        # Display RGB for MuJoCo; Blender shader values are linear.
        linear=bsdf.inputs['Base Color'].default_value[:3]
        srgb=lambda x:12.92*x if x<=.0031308 else 1.055*x**(1/2.4)-.055
        spec['materials'][material]={'color':[srgb(v) for v in linear], 'roughness':bsdf.inputs['Roughness'].default_value,'metallic':bsdf.inputs['Metallic'].default_value,'preview_alpha':mat.get('preview_alpha',1.)}
        spec['meshes'].append({'name':name,'body':body,'material':material,'file':name+'.obj','vertices':len(group['vertices'])})
    (directory/'manifest.json').write_text(json.dumps(spec,indent=2)+'\n')
    return {'manufactured_objects':len(details.objects),'mujoco_visual_meshes':len(groups),'hidden_coarse_components':len(details.hidden)}
