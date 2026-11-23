#!/usr/bin/env python3
"""Author Aqaba's meshes in Blender; export local SDF/Collada for Ogre2.

blender -b --factory-startup --python author_aqaba.py -- --output PATH
All input geometry and photographed surfaces are bundled in aqaba_source.
"""
from __future__ import annotations

import argparse
import json
import math
import random
import shutil
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import bpy
from mathutils import Matrix, Vector
from mathutils.geometry import tessellate_polygon

ROOT = Path(__file__).resolve().parent
PALETTE = {'concrete': (.53,.50,.44), 'asphalt': (.8,.8,.8), 'sand': (.86,.80,.69),
           'rubble': (.66,.62,.55), 'trim': (.58,.56,.51), 'dark': (.055,.058,.06),
           'glass': (.095,.16,.19), 'rubber': (.035,.032,.029), 'steel': (.27,.29,.29),
           'chrome': (.63,.65,.65), 'paint': (.68,.64,.50), 'red': (.38,.035,.02),
           'lamp': (.84,.79,.63), 'wood': (.24,.16,.09), 'awning': (.31,.35,.29), 'foliage': (.23,.29,.15),
           'roadpaint': (.71,.68,.57), 'roof': (.48,.46,.41), 'ground': (1,1,1), 'ruined': (.8,.78,.73),
           'fighter': (1,1,1), 'pistol': (1,1,1), 's400_wheel': (1,1,1), 's400_body1': (1,1,1),
           's400_glass': (1,1,1), 's400_body2': (1,1,1), 's400sam_truck': (1,1,1), 's400sam_rockets': (1,1,1),
           **{f'soldier_{n}': (1,1,1) for n in ('head','helmet','plate','gloves','pouches','boots','jacket','pants')},
           'soldier_glasses': (.015,.015,.014)}
for i, color in enumerate(((.70,.66,.58),(.62,.60,.55),(.78,.73,.63),(.65,.62,.58),
                           (.73,.70,.65),(.58,.57,.53),(.76,.71,.64),(.68,.65,.59))):
    PALETTE[f'wall{i}'] = color


class Part:
    """One material batch; UVs are in physical meters unless explicitly supplied."""
    def __init__(self):
        self.vertices, self.normals, self.uv = [], [], []

    def triangle(self, points, uv=None, normals=None):
        a,b,c = map(Vector, points)
        cross = (b-a).cross(c-a)
        if cross.length < 1e-8:
            return
        normal = cross.normalized()
        if uv is None:
            axis = max(range(3), key=lambda k: abs(normal[k]))
            axes = [k for k in range(3) if k != axis]
            uv = [(p[axes[0]]/3, p[axes[1]]/3) for p in points]
        self.vertices.extend(tuple(p) for p in points)
        self.normals.extend(tuple(n) for n in (normals or [normal]*3))
        self.uv.extend(uv)

    def quad(self, points, uv=None, normals=None):
        for indices in ((0,1,2),(0,2,3)):
            self.triangle([points[i] for i in indices],
                          [uv[i] for i in indices] if uv else None,
                          [normals[i] for i in indices] if normals else None)

    def box(self, center, size, yaw=0, faces=(0,1,2,3,4,5)):
        cx,cy,cz = center; sx,sy,sz = (v/2 for v in size)
        co,si = math.cos(yaw),math.sin(yaw)
        points = [(cx+co*x-si*y,cy+si*x+co*y,cz+z)
                  for x,y,z in ((-sx,-sy,-sz),(sx,-sy,-sz),(sx,sy,-sz),(-sx,sy,-sz),
                                (-sx,-sy,sz),(sx,-sy,sz),(sx,sy,sz),(-sx,sy,sz))]
        sides=((0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7))
        for index in faces:
            self.quad([points[i] for i in sides[index]])

    def tube(self, a, b, radius, sides=16, r2=None):
        a,b = Vector(a),Vector(b); axis=(b-a).normalized()
        u=axis.cross(Vector((0,0,1)) if abs(axis.z)<.9 else Vector((0,1,0))).normalized()
        v=axis.cross(u); rings=[]; normals=[]
        for i in range(sides):
            n=math.cos(i*math.tau/sides)*u+math.sin(i*math.tau/sides)*v
            normals.append(n); rings.append((a+radius*n,b+(radius if r2 is None else r2)*n))
        for i in range(sides):
            j=(i+1)%sides
            self.quad([rings[i][0],rings[j][0],rings[j][1],rings[i][1]],
                      normals=[normals[i],normals[j],normals[j],normals[i]])
            self.triangle([a,rings[j][0],rings[i][0]])
            self.triangle([b,rings[i][1],rings[j][1]])

    def surface(self, triangles, z, flip=False):
        for tri in triangles:
            points=[(x,y,z) for x,y in tri]
            self.triangle(points[::-1] if flip else points)

    def beveled_box(self, center, size, radius=.05, segments=3):
        bpy.ops.mesh.primitive_cube_add(size=1, location=center)
        obj=bpy.context.object; obj.scale=size
        bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
        modifier=obj.modifiers.new('edge radii','BEVEL'); modifier.width=radius;modifier.segments=segments
        obj.modifiers.new('weighted normals','WEIGHTED_NORMAL')
        evaluated=obj.evaluated_get(bpy.context.evaluated_depsgraph_get()); mesh=evaluated.to_mesh()
        mesh.calc_loop_triangles()
        for tri in mesh.loop_triangles:
            points=[obj.matrix_world @ mesh.vertices[i].co for i in tri.vertices]
            normals=[mesh.corner_normals[i].vector for i in tri.loops]
            self.triangle(points,normals=normals)
        evaluated.to_mesh_clear(); bpy.data.objects.remove(obj,do_unlink=True)

    def write(self, path):
        count=len(self.vertices)
        f=lambda values: ' '.join(f'{v:.6f}' for row in values for v in row)
        sources=[]
        for name,values,stride,params in [('positions',self.vertices,3,'XYZ'),('normals',self.normals,3,'XYZ'),('uv',self.uv,2,'ST')]:
            sources.append(f'<source id="{name}"><float_array id="{name}-array" count="{count*stride}">{f(values)}</float_array>'
                           f'<technique_common><accessor source="#{name}-array" count="{count}" stride="{stride}">'
                           + ''.join(f'<param name="{p}" type="float"/>' for p in params)+'</accessor></technique_common></source>')
        path.write_text('<?xml version="1.0"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
                        '<asset><created>2026-11-18T00:00:00Z</created><modified>2026-11-18T00:00:00Z</modified><unit meter="1" name="meter"/><up_axis>Z_UP</up_axis></asset>'
                        '<library_geometries><geometry id="mesh"><mesh>'+''.join(sources)+
                        '<vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices>'
                        f'<triangles count="{count//3}"><input semantic="VERTEX" source="#vertices" offset="0"/>'
                        '<input semantic="NORMAL" source="#normals" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>'
                        '<p>'+' '.join(f'{i} {i} {i}' for i in range(count))+'</p></triangles></mesh></geometry></library_geometries>'
                        '<library_visual_scenes><visual_scene id="Scene"><node id="node"><instance_geometry url="#mesh"/></node></visual_scene></library_visual_scenes>'
                        '<scene><instance_visual_scene url="#Scene"/></scene></COLLADA>')


def pickup():
    parts=defaultdict(Part)
    p=parts['paint']; dark=parts['dark']; steel=parts['steel']; chrome=parts['chrome']
    dark.beveled_box((0,0,.58),(4.9,1.52,.23),.07)
    p.beveled_box((.25,0,.99),(2.05,1.82,.64),.12,5)
    p.beveled_box((1.72,0,1.17),(1.45,1.78,.44),.10,5)
    p.beveled_box((-.02,0,1.99),(1.65,1.65,.14),.09,5)
    # Sloped windscreen and cab rear; thin pillars preserve the glazing silhouette.
    windshield=[(.78,-.78,1.96),(1.22,-.85,1.39),(1.22,.85,1.39),(.78,.78,1.96)]
    parts['glass'].quad(windshield)
    p.beveled_box((-.80,0,1.63),(.14,1.77,.68),.04)
    parts['glass'].box((-.878,0,1.72),(.015,1.29,.35))
    for sign in (-1,1):
        y=sign*.86
        window=[(-.70,y,1.44),(.99,y,1.44),(.71,y,1.94),(-.70,y,1.94)]
        parts['glass'].quad(window if sign<0 else window[::-1])
        for x in (-.72,.05): p.box((x,y,1.68),(.07,.08,.54))
        p.tube((1.18,y,1.4),(.77,sign*.78,1.96),.045,12)
        chrome.box((.0,sign*.93,1.03),(1.65,.035,.04))
        for x in (-.42,.59):
            dark.box((x,sign*.927,1.26),(.20,.022,.035))
            dark.box((x-.3,sign*.926,.97),(.012,.012,.39))
        steel.tube((.85,y,1.45),(.85,sign*1.05,1.43),.025,10)
        dark.beveled_box((.85,sign*1.10,1.46),(.22,.15,.17),.04)
        chrome.box((-.02,sign*1.0,.62),(1.70,.15,.06))
    # Open ribbed bed: no solid box filling the cargo volume.
    p.box((-1.65,0,.99),(1.69,1.79,.16)); dark.box((-1.65,0,1.078),(1.57,1.55,.02))
    for y in (-.88,.88):
        p.beveled_box((-1.65,y,1.25),(1.76,.14,.43),.04)
        dark.box((-1.65,y,1.475),(1.77,.15,.035))
    for x in (-2.51,-.85): p.beveled_box((x,0,1.26),(.13,1.80,.43),.035)
    for y in [i*.115 for i in range(-6,7)]: steel.box((-1.65,y,1.095),(1.5,.025,.02))
    chrome.beveled_box((2.47,0,.68),(.20,1.90,.20),.06)
    chrome.beveled_box((-2.56,0,.64),(.17,1.91,.16),.035)
    dark.beveled_box((2.46,0,.99),(.03,.91,.26),.035)
    for z in (.90,.96,1.02,1.08): chrome.box((2.486,0,z),(.018,.85,.025))
    for y in (-.64,.64): parts['lamp'].beveled_box((2.47,y,1.08),(.055,.37,.22),.04)
    for y in (-.77,.77): parts['red'].box((-2.586,y,1.25),(.025,.18,.28))
    parts['lamp'].box((2.59,0,.73),(.02,.40,.10))
    dark.box((-2.59,0,.83),(.02,.37,.12))
    # Sculpted wheel-arch lips, tire sidewalls, tread blocks and alloy wheels.
    for x in (-1.65,1.65):
        steel.tube((x,-.90,.43),(x,.90,.43),.055,12)
        for sign in (-1,1):
            y=sign*.94
            for i in range(64):
                t0=i*math.tau/64;t1=(i+1)*math.tau/64
                for j in range(14):
                    q0=j*math.tau/14;q1=(j+1)*math.tau/14
                    points=[];normals=[]
                    for t,q in ((t0,q0),(t1,q0),(t1,q1),(t0,q1)):
                        radial=.335+.095*math.cos(q)
                        points.append((x+radial*math.cos(t),y+.125*math.sin(q),.43+radial*math.sin(t)))
                        normals.append((math.cos(q)*math.cos(t),math.sin(q),math.cos(q)*math.sin(t)))
                    parts['rubber'].quad(points[::-1],normals=normals[::-1])
                for side in (-1,1):
                    center=(x+.421*math.cos(t0),y+side*.055,.43+.421*math.sin(t0))
                    # Tangent-aligned blocks give the tire real tread at close range.
                    a=Vector(center); tangent=Vector((-math.sin(t0),0,math.cos(t0)))*.026
                    across=Vector((0,.042,0)); normal=Vector((math.cos(t0),0,math.sin(t0)))*.008
                    parts['rubber'].quad([a-tangent-across+normal,a-tangent+across+normal,a+tangent+across+normal,a+tangent-across+normal])
            chrome.tube((x,y-sign*.03,.43),(x,y+sign*.116,.43),.23,32)
            dark.tube((x,y+sign*.117,.43),(x,y+sign*.124,.43),.18,32)
            chrome.tube((x,y+sign*.125,.43),(x,y+sign*.145,.43),.085,20)
            for k in range(6):
                t=k*math.tau/6
                chrome.tube((x+.08*math.cos(t),y+sign*.132,.43+.08*math.sin(t)),
                            (x+.21*math.cos(t+.13),y+sign*.132,.43+.21*math.sin(t+.13)),.024,8)
            for i in range(32):
                t0=i*math.pi/32;t1=(i+1)*math.pi/32
                pts=[(x+r*math.cos(t),sign*.966,.43+r*math.sin(t))
                     for t,r in ((t0,.47),(t1,.47),(t1,.56),(t0,.56))]
                p.quad(pts if sign>0 else pts[::-1])
    # Fixed silhouette only: no articulation, firing or ballistics.
    steel.tube((-1.55,0,1.10),(-1.55,0,2.38),.055,16)
    for y in (-.52,.52): steel.tube((-1.55,y,1.10),(-1.55,0,1.80),.025,10)
    dark.beveled_box((-1.36,0,2.45),(.52,.14,.16),.02)
    steel.tube((-1.1,0,2.46),(-.25,0,2.46),.026,16)
    dark.tube((-.30,0,2.46),(-.20,0,2.46),.037,12)
    dark.box((-1.44,-.15,2.39),(.22,.17,.22))
    steel.tube((-1.60,0,2.45),(-1.84,0,2.38),.035,12)
    return parts


def baked_gltf(path, frame, to_gazebo, material, decimate=1.0):
    """Bake a skinned glTF at one animation frame into static batches, feet at z=0.

    ``material`` may return None to drop a mesh; ``decimate`` collapses meshes over 1500 faces.
    """
    before=set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(path))
    imported=[o for o in bpy.data.objects if o not in before]
    bpy.context.scene.frame_set(frame)
    for obj in imported:
        if decimate<1 and obj.type=='MESH' and len(obj.data.polygons)>1500: obj.modifiers.new('decimate','DECIMATE').ratio=decimate
    depsgraph=bpy.context.evaluated_depsgraph_get()
    parts=defaultdict(Part)
    for obj in imported:
        if obj.type!='MESH' or not obj.data.materials or material(obj.data.materials[0].name) is None: continue
        evaluated=obj.evaluated_get(depsgraph); mesh=evaluated.to_mesh(); mesh.calc_loop_triangles()
        matrix=to_gazebo@evaluated.matrix_world; rotation=matrix.to_3x3().normalized(); uv=mesh.uv_layers.active.data
        part=parts[material(obj.data.materials[0].name)]
        for tri in mesh.loop_triangles:
            part.triangle([matrix@mesh.vertices[i].co for i in tri.vertices],uv=[tuple(uv[i].uv) for i in tri.loops],
                          normals=[(rotation@mesh.corner_normals[i].vector).normalized() for i in tri.loops])
        evaluated.to_mesh_clear()
    for obj in imported: bpy.data.objects.remove(obj,do_unlink=True)
    floor=min(v[2] for part in parts.values() for v in part.vertices)
    for part in parts.values(): part.vertices=[(x,y,z-floor) for x,y,z in part.vertices]
    return parts


def fighter(source):
    """Bundled CC-BY character at its idle frame (frame 0 is a T-pose)."""
    # Source is in centimeters and faces -Y; Gazebo models face +X.
    return baked_gltf(source/'scene.gltf',24,Matrix.Rotation(math.pi/2,4,'Z')@Matrix.Scale(.01,4),
                      lambda name: 'fighter' if name=='thug1' else 'pistol')


def soldier(source):
    """Bundled CC-BY soldier at its idle pose, decimated; eyes sit behind the opaque sunglasses."""
    names={'Mark_HeadMasked':'soldier_head','Mark_Helmet1':'soldier_helmet','Mark_Plate_1':'soldier_plate',
           'Mark_Gloves_1':'soldier_gloves','Mark_Pouches_1':'soldier_pouches','Mark_SunGlusses_Glus':'soldier_glasses',
           'Mark_Boots_2':'soldier_boots','Mark_Kitel_1':'soldier_jacket','Mark_Pants_1':'soldier_pants'}
    # Source is in metres and faces -Y; Gazebo models face +X.
    return baked_gltf(source/'scene.gltf',1,Matrix.Rotation(math.pi/2,4,'Z'),names.get,decimate=.2)


def s400(source):
    """Bundled CC-BY-NC S-400 radar truck; the rest pose has the mast raised and the cab facing +X."""
    names={'M_Radar_S400_Wheel':'s400_wheel','M_Radar_S400_Body_1':'s400_body1',
           'M_Radar_S400_Glass':'s400_glass','M_Radar_S400_Body_2':'s400_body2'}
    return baked_gltf(source/'scene.gltf',0,Matrix.Identity(4),names.__getitem__)


def s400_launcher(source):
    """Bundled CC-BY-NC S-400 launcher (tubes raised), centred, tractor cab toward +X."""
    # Source is in centimetres with the trailer axis at 37.76 deg and the tubes at its far end.
    names={'M_S400_01_01_Truck':'s400sam_truck','M_S400_01_01_Rockets':'s400sam_rockets'}
    parts=baked_gltf(source/'scene.gltf',0,Matrix.Rotation(math.radians(142.24),4,'Z')@Matrix.Scale(.01,4),names.__getitem__)
    xs,ys,_=zip(*(v for part in parts.values() for v in part.vertices)); cx,cy=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
    for part in parts.values(): part.vertices=[(x-cx,y-cy,z) for x,y,z in part.vertices]
    return parts


def extent_collider(name, pose, vertices):
    """Pose-placed box around model-frame vertices (posed_collider centres on the pose)."""
    xs,ys,zs=zip(*vertices); cx,cy=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
    x,y,z,_,_,yaw=pose; co,si=math.cos(yaw),math.sin(yaw)
    return posed_collider(name,[x+co*cx-si*cy,y+si*cx+co*cy,z+min(zs),0,0,yaw],max(xs)-min(xs),max(ys)-min(ys),max(zs)-min(zs))


def material_xml(name, district='aqaba_district'):
    color=PALETTE[name]; text=' '.join(map(str,(*color,1)))
    role='plaster' if name=='ruined' else 'concrete' if name in ('roof','trim') else name
    maps=''
    if role=='ground':
        maps=f'<albedo_map>model://{district}/materials/textures/ground_albedo.jpg</albedo_map>'
    if name.startswith('wall'):
        maps=f'<albedo_map>model://{district}/materials/textures/{name}_albedo.jpg</albedo_map><normal_map>model://{district}/materials/textures/clean_plaster_normal.jpg</normal_map><roughness_map>model://{district}/materials/textures/clean_plaster_roughness.jpg</roughness_map>'
    if name=='paint':
        maps=f'<albedo_map>model://{district}/materials/textures/paint_albedo.jpg</albedo_map>'
    if name in ('fighter','pistol'):
        maps=f'<albedo_map>model://aqaba_fighter/materials/textures/{name}_albedo.jpg</albedo_map><normal_map>model://aqaba_fighter/materials/textures/{name}_normal.jpg</normal_map>'
    if name.startswith('s400_'):
        maps=''.join(f'<{tag}>model://aqaba_s400/materials/textures/{name}_{channel}.jpg</{tag}>'
                     for tag,channel in [('albedo_map','albedo'),('normal_map','normal'),('roughness_map','roughness')]
                     if channel!='normal' or name!='s400_glass')
    if name.startswith('soldier_') and name!='soldier_glasses':
        maps=f'<albedo_map>model://aqaba_soldier/materials/textures/{name}_albedo.jpg</albedo_map><normal_map>model://aqaba_soldier/materials/textures/{name}_normal.jpg</normal_map>'
    if name.startswith('s400sam_'):
        maps=''.join(f'<{tag}>model://aqaba_s400_launcher/materials/textures/{name}_{channel}.jpg</{tag}>'
                     for tag,channel in [('albedo_map','albedo'),('normal_map','normal')])
    if role in ('plaster','concrete','sand','asphalt','rubble'):
        for tag,channel in [('albedo_map','albedo'),('normal_map','normal'),('roughness_map','roughness')]:
            maps+=f'<{tag}>model://{district}/materials/textures/{role}_{channel}.jpg</{tag}>'
    return f'<material><ambient>{text}</ambient><diffuse>{text}</diffuse><specular>0.15 0.15 0.15 1</specular>' \
           f'<pbr><metal><metalness>{.7 if name in ("steel","chrome") else .35 if name=="paint" else 0}</metalness><roughness>{.13 if name in ("glass","soldier_glasses") else .35 if name=="paint" else .78}</roughness>{maps}</metal></pbr></material>'


def export_model(folder, name, batches, colliders, district='aqaba_district'):
    folder.mkdir(parents=True,exist_ok=True); (folder/'meshes').mkdir(exist_ok=True)
    visuals=[]; triangles=0
    for key,part in sorted(batches.items()):
        if not part.vertices: continue
        chunk,material=key if isinstance(key,tuple) else ('body',key)
        file=f'{chunk}_{material}.dae'; part.write(folder/'meshes'/file)
        triangles+=len(part.vertices)//3
        visuals.append(f'<visual name="{chunk}_{material}"><geometry><mesh><uri>model://{name}/meshes/{file}</uri></mesh></geometry>{material_xml(material,district)}</visual>')
    collisions=[]
    for i,c in enumerate(colliders):
        m=Part(); poly=c['polygon'];z0,z1=c['z_min'],c['z_max']
        if 'triangles' in c:
            m.surface(c['triangles'],z1);m.surface(c['triangles'],z0,flip=True)
        else:
            points=[Vector((x,y,z0)) for x,y in poly]
            tris=tessellate_polygon([points])
            for t in tris:
                m.triangle([(points[j].x,points[j].y,z1) for j in t]);m.triangle([points[j] for j in t[::-1]])
        for ring in [poly,*c.get('holes',[])]:
            for a,b in zip(ring,ring[1:]+ring[:1]): m.quad([(a[0],a[1],z0),(b[0],b[1],z0),(b[0],b[1],z1),(a[0],a[1],z1)])
        file=f'collision_{i}.dae';m.write(folder/'meshes'/file)
        ground=c['name']=='ground' or c['name'].startswith(('road_','sidewalk_'))
        collision_name=f'terrain_{c["name"]}' if ground else f'solid_{i}'
        collisions.append(f'<collision name="{collision_name}"><geometry><mesh><uri>model://{name}/meshes/{file}</uri></mesh></geometry></collision>')
    (folder/'model.sdf').write_text(f'<sdf version="1.9"><model name="{name}"><static>true</static><link name="structure">'+''.join(visuals+collisions)+'</link></model></sdf>')
    (folder/'model.config').write_text(f'<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><author><name>CatSwarm</name></author><description>Original Aqaba reference-world asset.</description></model>')
    return triangles,len(visuals)


def street_prop(kind):
    """Original low-poly street furniture, in metres with its base at z=0."""
    parts=defaultdict(Part)
    if kind=='lamp':
        parts['concrete'].box((0,0,.09),(.38,.38,.18))
        parts['steel'].tube((0,0,.18),(0,0,4.9),.065,12,r2=.04)
        parts['steel'].tube((0,0,4.85),(.36,0,5.08),.04,10)
        parts['dark'].box((.36,0,5.10),(.9,.38,.12))
        parts['lamp'].box((.36,0,5.033),(.74,.27,.014))
    elif kind=='bench':
        for x in (-.68,.68):
            parts['steel'].box((x,0,.24),(.08,.58,.48))
            parts['steel'].box((x,.25,.65),(.06,.06,.65))
        for y in (-.22,-.07,.08,.23):
            parts['wood'].box((0,y,.49),(1.8,.12,.065))
        for z in (.68,.85):
            parts['wood'].box((0,.26,z),(1.8,.065,.13))
    elif kind=='bin':
        parts['dark'].box((0,0,.08),(.44,.44,.16))
        parts['awning'].box((0,0,.48),(.52,.48,.72))
        parts['dark'].box((0,-.246,.76),(.34,.012,.16))
        parts['steel'].box((0,0,.91),(.58,.54,.08))
        for x in (-.28,.28):
            parts['steel'].tube((x,0,.66),(x,0,.80),.025,8)
    elif kind=='cabinet':
        parts['concrete'].box((0,0,.10),(1.1,.65,.20))
        parts['steel'].box((0,0,.81),(.94,.49,1.22))
        parts['trim'].box((0,0,1.45),(1.04,.59,.06))
        for x in (-.235,.235):
            parts['dark'].box((x,-.25,.84),(.445,.012,1.08))
            parts['steel'].box((x,-.26,.84),(.42,.014,1.05))
            parts['dark'].box((x+.12,-.275,.86),(.025,.025,.13))
            for z in (.45,.52,.59):
                parts['dark'].box((x,-.273,z),(.30,.012,.018))
    elif kind=='planter':
        for sign in (-1,1):
            parts['concrete'].box((sign*.45,0,.25),(.12,1.02,.50))
            parts['concrete'].box((0,sign*.45,.25),(.78,.12,.50))
        parts['sand'].box((0,0,.41),(.78,.78,.08))
        for i in range(14):
            angle=i*math.tau/14
            co,si=math.cos(angle),math.sin(angle)
            reach=.58 if i%2 else .72
            leaf=[(0,0,.45),(.32*co-.08*si,.32*si+.08*co,1.0),
                  (reach*co,reach*si,1.12 if i%2 else .82),
                  (.32*co+.08*si,.32*si-.08*co,1.0)]
            parts['foliage'].quad(leaf);parts['foliage'].quad(leaf[::-1])
    elif kind=='drums':
        for x,y in ((-.38,-.12),(.38,.12)):
            parts['awning'].tube((x,y,.02),(x,y,.88),.29,16)
            for z in (0,.22,.65,.88):
                parts['steel' if z in (.22,.65) else 'dark'].tube(
                    (x,y,z),(x,y,z+.02),.305,12)
            parts['dark'].tube((x+.15,y,.88),(x+.15,y,.905),.035,8)
    elif kind=='dumpster':
        for x in (-.68,.68):
            for y in (-.34,.34):
                parts['dark'].tube((x,y-.055,.11),(x,y+.055,.11),.11,12)
                parts['steel'].box((x,y,.20),(.08,.08,.18))
        parts['awning'].box((0,0,.68),(1.8,.92,.86))
        parts['steel'].box((0,0,1.10),(1.86,.98,.06))
        parts['dark'].box((0,0,1.17),(1.94,1.04,.08))
        for x in (-.72,-.36,0,.36,.72):
            parts['awning'].box((x,0,1.225),(.05,.94,.03))
        for x in (-.96,.96):
            parts['steel'].tube((x,-.20,.85),(x,.20,.85),.025,8)
    elif kind=='spool':
        for z in (0,.78):
            parts['wood'].tube((0,0,z),(0,0,z+.08),.58,20)
        parts['dark'].tube((0,0,.08),(0,0,.78),.43,20)
        for z in (.18,.32,.46,.60,.74):
            parts['steel'].tube((0,0,z),(0,0,z+.012),.435,16)
        parts['dark'].tube((0,0,.86),(0,0,.87),.07,8)
        for i in range(6):
            angle=i*math.tau/6;x,y=.46*math.cos(angle),.46*math.sin(angle)
            parts['steel'].tube((x,y,.86),(x,y,.875),.018,6)
    elif kind in ('pallets','crates'):
        for z in (.0,.17):
            for x in (-.48,0,.48):
                parts['wood'].box((x,0,z+.065),(.12,1.0,.13))
            for y in (-.42,-.21,0,.21,.42):
                parts['wood'].box((0,y,z+.145),(1.2,.15,.03))
        if kind=='crates':
            for x,y,z in ((-.30,0,.32),(.30,0,.32),(-.10,.04,.86)):
                parts['dark'].box((x,y,z+.26),(.54,.75,.50))
                for h in (.06,.19,.32,.45):
                    for sign in (-1,1):
                        parts['wood'].box((x,y+sign*.39,z+h),(.56,.035,.11))
                        parts['wood'].box((x+sign*.29,y,z+h),(.035,.80,.11))
                parts['wood'].box((x,y,z+.53),(.60,.82,.04))
                for side in (-.20,.20):
                    parts['steel'].box((x+side,y,z+.555),(.025,.83,.012))
    else:
        raise ValueError(f'Unknown street prop kind: {kind}')
    return parts


def district(layout):
    batches=defaultdict(Part); colliders=[]
    xmin,ymin,xmax,ymax=layout['bounds_enu']
    batches[('horizon','sand')].quad([(-1600,-1600,-.08),(1600,-1600,-.08),(1600,1600,-.08),(-1600,1600,-.08)])
    batches[('ground','ground')].quad([(xmin,ymin,0),(xmax,ymin,0),(xmax,ymax,0),(xmin,ymax,0)],uv=[(0,0),(1,0),(1,1),(0,1)])
    colliders.append({'name':'ground','polygon':[[xmin,ymin],[xmax,ymin],[xmax,ymax],[xmin,ymax]],'z_min':-.25,'z_max':0})
    for i,surface in enumerate(layout['road_surfaces']):
        batches[('roads','asphalt')].surface(surface['triangles'],.012)
        colliders.append({'name':f'road_{i}',**surface,'z_min':0,'z_max':.012})
    for i,surface in enumerate(layout['sidewalk_surfaces']):
        batches[('curbs','concrete')].surface(surface['triangles'],.14)
        colliders.append({'name':f'sidewalk_{i}',**surface,'z_min':0,'z_max':.14})
        for ring in [surface['polygon'],*surface['holes']]:
            for a,b in zip(ring,ring[1:]+ring[:1]):
                batches[('curbs','concrete')].quad([(a[0],a[1],0),(b[0],b[1],0),(b[0],b[1],.14),(a[0],a[1],.14)])
    for index,building in enumerate(layout['buildings']):
        poly=building['polygon'];height=building['height_m'];floors=round(height/3.2)
        cx=sum(p[0] for p in poly)/len(poly);cy=sum(p[1] for p in poly)/len(poly)
        chunk=f'block_{int((cx-xmin)//90)}_{int((cy-ymin)//90)}'
        parts={key:batches[(chunk,key)] for key in PALETTE}
        wall=parts[f'wall{building["variant"]}']; trim=parts['trim']; dark=parts['dark']
        damaged='upper' in building
        top_triangles=[t for part in building['upper'] for t in part['triangles']] if damaged else building['triangles']
        base_height=height-3.2 if damaged else height
        colliders.append({'name':f'building_{building["osm_id"]}_{index}', 'polygon':poly,'z_min':0,'z_max':base_height+.12})
        if damaged:
            for n,t in enumerate(top_triangles):
                colliders.append({'name':f'upper_{index}_{n}','polygon':t,'z_min':base_height,'z_max':height+.12})
        for floor in range(floors+1):
            triangles=top_triangles if floor==floors else building['triangles']
            parts['roof'].surface(triangles,floor*3.2+.10)
            parts['roof'].surface(triangles,floor*3.2-.04,flip=True)
        sections=[(poly,list(range(floors-1)))] + [(part['polygon'],[floors-1]) for part in building['upper']] if damaged else [(poly,list(range(floors)))]
        edges=[(a,b,active) for section,active in sections for a,b in zip(section,section[1:]+section[:1])]
        for edge_index,(a,b,active_floors) in enumerate(edges):
            dx,dy=b[0]-a[0],b[1]-a[1]; length=math.hypot(dx,dy)
            if length<.1: continue
            ux,uy=dx/length,dy/length;nx,ny=uy,-ux;yaw=math.atan2(dy,dx)
            bays=max(1,round(length/(4.2+.22*(building['variant']%4)))); bay=length/bays
            def at(s,z,depth=0): return (a[0]+ux*s+nx*depth,a[1]+uy*s+ny*depth,z)
            cut_x=min(p[0] for p in poly)+(max(p[0] for p in poly)-min(p[0] for p in poly))*.62
            if damaged and active_floors==[floors-1] and abs(a[0]-cut_x)<.01 and abs(b[0]-cut_x)<.01:
                z=height-3.2
                for s in (0,length):
                    parts['concrete'].box(at(s,z+1.6),(.32,.32,3.2),yaw)
                    parts['steel'].tube(at(s,height),at(s+.15,height+.55),.012,6)
                parts['concrete'].box(at(length/2,height-.1),(length,.34,.22),yaw)
                continue
            for floor in active_floors:
                z=floor*3.2
                for j in range(bays):
                    s=(j+.5)*bay
                    opening=min(1.3+.12*(building['variant']%3) if floor else 2.0,bay*.63)
                    low,high=(.88,2.38) if floor else (.18,2.55)
                    wall.box(at(s,z+low/2,-.12),(bay,.24,low),yaw,faces=(2,1))
                    wall.box(at(s,z+(high+3.2)/2,-.12),(bay,.24,3.2-high),yaw,faces=(2,0))
                    side=(bay-opening)/2
                    for sign in (-1,1):
                        wall.box(at(s+sign*(opening+side)/2,z+(low+high)/2,-.12),(side,.24,high-low),yaw,faces=(2,3,5))
                    corners=[at(s-opening/2,z+low,-.22),at(s+opening/2,z+low,-.22),
                             at(s+opening/2,z+high,-.22),at(s-opening/2,z+high,-.22)]
                    pane=parts['glass'] if floor else parts['steel']
                    if damaged and (j+floor)%3==0: pane=dark
                    pane.quad(corners)
                    # Deep reveals plus a sill read as openings from oblique cameras.
                    for sign in (-1,1): trim.box(at(s+sign*(opening/2+.045),z+(low+high)/2,-.04),(.09,.30,high-low+.14),yaw,faces=(2,3,5))
                    for h in (low,high): trim.box(at(s,z+h,-.04),(opening+.18,.30,.09),yaw,faces=(2,0,1))
                    if floor:
                        trim.box(at(s,z+low-.06,.12),(opening+.30,.44,.10),yaw)
                        if (j+index)%5==0 and not damaged:
                            trim.box(at(s,z+low-.17,.55),(opening+.55,1.10,.13),yaw)
                            parts['steel'].tube(at(s-opening*.6,z+low+.65,1.05),at(s+opening*.6,z+low+.65,1.05),.025,8)
                            for k in range(5):
                                pos=s-opening*.6+k*opening*.3
                                parts['steel'].tube(at(pos,z+low-.1,1.05),at(pos,z+low+.65,1.05),.016,6)
                    else:
                        for h in [low+.15+k*.20 for k in range(11)]:
                            dark.box(at(s,z+h,-.20),(opening,.012,.014),yaw,faces=(2,))
                        if j%3==0:
                            parts['awning'].box(at(s,z+2.68,.37),(opening+.45,.88,.08),yaw)
            if floors-1 in active_floors:
                wall.box(at(length/2,height+.47,-.09),(length,.18,.72),yaw)
                trim.box(at(length/2,height+.85,-.09),(length+.06,.26,.09),yaw)
                # Edge solids preserve clear roof interiors while matching the visible cap.
                colliders.append(posed_collider(f'parapet_{index}_{edge_index}',
                    [*at(length/2,height+.11,-.09),0,0,yaw],length+.06,.26,.785))
        if top_triangles:
            t=max(top_triangles,key=lambda t:abs((t[1][0]-t[0][0])*(t[2][1]-t[0][1])-(t[2][0]-t[0][0])*(t[1][1]-t[0][1])))
            x=sum(p[0] for p in t)/3;y=sum(p[1] for p in t)/3
            parts['trim'].box((x,y,height+.2),(1.6,1.5,.20))
            dark.tube((x,y,height+.3),(x,y,height+1.35),.52,20)
            dark.tube((x,y,height+1.35),(x,y,height+1.47),.54,20,r2=.40)
            tank=posed_collider(f'roof_tank_{index}',[x,y,height+.2,0,0,0],1.1,1.1,1.27)
            colliders.append(tank)
            parts['steel'].tube((x+.48,y,height+.40),(x+.48,y,height+1.50),.035,8)
            if index%2:
                trim.box((x+1.5,y,height+.43),(1.0,.62,.65))
                for k in range(5): dark.box((x+1.5,y-.316,height+.20+k*.10),(.82,.015,.04))
            if index%3==0:
                parts['steel'].tube((x-.9,y,height),(x-.9,y,height+2.8),.025,8)
                parts['steel'].tube((x-1.6,y,height+2.6),(x-.2,y,height+2.6),.015,6)
            if index%2==0 and not damaged:
                wall.box((x-2.7,y,height+1.15),(2.2,2.4,2.1))
                parts['roof'].box((x-2.7,y,height+2.25),(2.4,2.6,.15))
                dark.box((x-2.7,y-1.21,height+1.0),(.72,.02,1.8))
                colliders.append(posed_collider(f'roof_access_{index}',[x-2.7,y,height+.1,0,0,0],2.4,2.6,2.23))
                parts['trim'].tube((x+1.8,y+1.6,height+.25),(x+1.8,y+1.6,height+1.1),.18,12)
        if damaged:
            rng=random.Random(index+710)
            debris_x=max(p[0] for p in poly)+2.5
            for k in range(24):
                x=debris_x+rng.uniform(-2,2); y=cy+rng.uniform(-3,3)
                z=rng.uniform(.18,.50)
                parts['rubble'].box((x,y,z),(rng.uniform(.5,1.9),rng.uniform(.4,1.3),z*2),rng.uniform(-math.pi,math.pi))
            colliders.append({'name':f'rubble_{index}','polygon':[[debris_x-3,cy-4],[debris_x+3,cy-4],[debris_x+3,cy+4],[debris_x-3,cy+4]],'z_min':0,'z_max':1.0})
    for prop in layout.get('props',[]):
        parts=street_prop(prop['kind'])
        pose=prop['pose'];x,y,z,_,_,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
        vertices=[v for part in parts.values() for v in part.vertices]
        colliders.append(extent_collider(prop['name'],pose,vertices))
        for material,part in parts.items():
            batch=batches[('street_props',material)]
            batch.vertices.extend((x+co*a-si*b,y+si*a+co*b,z+c) for a,b,c in part.vertices)
            batch.normals.extend((co*a-si*b,si*a+co*b,c) for a,b,c in part.normals)
            batch.uv.extend(part.uv)
    # Sparse skyline beyond the mapped patch prevents a floating-board horizon.
    rng=random.Random(310)
    for i in range(30):
        x=rng.uniform(xmin-90,xmax+90); y=rng.choice((ymin-60,ymax+60))+rng.uniform(-20,20)
        h=rng.uniform(6,17);w=rng.uniform(10,22)
        batches[('background',f'wall{i%8}')].box((x,y,h/2),(w,14,h))
        batches[('background','roof')].box((x,y,h+.12),(w+.3,14.3,.24))
    return batches,colliders


def sedan():
    p=defaultdict(Part)
    p['paint'].beveled_box((0,0,.82),(4.25,1.76,.65),.14,5)
    p['paint'].beveled_box((-.1,0,1.45),(2.15,1.52,.68),.16,5)
    p['glass'].quad([(.94,-.72,1.72),(1.30,-.78,1.15),(1.30,.78,1.15),(.94,.72,1.72)])
    for sign in (-1,1):
        for x in (-.60,.40): p['glass'].box((x,sign*.77,1.48),(.82,.018,.37))
        p['chrome'].box((0,sign*.89,.95),(3.3,.02,.025))
        for x in (-1.36,1.36):
            p['rubber'].tube((x,sign*.71,.35),(x,sign*.97,.35),.35,40)
            p['chrome'].tube((x,sign*.975,.35),(x,sign*.99,.35),.20,24)
    for y in (-.63,.63):
        p['lamp'].box((2.13,y,.94),(.03,.34,.17));p['red'].box((-2.13,y,.95),(.03,.30,.18))
    p['dark'].box((2.13,0,.86),(.035,.80,.19))
    return p


def posed_collider(name,pose,length,width,height):
    x,y,z,_,_,yaw=pose;co,si=math.cos(yaw),math.sin(yaw)
    return {'name':name,'polygon':[[x+co*a-si*b,y+si*a+co*b] for a,b in
            [(-length/2,-width/2),(length/2,-width/2),(length/2,width/2),(-length/2,width/2)]],
            'z_min':z,'z_max':z+height}


def build_scene(layout_path: Path, source_dir: Path, output_dir: Path, world_name: str='aqaba') -> dict:
    layout=json.loads(layout_path.read_text()); district_name=f'{world_name}_district'
    stage=output_dir/f'.{world_name}-staging';stage.mkdir(parents=True,exist_ok=True)
    models=stage/'models';models.mkdir(exist_ok=True)
    bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
    batches,colliders=district(layout)
    district_tris,visuals=export_model(models/district_name,district_name,batches,colliders,district_name)
    textures=models/district_name/'materials/textures';textures.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((source_dir/'materials.json').read_text())
    for role,asset in manifest.items():
        for channel,info in asset['files'].items():
            src=source_dir/info['path']
            if src.suffix!='.jpg': raise ValueError(f'Expected the verified JPEG source: {src}')
            shutil.copyfile(src,textures/f'{role}_{channel}.jpg')
    shutil.copyfile(source_dir/'textures'/layout.get('ground_texture','ground_albedo.jpg'),textures/'ground_albedo.jpg')
    for file in [*source_dir.glob('textures/wall*_albedo.jpg'),source_dir/'textures/paint_albedo.jpg']:
        shutil.copyfile(file,textures/file.name)
    vehicle=pickup();vehicle_local=[posed_collider('pickup_body',[0,0,0,0,0,0],5.25,2.15,2.6)]
    pickup_tris,pickup_visuals=export_model(models/'aqaba_pickup','aqaba_pickup',vehicle,vehicle_local)
    variant=models/'aqaba_pickup_olive';variant.mkdir(exist_ok=True)
    tree=ET.parse(models/'aqaba_pickup/model.sdf');tree.getroot().find('model').set('name','aqaba_pickup_olive')
    for visual in tree.findall('.//visual'):
        if visual.get('name').endswith('_paint'):
            for tag in ('ambient','diffuse'): visual.find('material/'+tag).text='.30 .34 .28 1'
            visual.find('material/pbr/metal').remove(visual.find('material/pbr/metal/albedo_map'))
    tree.write(variant/'model.sdf',encoding='unicode')
    config=ET.parse(models/'aqaba_pickup/model.config');config.getroot().find('name').text='aqaba_pickup_olive'
    config.write(variant/'model.config',encoding='unicode')
    car_tris,car_visuals=export_model(models/'aqaba_sedan','aqaba_sedan',sedan(),[posed_collider('car',[0,0,0,0,0,0],4.35,1.95,1.85)])
    pickups=[{'name':'aqaba_pickup_1','model':'aqaba_pickup','pose':[-74.03,86.52,.02,0,0,-.257]},
             {'name':'aqaba_pickup_2','model':'aqaba_pickup_olive','pose':[158.88,-99.96,.02,0,0,-2.5091]},
             # Group west of the drone spawn strip: two parked on the street, two in the open lot.
             {'name':'aqaba_pickup_3','model':'aqaba_pickup_olive','pose':[-9,10.6,.02,0,0,3.0666]},
             {'name':'aqaba_pickup_4','model':'aqaba_pickup','pose':[-16,11.1,.02,0,0,3.0666]},
             {'name':'aqaba_pickup_5','model':'aqaba_pickup','pose':[-9,-6,.02,0,0,1.75]},
             {'name':'aqaba_pickup_6','model':'aqaba_pickup_olive','pose':[-14,-9,.02,0,0,2.2]}]
    cars=[{'name':'aqaba_car_1','model':'aqaba_sedan','pose':[75.55,-72.42,.02,0,0,.1602]},
          {'name':'aqaba_car_2','model':'aqaba_sedan','pose':[-4.85,139.64,.02,0,0,-1.0802]}]
    fighter_tris,fighter_visuals=export_model(models/'aqaba_fighter','aqaba_fighter',fighter(source_dir/'fighter'),
                                              [posed_collider('fighter',[0,0,0,0,0,0],.6,.6,1.85)])
    fighter_textures=models/'aqaba_fighter/materials/textures';fighter_textures.mkdir(parents=True)
    for file in (source_dir/'fighter/textures').glob('*.jpg'): shutil.copyfile(file,fighter_textures/file.name)
    config=ET.parse(models/'aqaba_fighter/model.config')
    config.getroot().find('description').text=('Static idle pose of "terrorist" (https://sketchfab.com/3d-models/terrorist-ccce1abd9086451da3bed9ec30c82c37) '
                                               'by DJMaesen (https://sketchfab.com/bumstrum), CC-BY-4.0.')
    config.write(models/'aqaba_fighter/model.config',encoding='unicode')
    fighters=[{'name':f'aqaba_fighter_{i}','model':'aqaba_fighter','pose':[x,y,.012 if y>6 else 0,0,0,yaw]}
              for i,(x,y,yaw) in enumerate([(-9,8.4,-.3),(-11.9,9.1,2.6),(-6.6,-5.2,.2),(-11.6,-6.8,-1.0),(-12.5,-11.6,.9)],1)]
    radars=[]; soldiers=[]
    if world_name=='aqaba_small':
        # People guard the air defenses (radar ~(-63,18), launcher ~(-50,10)); three more watch the drone
        # line ~6 m west of the spawn. Poses below are in this world's frame.
        ox,oy=layout.get('origin_shift',[0,0]); here=lambda x,y,yaw,z=0: [x+ox,y+oy,z,0,0,yaw]
        soldiers=[{'name':f'aqaba_soldier_{i}','model':'aqaba_soldier','pose':here(*xy)}
                  for i,xy in enumerate([(-79,-12,0),(-78.5,-19,-.4),(-90,-13,math.pi/2),
                                         (-6,1,-.1),(-7.5,5,.15),(-5.5,9,-.3)],1)]
        # z lifts feet onto the road (1.2 cm) or sidewalk (14 cm).
        fighters=[{'name':f'aqaba_fighter_{i}','model':'aqaba_fighter','pose':here(*xy)}
                  for i,xy in enumerate([(-62.36,27.65,-1.6),(-59.86,28.15,-2.2),(-56.36,21.65,2.8,.012),
                                         (-53.36,26.65,-2.5,.14),(-44.72,19.01,3,.012)],1)]
        soldier_tris,soldier_visuals=export_model(models/'aqaba_soldier','aqaba_soldier',soldier(source_dir/'soldier'),
                                                  [posed_collider('soldier',[0,0,0,0,0,0],.6,.6,1.85)])
        soldier_textures=models/'aqaba_soldier/materials/textures';soldier_textures.mkdir(parents=True)
        for file in (source_dir/'soldier/textures').glob('*.jpg'): shutil.copyfile(file,soldier_textures/file.name)
        config=ET.parse(models/'aqaba_soldier/model.config')
        config.getroot().find('description').text=('Static idle pose of "Soldier Full Tactical Gear" (https://sketchfab.com/3d-models/soldier-full-tactical-gear-850593a8c7114c188395ba1849a66eb9) '
                                                   'by DanlyVostok (https://sketchfab.com/1799danly), CC-BY-4.0.')
        config.write(models/'aqaba_soldier/model.config',encoding='unicode')
        # Placed in the lot west of the spawn, cab toward the spawn street.
        radars=[{'name':'aqaba_s400_1','model':'aqaba_s400','pose':here(-63.47,17.88,math.pi/2)}]
        s400_parts=s400(source_dir/'s400')
        vertices=[v for part in s400_parts.values() for v in part.vertices]
        chassis=[v for v in vertices if v[2]<=3.4]; mast=[v for v in vertices if v[2]>3.4]
        s400_box=lambda name,pose: [extent_collider(f'{name}_chassis',pose,chassis),extent_collider(f'{name}_mast',pose,mast)]
        s400_tris,s400_visuals=export_model(models/'aqaba_s400','aqaba_s400',s400_parts,s400_box('s400',[0,0,0,0,0,0]))
        s400_textures=models/'aqaba_s400/materials/textures';s400_textures.mkdir(parents=True)
        for file in (source_dir/'s400/textures').glob('*.jpg'): shutil.copyfile(file,s400_textures/file.name)
        config=ET.parse(models/'aqaba_s400/model.config')
        config.getroot().find('description').text=('Static mast-up pose of "S400 Trioumf Radar" (https://sketchfab.com/3d-models/s400-trioumf-radar-9446194719de47ee849117b29dadbba4) '
                                                   'by HWHNL (https://sketchfab.com/HWHNL), CC-BY-NC-4.0 (non-commercial use only).')
        config.write(models/'aqaba_s400/model.config',encoding='unicode')
        # Parallel to the radar, south-east of it, cab north.
        radars.append({'name':'aqaba_s400_launcher_1','model':'aqaba_s400_launcher','pose':here(-49.72,10.01,math.pi/2)})
        sam_parts=s400_launcher(source_dir/'s400_launcher')
        vertices=[v for part in sam_parts.values() for v in part.vertices]
        low=sorted((v for v in vertices if v[2]<=4.5),key=lambda v:v[0]); n=len(low)
        # Tubes plus four slabs along the length keep the jack-knifed tractor's box tight.
        sam_pieces=[[v for v in vertices if v[2]>4.5]]+[low[i*n//4:(i+1)*n//4] for i in range(4)]
        sam_box=lambda name,pose: [extent_collider(f'{name}_{i}',pose,piece) for i,piece in enumerate(sam_pieces)]
        sam_tris,sam_visuals=export_model(models/'aqaba_s400_launcher','aqaba_s400_launcher',sam_parts,sam_box('sam',[0,0,0,0,0,0]))
        sam_textures=models/'aqaba_s400_launcher/materials/textures';sam_textures.mkdir(parents=True)
        for file in (source_dir/'s400_launcher/textures').glob('*.jpg'): shutil.copyfile(file,sam_textures/file.name)
        config=ET.parse(models/'aqaba_s400_launcher/model.config')
        config.getroot().find('description').text=('Static tubes-up pose of "S-400 Triumf SAM system" (https://sketchfab.com/3d-models/s-400-triumf-sam-system-1a109bdd906149249dce0a18cdfbe708) '
                                                   'by 42manako (https://sketchfab.com/42manako), CC-BY-NC-4.0 (non-commercial use only).')
        config.write(models/'aqaba_s400_launcher/model.config',encoding='unicode')
    # Props are authored in full-map coordinates; a cropped layout may move the origin.
    dx,dy=layout.get('origin_shift',[0,0])
    for item in pickups+cars+fighters+soldiers+radars: item['pose']=[round(item['pose'][0]-dx,4),round(item['pose'][1]-dy,4),*item['pose'][2:]]
    xmin,ymin,xmax,ymax=layout['bounds_enu']
    inside=lambda item: xmin<=item['pose'][0]<=xmax and ymin<=item['pose'][1]<=ymax
    pickups,cars,fighters,soldiers=([i for i in items if inside(i)] for items in (pickups,cars,fighters,soldiers))
    if world_name=='aqaba_small': pickups,cars=[],[]  # only the air defenses remain
    for car in pickups+cars: colliders.append(posed_collider(car['name'],car['pose'],5.25 if car in pickups else 4.35,2.15,2.6 if car in pickups else 1.85))
    for person in fighters+soldiers: colliders.append(posed_collider(person['name'],person['pose'],.6,.6,1.85))
    for radar in radars: colliders.extend((sam_box if radar['model']=='aqaba_s400_launcher' else s400_box)(radar['name'],radar['pose']))
    origin=layout['origin']
    includes=f'<include><uri>model://{district_name}</uri><name>{district_name}</name></include>'
    for car in pickups+cars+fighters+soldiers+radars:
        includes+=f'<include><uri>model://{car["model"]}</uri><name>{car["name"]}</name><pose>'+ ' '.join(map(str,car['pose']))+'</pose></include>'
    lighting=('<scene><grid>false</grid><ambient>.36 .35 .33 1</ambient><background>.58 .72 .88 1</background><shadows>true</shadows><sky/></scene>\n'
        '  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><intensity>1.4</intensity><direction>-.55 .35 -.76</direction><diffuse>1 .93 .8 1</diffuse><specular>.4 .38 .34 1</specular></light>\n'
        '  <light type="directional" name="sky_fill"><cast_shadows>false</cast_shadows><intensity>.35</intensity><direction>.5 -.3 -.81</direction><diffuse>.62 .72 .9 1</diffuse><specular>0 0 0 1</specular></light>'
        if layout.get('sky') else
        '<scene><grid>false</grid><ambient>.47 .46 .43 1</ambient><background>.69 .75 .79 1</background><shadows>true</shadows></scene>\n'
        '  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><intensity>1.0</intensity><direction>-.45 .25 -.86</direction><diffuse>1 .94 .84 1</diffuse><specular>.25 .25 .25 1</specular></light>')
    world=f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="{world_name}">
  <physics name="default" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
  <gravity>0 0 -9.8066</gravity><magnetic_field>2.3e-06 2.9e-05 -3.4e-05</magnetic_field><atmosphere type="adiabatic"/>
  {lighting}
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
  <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
  <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
  <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>{origin['lat']}</latitude_deg><longitude_deg>{origin['lon']}</longitude_deg><elevation>{origin['alt_amsl']}</elevation></spherical_coordinates>
  {includes}
</world></sdf>'''
    (stage/f'{world_name}.sdf').write_text(world)
    # All photographed sources are 1024 square RGB; Ogre expands to RGBA and mipmaps.
    texture_bytes=((len(list(textures.glob('*.jpg')))-1)*1024*1024+2048*2048+len(list(fighter_textures.glob('*.jpg')))*1024*1024)*4*4/3
    if soldiers: texture_bytes+=8*(1024*1024+512*512)*4*4/3
    if radars: texture_bytes+=(len(list(s400_textures.glob('*.jpg')))+len(list(sam_textures.glob('*.jpg'))))*1024*1024*4*4/3
    resources=[str(p.relative_to(stage)) for p in sorted(stage.rglob('*')) if p.is_file()]
    scene={'origin':origin,'bounds_enu':layout['bounds_enu'],'ground':{'slope_x':0,'slope_y':0,'offset_z':0},
           'colliders':colliders,'pickups':pickups,'fighters':fighters,'soldiers':soldiers,'radars':radars,
           'props':layout.get('props',[]),'resources':resources,
           'budgets':{'scene_triangles':district_tris+len(pickups)*pickup_tris+len(cars)*car_tris+len(fighters)*fighter_tris+(len(soldiers)*soldier_tris if soldiers else 0)+(s400_tris+sam_tris if radars else 0),
                      'pickup_triangles':pickup_tris,'fighter_triangles':fighter_tris,
                      'material_batches':visuals+len(pickups)*pickup_visuals+len(cars)*car_visuals+len(fighters)*fighter_visuals+(len(soldiers)*soldier_visuals if soldiers else 0)+(s400_visuals+sam_visuals if radars else 0),
                      'texture_bytes_mipmapped':texture_bytes}}
    (stage/f'{world_name}_scene.json').write_text(json.dumps(scene,indent=2)+'\n')
    if scene['budgets']['scene_triangles']>600000: raise ValueError(f'Scene budget exceeded: {scene["budgets"]}')
    for model in models.iterdir():
        dest=output_dir/'models'/model.name
        if dest.exists(): shutil.rmtree(dest)
        shutil.move(str(model),dest)
    for name in (f'{world_name}.sdf',f'{world_name}_scene.json'): (stage/name).replace(output_dir/name)
    shutil.rmtree(stage)
    print(json.dumps(scene['budgets'],indent=2))
    return scene


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'worlds')
    parser.add_argument('--layout',type=Path,default=ROOT/'worlds/aqaba_source/layout.json')
    parser.add_argument('--world',default='aqaba',help='world and <world>_district model name')
    args=parser.parse_args(sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else [])
    build_scene(args.layout,ROOT/'worlds/aqaba_source',args.output,args.world)
