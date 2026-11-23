import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest
from PIL import Image

WORLDS = Path(__file__).resolve().parents[1] / 'harmonic' / 'worlds'
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def test_offline_resources_and_world_origin():
    world = ET.parse(WORLDS / 'aqaba.sdf').getroot().find('world')
    scene = json.loads((WORLDS / 'aqaba_scene.json').read_text())
    assert world.get('name') == 'aqaba'
    names = [e.findtext('name') for e in world.findall('include')]
    assert sorted(n for n in names if n.startswith('aqaba_pickup_')) == [f'aqaba_pickup_{i}' for i in range(1, 7)]
    for tag, key in [('latitude_deg', 'lat'), ('longitude_deg', 'lon'), ('elevation', 'alt_amsl')]:
        assert float(world.findtext('spherical_coordinates/'+tag)) == scene['origin'][key]
    assert scene['resources']
    for path in scene['resources']:
        assert (WORLDS/path).is_file(), path
    for path in [WORLDS/'aqaba.sdf', *sorted((WORLDS/'models').glob('aqaba_*/model.sdf'))]:
        for el in ET.parse(path).getroot().iter():
            if el.tag not in ('uri','albedo_map','normal_map','roughness_map'): continue
            uri = el.text or ''
            assert uri.startswith('model://aqaba_'), (path,uri)
            resolved = WORLDS/'models'/uri.removeprefix('model://')
            assert resolved.exists(), (path,uri)


def test_default_drone_pads_have_level_landing_support():
    sys.path.insert(0, str(WORLDS.parent))
    from aqaba_layout import _distance_to_polygon
    scene = json.loads((WORLDS / 'aqaba_scene.json').read_text())
    surfaces = [collider for collider in scene['colliders']
                if collider['name'] == 'ground' or collider['name'].startswith(('road_', 'sidewalk_'))]
    for number, center_y in enumerate((0, 3, 6, 9), 1):
        heights = []
        for horizontal in (-0.6, 0, 0.6):
            for vertical in (-0.6, 0, 0.6):
                heights.append(max(collider['z_max'] for collider in surfaces
                                   if _distance_to_polygon(horizontal, center_y + vertical,
                                                           collider['polygon'], collider.get('holes', [])) == 0))
        assert max(heights) - min(heights) <= 0.02, f'drone {number} straddles a curb: {heights}'


def test_exported_meshes_have_finite_nonzero_triangles():
    meshes = list((WORLDS/'models').glob('aqaba_*/meshes/*.dae'))
    assert meshes, 'No exported Aqaba meshes'
    for path in meshes:
        root = ET.parse(path).getroot()
        for arr in root.findall('.//c:float_array',NS):
            values = [float(v) for v in arr.text.split()]
            assert all(math.isfinite(v) for v in values), path
        for mesh in root.findall('.//c:mesh',NS):
            positions = [float(v) for v in mesh.find("c:source[@id='positions']/c:float_array",NS).text.split()]
            pts = list(zip(positions[::3],positions[1::3],positions[2::3]))
            for triangles in mesh.findall('c:triangles',NS):
                stride = max(int(i.get('offset')) for i in triangles.findall('c:input',NS))+1
                indices = [int(i) for i in triangles.findtext('c:p',namespaces=NS).split()][::stride]
                assert len(indices) == int(triangles.get('count'))*3
                for j in range(0,len(indices),3):
                    a,b,c = (pts[i] for i in indices[j:j+3])
                    u=[b[k]-a[k] for k in range(3)];v=[c[k]-a[k] for k in range(3)]
                    cross=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
                    assert sum(n*n for n in cross)>1e-16, (path,j)


def test_instanced_scene_and_texture_budgets():
    scene = json.loads((WORLDS/'aqaba_scene.json').read_text())
    assert 20_000 < scene['budgets']['scene_triangles'] <= 600_000
    assert 15_000 <= scene['budgets']['pickup_triangles'] <= 35_000
    byte_count=0
    for p in (WORLDS/'models').glob('aqaba_*/materials/textures/*'):
        with Image.open(p) as im:
            assert max(im.size)<=2048
            byte_count += im.width*im.height*4*4/3
    assert 0 < byte_count < 256*1024**2
    assert scene['budgets']['texture_bytes_mipmapped'] == pytest.approx(byte_count,abs=10)


def test_pickup_shading_normals_agree_with_visible_faces():
    # Reversed tire winding makes the outer sidewall disappear under backface culling.
    for path in (WORLDS/'models/aqaba_pickup/meshes').glob('body_*.dae'):
        mesh=ET.parse(path).find('.//c:mesh',NS)
        def vectors(name):
            a=list(map(float,mesh.find(f"c:source[@id='{name}']/c:float_array",NS).text.split()))
            return list(zip(a[::3],a[1::3],a[2::3]))
        points,normals=vectors('positions'),vectors('normals')
        for i in range(0,len(points),3):
            a,b,c=points[i:i+3]
            u=[b[k]-a[k] for k in range(3)];v=[c[k]-a[k] for k in range(3)]
            cross=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
            normal=[sum(n[k] for n in normals[i:i+3]) for k in range(3)]
            assert sum(a*b for a,b in zip(cross,normal))>0, (path.name,i)


def test_collision_feedback_ignores_aqaba_landing_surfaces_but_detects_buildings():
    sys.path.insert(0,str(WORLDS.parent))
    from collision_feedback import handle_contacts
    scene=json.loads((WORLDS/'aqaba_scene.json').read_text())
    model=ET.parse(WORLDS/'models/aqaba_district/model.sdf')
    checked={True:0,False:0}
    for collision in model.findall('.//collision'):
        index=int(Path(collision.findtext('geometry/mesh/uri')).stem.split('_')[-1])
        label=scene['colliders'][index]['name']
        ground=label=='ground' or label.startswith(('road_','sidewalk_'))
        if not ground and not label.startswith('building_'):continue
        calls=[]
        contact=SimpleNamespace(
            collision1=SimpleNamespace(name='x500_1::base_link::collision'),
            collision2=SimpleNamespace(name=f'aqaba_district::structure::{collision.get("name")}'),
            position=[SimpleNamespace(x=1,y=2,z=0)])
        handle_contacts(SimpleNamespace(contact=[contact]),enabled=True,drones={'x500_1'},
                        handled=set(),trigger=lambda *args: calls.append(args) or True)
        assert bool(calls)==(not ground),label
        checked[ground]+=1
    assert checked[True]>0 and checked[False]>0


def test_small_map_street_props_are_grounded_and_leave_routes_clear(tmp_path):
    from shapely.geometry import Polygon, box

    sys.path.insert(0, str(WORLDS.parent))
    from aqaba_layout import validate_positions

    layout = json.loads((WORLDS/'aqaba_source/layout_small.json').read_text())
    scene_path = WORLDS/'aqaba_small_scene.json'
    scene = json.loads(scene_path.read_text())
    props = layout.get('props', [])
    assert 50 <= len(props) <= 70
    assert len({p['name'] for p in props}) == len(props)
    assert {p['kind'] for p in props} == {
        'lamp', 'bench', 'bin', 'cabinet', 'planter', 'crates', 'pallets',
        'drums', 'dumpster', 'spool',
    }
    assert scene['props'] == props
    colliders = {c['name']: c for c in scene['colliders']}
    spawn = Polygon(layout['spawn_area']).buffer(1.2)
    roads = [Polygon(s['polygon'], s['holes']) for s in layout['road_surfaces']]
    surfaces = [c for c in scene['colliders'] if c['name'] == 'ground' or c['name'].startswith('sidewalk_')]
    footprints = []
    for prop in props:
        collider = colliders[prop['name']]
        footprint = Polygon(collider['polygon'])
        assert box(*layout['bounds_enu']).contains(footprint)
        assert not footprint.intersects(spawn)
        assert all(footprint.intersection(road).area < 1e-6 for road in roads), prop['name']
        support = [c for c in surfaces if Polygon(c['polygon'], c.get('holes', [])).covers(footprint)]
        assert support, prop['name']
        assert collider['z_min'] == pytest.approx(max(c['z_max'] for c in support))
        for other in scene['colliders']:
            if other['name'] == prop['name'] or other['z_max'] <= collider['z_min']:
                continue
            if other['z_min'] >= collider['z_max']:
                continue
            assert footprint.distance(Polygon(other['polygon'])) >= .1, (prop['name'], other['name'])
        footprints.append(footprint)
    for i, a in enumerate(footprints):
        for j, b in enumerate(footprints[i+1:], i+1):
            assert a.distance(b) >= .5, (props[i]['name'], props[j]['name'])
    validate_positions(None, 4, scene_path)
    positions = tmp_path/'positions.txt'
    lamp = props[0]
    x, y = lamp['pose'][:2]
    positions.write_text(f'{x} {y} 0.83\n')
    with pytest.raises(ValueError, match=lamp['name']):
        validate_positions(positions, 1, scene_path)
    positions.write_text(f'{x} {y} {colliders[lamp["name"]]["z_max"] + .5}\n')
    validate_positions(positions, 1, scene_path)
    assert scene['pickups'] == []
    assert len(scene['radars']) == 2 and len(scene['soldiers']) == 6 and len(scene['fighters']) == 5
    assert not json.loads((WORLDS/'aqaba_source/layout.json').read_text()).get('props')


def test_small_map_props_are_exported_in_lightweight_material_batches():
    scene = json.loads((WORLDS/'aqaba_small_scene.json').read_text())
    district = WORLDS/'models/aqaba_small_district'
    visuals = ET.parse(district/'model.sdf').findall('.//visual')
    props = [v for v in visuals if v.get('name').startswith('street_props_')]
    assert 1 <= len(props) <= 9
    triangles = 0
    for visual in props:
        path = WORLDS/'models'/visual.findtext('geometry/mesh/uri').removeprefix('model://')
        triangles += sum(int(t.get('count')) for t in ET.parse(path).findall('.//c:triangles', NS))
    assert 0 < triangles < 20_000
    assert scene['budgets']['scene_triangles'] <= 250_000
    assert scene['budgets']['material_batches'] <= 125
    assert scene['budgets']['texture_bytes_mipmapped'] == 320*1024**2
    for path in scene['resources']:
        assert (WORLDS/path).is_file(), path
