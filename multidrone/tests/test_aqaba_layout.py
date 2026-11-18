import json
import math
import sys
from pathlib import Path

import pytest

HARMONIC = Path(__file__).resolve().parents[1] / "harmonic"
sys.path.insert(0, str(HARMONIC))


def test_wgs84_origin_and_axes():
    from aqaba_layout import geodetic_to_enu
    origin = (29.5255, 35.0085, 25.0)
    assert geodetic_to_enu(*origin, origin) == pytest.approx((0, 0, 0), abs=1e-7)
    east = geodetic_to_enu(29.5255, 35.0095, 25, origin)
    north = geodetic_to_enu(29.5265, 35.0085, 25, origin)
    assert east[0] == pytest.approx(96.947, abs=.05)
    assert north[1] == pytest.approx(110.844, abs=.05)
    assert abs(east[1]) < .001 and abs(north[0]) < .001
    for bad in ((math.nan, 0, 0), (91, 0, 0), (0, 181, 0)):
        with pytest.raises(ValueError):
            geodetic_to_enu(*bad, origin)


def osm_fixture(path, points, refs=None):
    nodes = ''.join(f'<node id="{i}" lat="{29.5255 + y * .0000090217}" lon="{35.0085 + x * .000010315}"/>'
                    for i, (x, y) in enumerate(points))
    refs = refs if refs is not None else [*range(len(points)), 0]
    way = ''.join(f'<nd ref="{i}"/>' for i in refs)
    path.write_text('<osm><bounds minlat="29.5237" minlon="35.0064" maxlat="29.5273" maxlon="35.0106"/>'
                    + nodes + f'<way id="123">{way}<tag k="building" v="yes"/></way></osm>')


def test_prepare_retains_concave_footprint_and_clips_edges(tmp_path):
    from prepare_aqaba import prepare_map
    src, out = tmp_path / 'map.osm', tmp_path / 'layout.json'
    osm_fixture(src, [(0, 0), (4, 0), (4, 1), (1, 1), (1, 4), (0, 4)])
    result = prepare_map(src, out)
    p = result['buildings'][0]['polygon']
    area = abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(p,p[1:]+p[:1]))) / 2
    assert area == pytest.approx(7, abs=.03)
    assert len(p) == 6
    assert json.loads(out.read_text()) == result
    osm_fixture(src, [(190, 0), (260, 0), (260, 20), (190, 20)])
    result = prepare_map(src, out)
    assert len(result['buildings']) == 1
    assert max(x for x,y in result['buildings'][0]['polygon']) <= result['bounds_enu'][2] + .02


def test_prepare_rejects_missing_nodes_and_omits_zero_area(tmp_path):
    from prepare_aqaba import prepare_map
    src, out = tmp_path/'map.osm', tmp_path/'layout.json'
    osm_fixture(src, [(0, 0), (1, 0), (2, 0)])
    assert prepare_map(src, out)['buildings'] == []
    before = out.read_bytes()
    osm_fixture(src, [(0, 0), (1, 0), (1, 1)], [0, 1, 999, 0])
    with pytest.raises(ValueError, match='123.*999'):
        prepare_map(src, out)
    assert out.read_bytes() == before


def test_prepare_keeps_spawn_area_free_of_raised_sidewalks(tmp_path):
    from prepare_aqaba import prepare_map
    from shapely.geometry import Polygon
    data = prepare_map(HARMONIC / 'worlds/aqaba_source/map.osm', tmp_path / 'layout.json')
    spawn_area = Polygon(data['spawn_area'])
    for surface in data['sidewalk_surfaces']:
        sidewalk = Polygon(surface['polygon'], surface.get('holes', []))
        assert sidewalk.intersection(spawn_area).area < 1e-6


@pytest.fixture
def scene(tmp_path):
    path=tmp_path/'scene.json'
    path.write_text(json.dumps({'origin':{'lat':29.525025,'lon':35.00795,'alt_amsl':25},
        'bounds_enu':[-20,-20,20,20],'ground':{'slope_x':0,'slope_y':0,'offset_z':0},
        'resources':[], 'colliders':[{'name':'house','polygon':[[3,3],[8,3],[8,4],[4,4],[4,8],[3,8]],'z_min':0,'z_max':5}]}))
    return path


def test_spawn_defaults_concave_courtyard_and_height(scene,tmp_path):
    from aqaba_layout import validate_positions
    path=tmp_path/'positions.txt'
    path.write_text('# pad file\n\n0\t0\n')
    validate_positions(path,4,scene)
    validate_positions(None,4,scene)
    path.write_text('6 6\n3.5 3.5 6\ninvalid unused row\n')
    validate_positions(path,2,scene)


@pytest.mark.parametrize('text,message',[
    ('nan 0','finite'),('wrong 0','line 1'),('0 0 1 2','line 1'),
    ('0 0 0.1','ground'),('3.5 3.5','house'),('2.5 3.5','house'),
    ('19.8 0','bounds'),('0 0\n0.5 0','overlap')])
def test_bad_spawns_identify_the_problem(scene,tmp_path,text,message):
    from aqaba_layout import validate_positions
    path=tmp_path/'positions.txt';path.write_text(text)
    with pytest.raises(ValueError,match=message):
        validate_positions(path,len(text.splitlines()),scene)


def test_spawn_missing_files_resources_and_fallback_overlap(scene,tmp_path):
    from aqaba_layout import validate_positions
    with pytest.raises(ValueError,match='positions'):
        validate_positions(tmp_path/'missing.txt',1,scene)
    data=json.loads(scene.read_text());data['resources']=['missing.dae'];scene.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='missing.dae'):
        validate_positions(None,1,scene)
    data['resources']=[];scene.write_text(json.dumps(data))
    path=tmp_path/'positions.txt';path.write_text('0 6\n')
    with pytest.raises(ValueError,match='overlap'):
        validate_positions(path,2,scene)


def test_bundled_default_positions_are_clear():
    from aqaba_layout import validate_positions
    validate_positions(HARMONIC.parent/'positions.txt',4,HARMONIC/'worlds/aqaba_scene.json')


def test_spawn_in_open_courtyard_of_raised_surface(scene,tmp_path):
    from aqaba_layout import validate_positions
    data=json.loads(scene.read_text())
    data['colliders']=[{'name':'sidewalk','polygon':[[-10,-10],[10,-10],[10,10],[-10,10]],
                        'holes':[[[-5,-5],[-5,5],[5,5],[5,-5]]],'z_min':0,'z_max':.14}]
    scene.write_text(json.dumps(data))
    positions=tmp_path/'poses.txt';positions.write_text('0 0 .25\n')
    validate_positions(positions,1,scene)
    positions.write_text('6 0 .25\n')
    with pytest.raises(ValueError,match='sidewalk'):
        validate_positions(positions,1,scene)


def test_visible_roof_parapet_blocks_spawn_but_roof_interior_stays_open(tmp_path):
    from aqaba_layout import validate_positions
    scene=HARMONIC/'worlds/aqaba_scene.json'
    positions=tmp_path/'poses.txt'
    positions.write_text('87.62015 204.1712 16.5\n')
    with pytest.raises(ValueError,match='parapet'):
        validate_positions(positions,1,scene)
    positions.write_text('74 189 16.5\n')
    validate_positions(positions,1,scene)
