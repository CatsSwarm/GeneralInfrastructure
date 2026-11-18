#!/usr/bin/env python3
"""Normalize the bundled OSM snapshot; authoring only, never runs at sim startup."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from shapely import constrained_delaunay_triangles, make_valid
from shapely.geometry import LineString, Polygon, box
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

from aqaba_layout import geodetic_to_enu

ORIGIN = (29.525025, 35.00795, 25.0)  # nominal elevation; not a surveyed terrain model
SOURCE_URL = 'https://api.openstreetmap.org/api/0.6/map?bbox=35.0064,29.5237,35.0106,29.5273'


def polygons(geometry):
    if geometry.is_empty:
        return []
    if geometry.geom_type == 'Polygon':
        return [orient(geometry, sign=1)] if geometry.area > .01 else []
    if hasattr(geometry, 'geoms'):
        return [p for g in geometry.geoms for p in polygons(g)]
    return []


def surface(poly):
    return {'polygon': [[round(x, 4), round(y, 4)] for x, y in poly.exterior.coords[:-1]],
            'holes': [[[round(x, 4), round(y, 4)] for x, y in ring.coords[:-1]] for ring in poly.interiors],
            'triangles': [[[round(x, 4), round(y, 4)] for x, y in orient(t, sign=1).exterior.coords[:-1]]
                          for t in constrained_delaunay_triangles(poly).geoms]}


def prepare_map(osm_path: Path, output_path: Path) -> dict:
    root = ET.parse(osm_path).getroot()
    b = root.find('bounds')
    if b is None:
        raise ValueError('OSM snapshot needs bounds')
    west, south, east, north = (float(b.get(k, 'nan')) for k in ('minlon', 'minlat', 'maxlon', 'maxlat'))
    if not all(math.isfinite(v) for v in (west, south, east, north)) or not (west < east and south < north):
        raise ValueError('Invalid OSM bounds')
    xy = lambda lat, lon: geodetic_to_enu(lat, lon, ORIGIN[2], ORIGIN)[:2]
    corners = [xy(lat, lon) for lat in (south, north) for lon in (west, east)]
    clip = box(min(x for x,y in corners), min(y for x,y in corners),
               max(x for x,y in corners), max(y for x,y in corners))
    nodes = {n.get('id'): xy(float(n.get('lat')), float(n.get('lon'))) for n in root.findall('node')}
    buildings, roads, paving = [], [], []
    for way in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in way.findall('tag')}
        if not ('building' in tags or 'highway' in tags):
            continue
        refs = [nd.get('ref') for nd in way.findall('nd')]
        for ref in refs:
            if ref not in nodes:
                raise ValueError(f'OSM way {way.get("id")} references missing node {ref}')
        points = [nodes[r] for r in refs]
        if 'building' in tags:
            if len(set(points)) < 3:
                continue
            for part in polygons(make_valid(Polygon(points)).intersection(clip)):
                ident = int(way.get('id'))
                height = float(tags.get('height', 3.2 * float(tags.get('building:levels', 2 + ident % 4))))
                if not math.isfinite(height) or not 1 <= height <= 80:
                    raise ValueError(f'OSM building {ident} has invalid height')
                buildings.append({'osm_id': ident, **surface(part), 'height_m': round(height, 3),
                                  'variant': ident % 8})
        elif len(set(points)) > 1:
            kind = tags['highway']
            width = {'secondary': 10, 'tertiary': 8, 'residential': 6, 'service': 4,
                     'footway': 1.8, 'steps': 1.8, 'path': 1.8}.get(kind, 6)
            line = LineString(points).intersection(clip)
            pieces = [line] if line.geom_type == 'LineString' else getattr(line, 'geoms', [])
            for piece in pieces:
                if piece.geom_type != 'LineString' or piece.length < .1:
                    continue
                roads.append({'osm_id': int(way.get('id')), 'points': list(map(list, piece.coords)),
                              'width_m': width, 'kind': kind})
                paving.append(piece.buffer(width / 2, join_style=2))
    for index,building in enumerate(buildings):
        if index in (7,14,32,41,46):
            shape=Polygon(building['polygon']);x0,y0,x1,y1=shape.bounds
            cut=shape.intersection(box(x0-1,y0-1,x0+(x1-x0)*.62,y1+1))
            building['upper']=[surface(p) for p in polygons(cut)]
    road_area = unary_union(paving).intersection(clip)
    spawn_area = [[-2,-2], [2,-2], [2,14], [-2,14]]
    sidewalk_area = (road_area.buffer(1.4, join_style=2).difference(road_area)
                     .intersection(clip).difference(Polygon(spawn_area)))
    data = {'source': {'url': SOURCE_URL, 'date': '2026-11-18', 'license': 'ODbL-1.0',
                       'sha256': hashlib.sha256(osm_path.read_bytes()).hexdigest()},
            'origin': dict(zip(('lat', 'lon', 'alt_amsl'), ORIGIN)),
            'bounds_wgs84': [west, south, east, north], 'bounds_enu': list(clip.bounds),
            'buildings': buildings, 'roads': roads,
            'road_surfaces': [surface(p) for p in polygons(road_area)],
            'sidewalk_surfaces': [surface(p) for p in polygons(sidewalk_area)],
            'spawn_area': spawn_area}
    output_path.parent.mkdir(parents=True, exist_ok=True)
    temporary = output_path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(data, indent=2) + '\n')
    temporary.replace(output_path)
    texture_dir=output_path.parent/'textures'
    if (texture_dir/'sand_albedo.jpg').is_file():
        bake_ground(texture_dir,clip.bounds,buildings,'ground_albedo.jpg')
        if (texture_dir/'clean_plaster_albedo.jpg').is_file():
            clean=np.asarray(Image.open(texture_dir/'clean_plaster_albedo.jpg').convert('L'),dtype=float)
            grain=.55+.45*clean/max(float(clean.mean()),1)
            colors=((220,211,193),(188,187,178),(231,221,202),(201,188,171),
                    (215,211,201),(179,181,173),(225,215,201),(203,198,181))
            for i,color in enumerate(colors):
                pixels=np.clip(grain[:,:,None]*np.asarray(color),0,255).astype('uint8')
                Image.fromarray(pixels).save(texture_dir/f'wall{i}_albedo.jpg',quality=91)
            rng=np.random.default_rng(42)
            dirt=rng.normal(0,2,(1024,1024,1))
            paint=np.clip(np.array([185,179,156])+dirt,0,255).astype('uint8')
            Image.fromarray(paint).save(texture_dir/'paint_albedo.jpg',quality=92)
    return data


def bake_ground(texture_dir: Path, bounds, buildings, name: str) -> None:
    """Bake local contact shading into a district-size map; detailed roads retain tiled UVs."""
    tile=Image.open(texture_dir/'sand_albedo.jpg').convert('RGB').resize((64,64))
    ground=Image.new('RGB',(2048,2048))
    for x in range(0,2048,64):
        for y in range(0,2048,64): ground.paste(tile,(x,y))
    shadow=Image.new('L',ground.size);draw=ImageDraw.Draw(shadow)
    x0,y0,x1,y1=bounds
    def pixel(p): return ((p[0]-x0)/(x1-x0)*2048,(y1-p[1])/(y1-y0)*2048)
    for building in buildings:
        draw.polygon([pixel(p) for p in building['polygon']],fill=100)
    shadow=shadow.filter(ImageFilter.GaussianBlur(5))
    ground=Image.composite(Image.new('RGB',ground.size,(75,65,52)),ground,shadow)
    ground.save(texture_dir/name,quality=92)


def shifted(value, dx: float, dy: float):
    """Translate nested [x, y] coordinate lists (polygons, holes, triangles, road points)."""
    if isinstance(value, list) and len(value)==2 and all(isinstance(v,(int,float)) for v in value):
        return [round(value[0]-dx,4), round(value[1]-dy,4)]
    if isinstance(value, list):
        return [shifted(v,dx,dy) for v in value]
    if isinstance(value, dict):
        return {k:shifted(v,dx,dy) if k in ('polygon','holes','triangles','points','upper') else v for k,v in value.items()}
    return value


def enu_to_geodetic(east: float, north: float, origin: tuple[float, float, float]) -> tuple[float, float]:
    lat,lon=origin[0]+north/111320,origin[1]+east/(111320*math.cos(math.radians(origin[0])))
    for _ in range(4):  # Newton steps on the exact WGS84 conversion
        e,n,_=geodetic_to_enu(lat,lon,origin[2],origin)
        lat+=(north-n)/111320; lon+=(east-e)/(111320*math.cos(math.radians(lat)))
    return lat,lon


def crop_layout(layout_path: Path, output_path: Path, half_extent: float, height_scale: float=1.0, sky: bool=False,
                spawn: tuple[float, float]=(0.0, 0.0)) -> dict:
    """Smaller map around the original spawn: whole buildings touching the square, roads clipped to the ground.

    ``spawn`` (full-map ENU metres) becomes the new origin, so drones, PX4 home and position files follow it.
    """
    data=json.loads(layout_path.read_text())
    square=box(-half_extent,-half_extent,half_extent,half_extent)
    buildings=[b for b in data['buildings'] if Polygon(b['polygon']).intersects(square)]
    for b in buildings:  # whole 3.2 m storeys keep windows, slabs and damage aligned
        b['height_m']=round(max(2 if 'upper' in b else 1,math.floor(b['height_m']/3.2*height_scale+.5))*3.2,2)
    clip=box(*unary_union([square,*(Polygon(b['polygon']) for b in buildings)]).bounds).intersection(box(*data['bounds_enu']))
    roads=[]
    for road in data['roads']:
        line=LineString(road['points']).intersection(clip)
        for piece in ([line] if line.geom_type=='LineString' else getattr(line,'geoms',[])):
            if piece.geom_type=='LineString' and piece.length>=.1:
                roads.append({**road,'points':list(map(list,piece.coords))})
    def crop(surfaces):
        return [surface(p) for s in surfaces for p in polygons(Polygon(s['polygon'],s['holes']).intersection(clip))]
    ground_name=f'ground_albedo_{output_path.stem}.jpg'
    dx,dy=spawn; x0,y0,x1,y1=clip.bounds
    if dx or dy:
        origin=data['origin']; lat,lon=enu_to_geodetic(dx,dy,(origin['lat'],origin['lon'],origin['alt_amsl']))
        data['origin']={**origin,'lat':round(lat,7),'lon':round(lon,7)}
    data.update({'bounds_enu':[round(x0-dx,4),round(y0-dy,4),round(x1-dx,4),round(y1-dy,4)],
                 'buildings':[shifted(b,dx,dy) for b in buildings],'roads':[shifted(r,dx,dy) for r in roads],
                 'road_surfaces':[shifted(r,dx,dy) for r in crop(data['road_surfaces'])],
                 'sidewalk_surfaces':[shifted(r,dx,dy) for r in crop(data['sidewalk_surfaces'])],
                 'ground_texture':ground_name,'sky':sky,'origin_shift':[dx,dy]})
    output_path.write_text(json.dumps(data, indent=2) + '\n')
    bake_ground(output_path.parent/'textures',data['bounds_enu'],data['buildings'],ground_name)
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('osm', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--crop', type=float, metavar='HALF_EXTENT_M',
                        help='treat the input as a prepared layout.json and keep only a square around the spawn')
    parser.add_argument('--height-scale', type=float, default=1.0, help='with --crop: scale building storeys')
    parser.add_argument('--sky', action='store_true', help='with --crop: sky dome, stronger sun and fill light')
    parser.add_argument('--spawn', type=float, nargs=2, default=(0.0, 0.0), metavar=('EAST', 'NORTH'),
                        help='with --crop: full-map ENU point that becomes the new origin/drone spawn')
    args = parser.parse_args()
    data = crop_layout(args.osm, args.out, args.crop, args.height_scale, args.sky, tuple(args.spawn)) if args.crop else prepare_map(args.osm, args.out)
    print(f'{len(data["buildings"])} building parts, {len(data["roads"])} road segments -> {args.out}')
