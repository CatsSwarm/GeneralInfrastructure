#!/usr/bin/env python3
"""Aqaba geographic coordinates and runtime placement checks (stdlib only)."""
from __future__ import annotations

import math
import argparse
import json
import os
from pathlib import Path


def geodetic_to_enu(lat: float, lon: float, alt: float,
                    origin: tuple[float, float, float]) -> tuple[float, float, float]:
    def ecef(latitude, longitude, height):
        if not all(math.isfinite(v) for v in (latitude, longitude, height)):
            raise ValueError('Coordinates must be finite')
        if not -90 <= latitude <= 90 or not -180 <= longitude <= 180:
            raise ValueError('Coordinates outside WGS84 bounds')
        phi, lam = math.radians(latitude), math.radians(longitude)
        e2 = 6.6943799901413165e-3
        n = 6378137.0 / math.sqrt(1 - e2 * math.sin(phi)**2)
        return ((n + height) * math.cos(phi) * math.cos(lam),
                (n + height) * math.cos(phi) * math.sin(lam),
                (n * (1 - e2) + height) * math.sin(phi))

    x, y, z = (a-b for a, b in zip(ecef(lat, lon, alt), ecef(*origin)))
    phi, lam = math.radians(origin[0]), math.radians(origin[1])
    return (-math.sin(lam)*x + math.cos(lam)*y,
            -math.sin(phi)*math.cos(lam)*x - math.sin(phi)*math.sin(lam)*y + math.cos(phi)*z,
            math.cos(phi)*math.cos(lam)*x + math.cos(phi)*math.sin(lam)*y + math.sin(phi)*z)


def _scene(path):
    try:
        data=json.loads(path.read_text())
        origin=tuple(float(data['origin'][k]) for k in ('lat','lon','alt_amsl'))
        geodetic_to_enu(*origin,origin)
        bounds=data['bounds_enu']
        if len(bounds)!=4 or not all(math.isfinite(v) for v in bounds) or not (bounds[0]<bounds[2] and bounds[1]<bounds[3]):
            raise ValueError('invalid map bounds')
        for value in data['ground'].values():
            if not math.isfinite(value): raise ValueError('nonfinite ground')
        for c in data['colliders']:
            for ring in [c['polygon'],*c.get('holes',[])]:
                if len(ring)<3 or not all(len(p)==2 and all(math.isfinite(v) for v in p) for p in ring):
                    raise ValueError(f'invalid collider {c.get("name")}')
            if not all(math.isfinite(c[k]) for k in ('z_min','z_max')) or c['z_min']>c['z_max']:
                raise ValueError('invalid collider height')
        for rel in data['resources']:
            resolved=(path.parent/rel).resolve()
            if not resolved.is_relative_to(path.parent.resolve()) or not resolved.is_file():
                raise ValueError(f'missing or invalid resource: {rel}')
        return data
    except (OSError,KeyError,TypeError,json.JSONDecodeError) as exc:
        raise ValueError(f'Cannot load Aqaba scene {path}: {exc}') from exc


def _distance_to_polygon(x,y,polygon,holes=()):
    inside=False; nearest=math.inf
    for index,ring in enumerate([polygon,*holes]):
        ring_inside=False
        for (ax,ay),(bx,by) in zip(ring,ring[1:]+ring[:1]):
            dx,dy=bx-ax,by-ay
            t=max(0,min(1,((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy))) if dx or dy else 0
            nearest=min(nearest,math.hypot(x-ax-t*dx,y-ay-t*dy))
            if (ay>y)!=(by>y) and x<(bx-ax)*(y-ay)/(by-ay)+ax:
                ring_inside=not ring_inside
        if index==0:inside=ring_inside
        elif ring_inside:inside=False
    return 0 if inside else nearest


def validate_positions(positions_path: Path | None, num_drones: int, scene_path: Path) -> None:
    if not isinstance(num_drones,int) or not 1<=num_drones<=255:
        raise ValueError('Drone count must be an integer from 1 to 255')
    scene=_scene(scene_path); poses=[]
    if positions_path is not None:
        try: lines=positions_path.read_text().splitlines()
        except OSError as exc: raise ValueError(f'Cannot read positions file {positions_path}: {exc}') from exc
        for line_num,line in enumerate(lines,1):
            if len(poses)>=num_drones: break
            words=line.split()
            if not words or words[0].startswith('#'):continue
            try:
                if len(words) not in (2,3): raise ValueError('expected X Y [Z]')
                xyz=tuple(map(float,words))
                if len(xyz)==2:xyz=(*xyz,.83)
                if not all(math.isfinite(v) for v in xyz): raise ValueError('coordinates must be finite')
            except ValueError as exc:
                raise ValueError(f'positions line {line_num}, drone {len(poses)+1}: {exc}') from exc
            poses.append(xyz)
    poses.extend((0,3*(i+1),.83) for i in range(len(poses),num_drones))
    xmin,ymin,xmax,ymax=scene['bounds_enu'];ground=scene['ground']
    for i,(x,y,z) in enumerate(poses,1):
        if not (xmin+.6<=x<=xmax-.6 and ymin+.6<=y<=ymax-.6):
            raise ValueError(f'drone {i}: position outside Aqaba map bounds')
        ground_z=ground['offset_z']+ground['slope_x']*x+ground['slope_y']*y
        if z-.2<=ground_z:
            raise ValueError(f'drone {i}: position intersects ground')
        for c in scene['colliders']:
            if z+.2<c['z_min'] or z-.2>c['z_max']:continue
            if _distance_to_polygon(x,y,c['polygon'],c.get('holes',[]))<=.6:
                raise ValueError(f'drone {i}: position intersects {c["name"]}')
        for j,(px,py,pz) in enumerate(poses[:i-1],1):
            if math.hypot(px-x,py-y)<1.2 and abs(pz-z)<.4:
                raise ValueError(f'drone {i}: overlap with drone {j}')
    return poses


def spawn_yaw(scene: dict, x: float, y: float) -> float:
    """Yaw (rad, ENU) facing the centre of the world's air defenses; 0 when it has none."""
    radars=scene.get('radars') or []
    if not radars: return 0
    tx=sum(r['pose'][0] for r in radars)/len(radars); ty=sum(r['pose'][1] for r in radars)/len(radars)
    return round(math.atan2(ty-y,tx-x),4)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',required=True,type=Path)
    parser.add_argument('--positions')
    parser.add_argument('--num',required=True,type=int)
    parser.add_argument('--home',action='store_true',help='Print the validated PX4 home values')
    parser.add_argument('--yaws',action='store_true',help='Print each drone\'s spawn yaw (after --home)')
    args=parser.parse_args()
    try:
        poses=validate_positions(Path(args.positions) if args.positions else None,args.num,args.scene)
        scene=_scene(args.scene); origin=scene['origin']
        home=[float(origin[k]) for k in ('lat','lon','alt_amsl')]
        for name,value in zip(('PX4_HOME_LAT','PX4_HOME_LON','PX4_HOME_ALT'),home):
            if name in os.environ and not math.isclose(float(os.environ[name]),value,rel_tol=0,abs_tol=1e-8):
                raise ValueError(f'{name} conflicts with Aqaba world home ({value}); unset it or use the world value')
        if args.home:print(*home)
        if args.yaws:print(*(spawn_yaw(scene,x,y) for x,y,_ in poses))
    except (ValueError,OSError) as exc: parser.error(str(exc))


if __name__=='__main__':main()
