#!/usr/bin/env python3
"""Spawn CatSwarm world content in Gazebo Harmonic.

Counterpart of spawn_cylinders.py / spawn_scan_polygon.py / spawn_scan_cars.py for
Classic. The geometry and model SDFs are reused from those files; only the transport
differs: Harmonic has no `gz model --spawn-file`, so models go through
`gz service /world/<w>/create` and the circling cars through `/world/<w>/set_pose`.

    spawn_gz.py cylinders --world default --positions positions.txt --radius 10
    spawn_gz.py polygon   --world default
    spawn_gz.py cars      --world default [--catswarm-world empty]
    spawn_gz.py drive-circle --world default
"""
from __future__ import annotations

import argparse
import math
import os
import random
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from spawn_cylinders import (  # noqa: E402
    COLOR_RGB,
    cylinder_sdf,
    parse_cylinder_radius,
    parse_origin_xy,
    place_cylinders,
)
from spawn_scan_cars import (  # noqa: E402
    CAR_COUNT,
    CIRCLE_LOOPS,
    OLD_MODELS,
    PREVIOUS_CAR_COUNT,
    STATIC_CAR_COUNT,
    STATIC_CAR_SEP_M,
    STATIC_CAR_SPAN_M,
    car_spawns,
    circle_pose_of,
    spawn_sdf,
)
from spawn_scan_polygon import MODEL_NAME as POLYGON_NAME  # noqa: E402
from spawn_scan_polygon import polygon_sdf  # noqa: E402

SDF_DIR = Path("/tmp/catswarm_gz")
CAR_DRIVE_HZ = 40.0


def create_argv(
    world: str, name: str, sdf_path: str, x: float, y: float, z: float = 0.0, yaw: float = 0.0
) -> list[str]:
    pose = f"position: {{x: {x}, y: {y}, z: {z}}}"
    if yaw:
        pose += f", orientation: {{z: {math.sin(yaw / 2.0)}, w: {math.cos(yaw / 2.0)}}}"
    req = f'sdf_filename: "{sdf_path}", name: "{name}", pose: {{{pose}}}'
    return [
        "gz", "service", "-s", f"/world/{world}/create",
        "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
        "--timeout", "10000", "--req", req,
    ]


def remove_argv(world: str, name: str) -> list[str]:
    return [
        "gz", "service", "-s", f"/world/{world}/remove",
        "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
        "--timeout", "5000", "--req", f'name: "{name}"',
    ]


def _run(argv: list[str]) -> bool:
    proc = subprocess.run(argv, capture_output=True, text=True)
    if proc.returncode != 0 or "data: true" not in (proc.stdout or ""):
        detail = (proc.stderr or proc.stdout or "").strip()
        print(f"spawn_gz: {' '.join(argv[-2:])} failed: {detail}", file=sys.stderr)
        return False
    return True


def spawn(
    world: str, name: str, sdf_text: str, x: float, y: float, z: float = 0.0, yaw: float = 0.0
) -> bool:
    SDF_DIR.mkdir(parents=True, exist_ok=True)
    path = SDF_DIR / f"{name}.sdf"
    path.write_text(sdf_text, encoding="utf-8")
    return _run(create_argv(world, name, str(path), x, y, z, yaw))


def remove(world: str, name: str) -> None:
    _run(remove_argv(world, name))


def spawn_cylinders(world: str, positions_file: str, radius: float) -> int:
    origin = parse_origin_xy(Path(positions_file).read_text(encoding="utf-8"))
    rng = random.Random(random.randrange(0, 2**31))
    failed = 0
    for p in place_cylinders(origin, radius, rng):
        if not spawn(world, p["name"], cylinder_sdf(p["color"], COLOR_RGB[p["color"]]), p["x"], p["y"], p["z"]):
            failed += 1
        else:
            print(f"spawn_gz: {p['name']} at x={p['x']:.1f} y={p['y']:.1f}")
    return failed


def spawn_polygon(world: str) -> int:
    if spawn(world, POLYGON_NAME, polygon_sdf(), 0.0, 0.0, 0.0):
        print(f"spawn_gz: {POLYGON_NAME} outline at the origin")
        return 0
    return 1


def spawn_cars(world: str, catswarm_world: str) -> int:
    for name in OLD_MODELS:
        remove(world, name)
    if catswarm_world == "static_cars":
        parked, span, sep = STATIC_CAR_COUNT, STATIC_CAR_SPAN_M, STATIC_CAR_SEP_M
    elif catswarm_world == "urban":
        parked, span, sep = 10, 52.0, 11.0
    else:
        parked, span, sep = CAR_COUNT, 30.0, 0.0
    poses = car_spawns(count=parked, span=span, min_sep=sep)
    for pose in poses:
        remove(world, pose["name"])
    for index in range(len(poses), PREVIOUS_CAR_COUNT):
        remove(world, f"scan_car_{index}")
    failed = 0
    for pose in poses:
        sdf = spawn_sdf(pose["name"], pose["kind"])
        if not spawn(world, pose["name"], sdf, pose["x"], pose["y"], 0.0, pose["yaw"]):
            failed += 1
        else:
            print(f"spawn_gz: {pose['name']} {pose['kind']} at x={pose['x']:.1f} y={pose['y']:.1f}")
    # CitySim and the static-car field do not get the circling cars.
    if catswarm_world not in ("citysim", "static_cars"):
        from battlefield_props import URBAN_CIRCLE_LOOPS, URBAN_GZ_WORLD

        loops = URBAN_CIRCLE_LOOPS if catswarm_world == "urban" or world == URBAN_GZ_WORLD else CIRCLE_LOOPS
        for loop in loops:
            remove(world, loop["name"])
            x, y, yaw = circle_pose_of(loop, 0.0)
            if not spawn(world, loop["name"], spawn_sdf(loop["name"], loop["kind"]), x, y, 0.0, yaw):
                failed += 1
    print(f"spawn_gz: {len(poses) - failed} textured cars in the world")
    return 1 if failed else 0


def drive_circle(world: str, catswarm_world: str = "") -> None:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node

    from battlefield_props import URBAN_CIRCLE_LOOPS, URBAN_GZ_WORLD

    loops = (
        URBAN_CIRCLE_LOOPS
        if catswarm_world == "urban" or world == URBAN_GZ_WORLD
        else CIRCLE_LOOPS
    )
    node = Node()
    period = 1.0 / CAR_DRIVE_HZ
    t0 = time.monotonic()
    while True:
        tick = time.monotonic()
        elapsed = tick - t0
        for loop in loops:
            x, y, yaw = circle_pose_of(loop, elapsed)
            req = Pose()
            req.name = loop["name"]
            req.position.x, req.position.y, req.position.z = x, y, 0.0
            req.orientation.z = math.sin(yaw * 0.5)
            req.orientation.w = math.cos(yaw * 0.5)
            node.request(f"/world/{world}/set_pose", req, Pose, Boolean, 200)
        remain = period - (time.monotonic() - tick)
        if remain > 0.0:
            time.sleep(remain)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="spawn_gz")
    sub = parser.add_subparsers(dest="cmd", required=True)
    cyl = sub.add_parser("cylinders")
    cyl.add_argument("--world", default="default")
    cyl.add_argument("--positions", required=True)
    cyl.add_argument("--radius", default=None)
    poly = sub.add_parser("polygon")
    poly.add_argument("--world", default="default")
    cars = sub.add_parser("cars")
    cars.add_argument("--world", default="default")
    cars.add_argument("--catswarm-world", default=os.environ.get("CATSWARM_WORLD", ""))
    drive = sub.add_parser("drive-circle")
    drive.add_argument("--world", default="default")
    drive.add_argument("--catswarm-world", default=os.environ.get("CATSWARM_WORLD", ""))
    urban = sub.add_parser("urban")
    urban.add_argument("--world", default="default")
    ns = parser.parse_args(argv)

    if ns.cmd == "cylinders":
        return 1 if spawn_cylinders(ns.world, ns.positions, parse_cylinder_radius(ns.radius)) else 0
    if ns.cmd == "polygon":
        return spawn_polygon(ns.world)
    if ns.cmd == "cars":
        return spawn_cars(ns.world, ns.catswarm_world)
    if ns.cmd == "urban":
        from spawn_urban import spawn_urban

        return spawn_urban(ns.world)
    drive_circle(ns.world, ns.catswarm_world)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
