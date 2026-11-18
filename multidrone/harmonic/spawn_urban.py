#!/usr/bin/env python3
"""Spawn the Harmonic urban / conflict-zone prop layer on the PX4 default world."""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from battlefield_props import (  # noqa: E402
    URBAN_GZ_WORLD,
    asphalt_patch_sdf,
    asphalt_patches,
    extra_trees,
    include_model_sdf,
    prop_spawns,
    tank_sdf,
    TANK_POSES,
)
from spawn_gz import spawn  # noqa: E402


def spawn_urban(world: str = URBAN_GZ_WORLD) -> int:
    failed = 0
    if world != URBAN_GZ_WORLD:
        for name, _model, x, y, z, yaw in asphalt_patches():
            if not spawn(world, name, asphalt_patch_sdf(name), x, y, z - 0.05, 0.0):
                failed += 1
    for name, model, x, y, z, yaw in list(prop_spawns()) + list(extra_trees()):
        sdf = include_model_sdf(name, model)
        if not spawn(world, name, sdf, x, y, z, yaw):
            failed += 1
        else:
            print(f"spawn_urban: {name} ({model}) at x={x:.1f} y={y:.1f}")
    for name, x, y, z in TANK_POSES:
        if not spawn(world, name, tank_sdf(name), x, y, z, 0.0):
            failed += 1
        else:
            print(f"spawn_urban: {name} at x={x:.1f} y={y:.1f}")
    if failed:
        print(f"spawn_urban: {failed} props failed (check GZ_SIM_RESOURCE_PATH includes vendor/gazebo_models)", file=sys.stderr)
    return 1 if failed else 0


def main(argv: list[str] | None = None) -> int:
    import argparse

    p = argparse.ArgumentParser(description="Spawn urban conflict props")
    p.add_argument("--world", default=URBAN_GZ_WORLD)
    ns = p.parse_args(argv)
    return spawn_urban(ns.world)


if __name__ == "__main__":
    raise SystemExit(main())
