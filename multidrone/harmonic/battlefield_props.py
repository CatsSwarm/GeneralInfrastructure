#!/usr/bin/env python3
"""Prop layouts for the Harmonic ``urban`` world (vehicles, people, rubble, simple tanks).

Uses vendored Gazebo models under multidrone/vendor/gazebo_models (model://…).
Tanks are lightweight inline SDF (boxes + turret) so we do not depend on external assets.
"""
from __future__ import annotations

import math
import random
from typing import Sequence

# Gazebo world name loaded from multidrone/harmonic/worlds/urban_conflict.sdf
URBAN_GZ_WORLD = "urban_conflict"

# Moving traffic along the baked-in crossroads (wider loops than the empty field).
URBAN_CIRCLE_LOOPS: tuple[dict, ...] = (
    {"name": "scan_car_circle", "kind": "hatchback", "cx": 0.0, "cy": 24.0, "r": 9.0, "speed": 0.85},
    {"name": "scan_car_circle_b", "kind": "pickup", "cx": 38.0, "cy": -4.0, "r": 7.5, "speed": 0.65},
    {"name": "scan_car_circle_c", "kind": "hatchback", "cx": -32.0, "cy": -10.0, "r": 6.5, "speed": 0.95},
    {"name": "scan_car_circle_d", "kind": "pickup", "cx": -8.0, "cy": -32.0, "r": 8.0, "speed": 0.55},
)

# Slow wandering for civilians and armour (set_pose loops in spawn_urban_patrol.py).
PERSON_PATROLS: tuple[dict, ...] = (
    {"name": "bf_person_1", "cx": -6.0, "cy": 10.0, "r": 4.0, "speed": 0.35},
    {"name": "bf_person_2", "cx": 10.0, "cy": 8.0, "r": 3.5, "speed": 0.28},
    {"name": "bf_person_3", "cx": 14.0, "cy": -10.0, "r": 5.0, "speed": 0.32},
    {"name": "bf_person_4", "cx": -16.0, "cy": -8.0, "r": 4.5, "speed": 0.3},
    {"name": "bf_person_5", "cx": 6.0, "cy": -22.0, "r": 3.0, "speed": 0.25},
    {"name": "bf_person_6", "cx": -22.0, "cy": 20.0, "r": 4.0, "speed": 0.27},
)

TANK_PATROLS: tuple[dict, ...] = (
    {"name": "bf_tank_1", "cx": -26.0, "cy": 8.0, "r": 12.0, "speed": 0.18},
    {"name": "bf_tank_2", "cx": 24.0, "cy": -20.0, "r": 10.0, "speed": 0.15},
)

# model:// names resolved from GZ_SIM_RESOURCE_PATH (vendor + catswarm cars).
INCLUDE_MODELS: tuple[tuple[str, str, float, float, float, float], ...] = (
    # Jersey barriers & rubble (broken-street look)
    ("bf_barrier_1", "drc_practice_orange_jersey_barrier", -22, 18, 0, 0.4),
    ("bf_barrier_2", "drc_practice_white_jersey_barrier", 20, -20, 0, -0.2),
    ("bf_barrier_3", "drc_practice_angled_barrier_45", -15, -12, 0, 0.8),
    ("bf_cinder_1", "cinder_block", -8, 22, 0, 0),
    ("bf_cinder_2", "cinder_block_2", 14, 16, 0, 1.1),
    ("bf_barrel_1", "construction_barrel", 25, 8, 0, 0),
    ("bf_barrel_2", "construction_cone", -25, -6, 0, 0),
    ("bf_dumpster", "dumpster", -18, 6, 0, -0.5),
    # Vehicles
    ("bf_bus", "bus", -30, -22, 0, 0.15),
    ("bf_firetruck", "fire_truck", 28, 22, 0, -0.3),
    ("bf_ambulance", "ambulance", -12, -28, 0, 0.6),
    ("bf_suv", "suv", 8, -25, 0, -1.0),
    ("bf_pickup", "pickup", 22, -8, 0, 2.0),
    ("bf_hatch", "hatchback", -6, -18, 0, 0.9),
    # People
    ("bf_person_1", "person_standing", -5, 12, 0, 0.7),
    ("bf_person_2", "person_standing", 6, 14, 0, -0.4),
    ("bf_person_3", "person_standing", 18, -14, 0, 1.2),
    ("bf_person_4", "person_standing", -20, -15, 0, 0.2),
    ("bf_person_5", "person_standing", 11, 6, 0, -0.8),
    ("bf_person_6", "person_standing", -22, 18, 0, 0.5),
    ("bf_person_7", "person_standing", 24, -12, 0, -0.3),
    ("bf_person_8", "person_standing", -4, -26, 0, 0.6),
)

# Primitive “tank” hulls — olive boxes + turret cylinder (patrol script moves 1–2).
TANK_POSES: tuple[tuple[str, float, float, float], ...] = (
    ("bf_tank_1", -26, 8, 0.9),
    ("bf_tank_2", 24, -20, 0.9),
    ("bf_tank_3", -10, -8, 0.9),
)

# Asphalt patches for optical-flow texture (4×4 grid, 20 m cells).
ASPHALT_GRID = (-30, 30, 20)  # start, end, step


def include_model_sdf(name: str, model: str) -> str:
    return (
        "<?xml version='1.0'?>\n"
        "<sdf version='1.9'>\n"
        f"  <model name='{name}'>\n"
        "    <static>true</static>\n"
        "    <include>\n"
        f"      <uri>model://{model}</uri>\n"
        "    </include>\n"
        "  </model>\n"
        "</sdf>\n"
    )


def asphalt_patch_sdf(name: str) -> str:
    return (
        "<?xml version='1.0'?>\n"
        "<sdf version='1.9'>\n"
        f"  <model name='{name}'>\n"
        "    <static>true</static>\n"
        "    <include>\n"
        "      <uri>model://asphalt_plane</uri>\n"
        "    </include>\n"
        "  </model>\n"
        "</sdf>\n"
    )


def tank_sdf(name: str) -> str:
    """Simple static tank silhouette (not drivable)."""
    return f"""<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='{name}'>
    <static>true</static>
    <link name='hull'>
      <pose>0 0 0.55 0 0 0</pose>
      <collision name='hull_col'>
        <geometry><box><size>2.6 1.3 0.75</size></box></geometry>
      </collision>
      <visual name='hull_vis'>
        <geometry><box><size>2.6 1.3 0.75</size></box></geometry>
        <material>
          <diffuse>0.22 0.28 0.18 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
    </link>
    <link name='turret'>
      <pose>0 0 1.05 0 0 0</pose>
      <collision name='turret_col'>
        <geometry><cylinder><radius>0.45</radius><length>0.35</length></cylinder></geometry>
      </collision>
      <visual name='turret_vis'>
        <geometry><cylinder><radius>0.45</radius><length>0.35</length></cylinder></geometry>
        <material>
          <diffuse>0.18 0.22 0.14 1</diffuse>
        </material>
      </visual>
    </link>
    <link name='barrel'>
      <pose>0.85 0 1.08 0 1.5707 0</pose>
      <collision name='barrel_col'>
        <geometry><cylinder><radius>0.08</radius><length>1.4</length></cylinder></geometry>
      </collision>
      <visual name='barrel_vis'>
        <geometry><cylinder><radius>0.08</radius><length>1.4</length></cylinder></geometry>
        <material><diffuse>0.12 0.12 0.12 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


def asphalt_patches() -> list[tuple[str, float, float]]:
    start, end, step = ASPHALT_GRID
    coords: list[tuple[str, float, float]] = []
    n = 0
    for x in range(start, end + 1, step):
        for y in range(start, end + 1, step):
            coords.append((f"urban_asphalt_{n}", float(x), float(y)))
            n += 1
    return coords


def prop_spawns() -> Sequence[tuple[str, str, float, float, float, float]]:
    return INCLUDE_MODELS


def extra_trees(rng: random.Random | None = None) -> list[tuple[str, str, float, float, float, float]]:
    """A few trees at the map edge for depth."""
    rng = rng or random.Random(42)
    out: list[tuple[str, str, float, float, float, float]] = []
    for i in range(6):
        kind = "pine_tree" if i % 2 == 0 else "oak_tree"
        x = rng.choice([-1, 1]) * rng.uniform(32, 42)
        y = rng.uniform(-35, 35)
        yaw = rng.uniform(-math.pi, math.pi)
        out.append((f"urban_tree_{i}", kind, x, y, 0.0, yaw))
    return out
