#!/usr/bin/env python3
"""Low-rate wander loops for people and tanks in the urban conflict world."""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from battlefield_props import PERSON_PATROLS, TANK_PATROLS  # noqa: E402

PATROL_HZ = 8.0


def circle_pose(loop: dict, t_s: float) -> tuple[float, float, float]:
    omega = loop["speed"] / loop["r"]
    ang = omega * t_s
    x = loop["cx"] + loop["r"] * math.cos(ang)
    y = loop["cy"] + loop["r"] * math.sin(ang)
    yaw = ang + math.pi / 2
    return x, y, yaw


def run_patrols(world: str) -> None:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node

    node = Node()
    loops = list(PERSON_PATROLS) + list(TANK_PATROLS)
    period = 1.0 / PATROL_HZ
    t0 = time.monotonic()
    while True:
        tick = time.monotonic()
        elapsed = tick - t0
        for loop in loops:
            x, y, yaw = circle_pose(loop, elapsed)
            z = 0.0 if loop["name"].startswith("bf_person") else 0.9
            req = Pose()
            req.name = loop["name"]
            req.position.x, req.position.y, req.position.z = x, y, z
            req.orientation.z = math.sin(yaw * 0.5)
            req.orientation.w = math.cos(yaw * 0.5)
            node.request(f"/world/{world}/set_pose", req, Pose, Boolean, 200)
        remain = period - (time.monotonic() - tick)
        if remain > 0.0:
            time.sleep(remain)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--world", default="urban_conflict")
    run_patrols(p.parse_args(argv).world)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
